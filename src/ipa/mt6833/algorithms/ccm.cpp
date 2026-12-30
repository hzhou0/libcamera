/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024-2026, Ideas On Board
 *
 * MediaTek MT6833 colour correction matrix
 */

#include "ccm.h"

#include <algorithm>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

#include <libipa/fixedpoint.h>

/**
 * \file ccm.h
 */

namespace libcamera {

namespace ipa::mt6833::algorithms {

/**
 * \class Ccm
 * \brief Colour correction matrix
 *
 * The matrix follows the white balance gains, as the vendor's camera does it. The
 * tuning file has a matrix for each of a few lights with the gains that belong to
 * it. A light between two of them blends their matrices, and one off the line
 * from the first to the last light, such as a greenish lamp, keeps more of the
 * nearest light's own matrix.
 */

LOG_DEFINE_CATEGORY(MT6833Ccm)

namespace {

using Coefficient = Q<4, 9>;

} /* namespace */

/**
 * \copydoc libcamera::ipa::Algorithm::init
 */
int Ccm::init(IPAContext &context, const ValueNode &tuningData)
{
	for (const auto &node : tuningData["lights"].asList()) {
		auto gains = node["gains"].get<Vector<double, 2>>();
		auto ccm = node["ccm"].get<Matrix<float, 3, 3>>();

		if (!gains || !ccm) {
			LOG(MT6833Ccm, Error) << "Invalid light in the tuning file";
			return -EINVAL;
		}
		if (!lights_.empty() && (*gains)[0] <= lights_.back().gains[0]) {
			LOG(MT6833Ccm, Error) << "Lights are not sorted by red gain";
			return -EINVAL;
		}

		lights_.push_back({ *gains, *ccm });
	}

	if (lights_.empty()) {
		LOG(MT6833Ccm, Warning) << "No lights in the tuning file";
		lights_.push_back({ Vector<double, 2>{ 1.0 },
				    Matrix<float, 3, 3>::identity() });
	}

	context.ctrlMap[&controls::ColourCorrectionMatrix] =
		ControlInfo(ControlValue(Coefficient::TraitsType::min),
			    ControlValue(Coefficient::TraitsType::max),
			    ControlValue(Matrix<float, 3, 3>::identity().data()));

	return 0;
}

/**
 * \copydoc libcamera::ipa::Algorithm::configure
 */
int Ccm::configure(IPAContext &context,
		   [[maybe_unused]] const IPACameraSensorInfo &configInfo)
{
	context.activeState.ccm.manual.reset();

	return 0;
}

/**
 * \copydoc libcamera::ipa::Algorithm::queueRequest
 */
void Ccm::queueRequest(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		       IPAFrameContext &frameContext, const ControlList &controls)
{
	auto &manual = context.activeState.ccm.manual;

	const auto &matrix = controls.get(controls::ColourCorrectionMatrix);
	if (matrix)
		manual = Matrix<float, 3, 3>(*matrix);

	/* A matrix set by the application only counts without automatic white balance. */
	if (frameContext.awb.autoEnabled)
		manual.reset();

	frameContext.ccm.manual = manual;
}

/**
 * \brief Find the matrix for a light
 * \param[in] gains The white balance gains of the light
 */
Matrix<float, 3, 3> Ccm::matrixForGains(const RGB<double> &gains) const
{
	const Vector<double, 2> input{ { gains.r(), gains.b() } };

	if (lights_.size() < 3 || input[0] <= lights_.front().gains[0])
		return lights_.front().ccm;
	if (input[0] >= lights_.back().gains[0])
		return lights_.back().ccm;

	/* The nearest light, or its neighbour if the red gain lies further away */
	auto distance = [&](const Light &light) {
		return (light.gains - input).length();
	};
	auto it = std::min_element(lights_.begin(), lights_.end(),
				   [&](const Light &a, const Light &b) {
					   return distance(a) < distance(b);
				   });
	size_t nearest = it - lights_.begin();
	size_t upper = 1;
	while (input[0] > lights_[upper].gains[0])
		upper++;
	if (nearest > upper)
		nearest--;
	else if (nearest + 1 < upper)
		nearest++;
	nearest = std::clamp<size_t>(nearest, 1, lights_.size() - 2);

	const Light &light = lights_[nearest];
	const Light &left = lights_[nearest - 1];
	const Light &right = lights_[nearest + 1];

	/* The input's place on the line from the first to the last light */
	const Vector<double, 2> &origin = lights_.front().gains;
	const Vector<double, 2> line = lights_.back().gains - origin;
	const Vector<double, 2> point =
		origin + line * ((input - origin).dot(line) / line.dot(line));

	double toLeft = (point - left.gains).length();
	double toRight = (point - right.gains).length();
	float side = toLeft / (toLeft + toRight);

	double toPoint = (input - point).length();
	double toLight = (input - light.gains).length();
	float share = toPoint + toLight > 0.0 ? toLight / (toPoint + toLight) : 0.0;

	return light.ccm * (1.0f - share) +
	       (left.ccm * (1.0f - side) + right.ccm * side) * share;
}

/**
 * \copydoc libcamera::ipa::Algorithm::prepare
 */
void Ccm::prepare([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, Params *params)
{
	const auto &manual = frameContext.ccm.manual;
	const Matrix<float, 3, 3> ccm =
		manual ? *manual : matrixForGains(frameContext.awb.gains);

	frameContext.ccm.ccm = ccm;

	params->forEachDip([&](DipParams &dip) {
		auto config = dip.block<DipBlock::Ccm>();
		config.setEnabled(true);

		for (unsigned int i = 0; i < 3; i++) {
			for (unsigned int j = 0; j < 3; j++) {
				/* The driver wants the sign in all 16 bits. */
				Coefficient coef(ccm[i][j]);
				config->coef[i][j] =
					static_cast<int16_t>(coef.quantized() << 3) >> 3;
			}
		}
	});
}

/**
 * \copydoc libcamera::ipa::Algorithm::process
 */
void Ccm::process([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const uint32_t frame, IPAFrameContext &frameContext,
		  [[maybe_unused]] const mt6833_raw_stats *stats, ControlList &metadata)
{
	metadata.set(controls::ColourCorrectionMatrix, frameContext.ccm.ccm.data());
}

REGISTER_IPA_ALGORITHM(Ccm, "Ccm")

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
