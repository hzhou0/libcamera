/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Ideas On Board
 *
 * MediaTek MT6833 gamma
 */

#include "gamma.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <span>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::mt6833::algorithms {

LOG_DEFINE_CATEGORY(MT6833Gamma)

namespace {

/* The inputs of the gamma's points on its 10-bit scale. The last one is the end. */
constexpr auto kInputs = [] {
	std::array<unsigned int, MT6833_DIP_GGM_POINTS + 1> inputs{};
	for (unsigned int i = 1; i < inputs.size(); i++)
		inputs[i] = inputs[i - 1] + (i <= 64 ? 2 : i <= 96 ? 4 : 8);
	return inputs;
}();

/* The inverse has its points closer together in the bright parts. */
void fillInverse(DipParams &dip, std::span<const uint16_t> curve)
{
	auto config = dip.block<DipBlock::Iggm>();
	config.setEnabled(true);

	unsigned int value = 0, segment = 0;
	for (unsigned int i = 0; i < MT6833_DIP_GGM_POINTS; i++) {
		auto end = [&](unsigned int point) -> unsigned int {
			return point < curve.size() ? curve[point] : 1023;
		};
		while (segment < curve.size() - 1 && end(segment + 1) < value)
			segment++;

		double start = curve[segment], width = end(segment + 1) - start;
		double share = width > 0.0 ? std::clamp((value - start) / width, 0.0, 1.0) : 0.0;
		double input = kInputs[segment] +
			       share * (kInputs[segment + 1] - kInputs[segment]);

		config->r[i] = std::min(std::lround(input * 4), 4095L);
		config->g[i] = config->r[i];
		config->b[i] = config->r[i];
		value += i < 96 ? 8 : i < 128 ? 4 : 2;
	}
}

} /* namespace */

/**
 * \copydoc libcamera::ipa::Algorithm::init
 */
int Gamma::init(IPAContext &context, const ValueNode &tuningData)
{
	std::array<unsigned int, MT6833_DIP_GGM_POINTS - 1> segments;

	/* Points are closer together in the dark parts. */
	std::fill_n(segments.begin(), 64, 2);
	std::fill_n(segments.begin() + 64, 32, 4);
	std::fill(segments.begin() + 96, segments.end(), 8);

	int ret = gamma_.init(context.ctrlMap, tuningData, segments);
	if (ret)
		return ret;

	defaultGamma_ = context.ctrlMap.at(&controls::Gamma).def().get<float>();

	auto curve = tuningData["curve"].get<std::vector<uint16_t>>();
	if (!curve)
		return 0;
	if (curve->size() != MT6833_DIP_GGM_POINTS) {
		LOG(MT6833Gamma, Error) << "Wrong number of points in the curve";
		return -EINVAL;
	}
	for (uint16_t value : *curve)
		curve_.push_back(value / 1023.0);

	return 0;
}

/**
 * \copydoc libcamera::ipa::Algorithm::configure
 */
int Gamma::configure(IPAContext &context,
		     [[maybe_unused]] const IPACameraSensorInfo &configInfo)
{
	gamma_.configure(context.activeState.gamma);

	return 0;
}

/**
 * \copydoc libcamera::ipa::Algorithm::queueRequest
 */
void Gamma::queueRequest(IPAContext &context, const uint32_t frame,
			 IPAFrameContext &frameContext, const ControlList &controls)
{
	gamma_.queueRequest(context.activeState.gamma, frame, frameContext.gamma, controls);
}

/**
 * \copydoc libcamera::ipa::Algorithm::prepare
 */
void Gamma::prepare([[maybe_unused]] IPAContext &context,
		    [[maybe_unused]] const uint32_t frame,
		    IPAFrameContext &frameContext, Params *params)
{
	auto fill = [&](DipParams &dip) {
		auto config = dip.block<DipBlock::Ggm>();
		config.setEnabled(true);

		if (curve_.empty()) {
			gamma_.prepare(frameContext.gamma, std::span{ config->r });
		} else {
			double exponent = defaultGamma_ / frameContext.gamma.gamma;
			std::transform(curve_.begin(), curve_.end(), config->r,
				       [&](double value) {
					       return std::lround(std::pow(value, exponent) * 1023);
				       });
		}
		std::copy(std::begin(config->r), std::end(config->r), config->g);
		std::copy(std::begin(config->r), std::end(config->r), config->b);

		/* The tone curves work on linear values in between. */
		fillInverse(dip, config->r);
		auto second = dip.block<DipBlock::Ggm3>();
		second.setEnabled(true);
		std::copy(std::begin(config->r), std::end(config->r), second->r);
		std::copy(std::begin(config->r), std::end(config->r), second->g);
		std::copy(std::begin(config->r), std::end(config->r), second->b);
	};

	if (frameContext.gamma.update)
		fill(params->dip);
	if (params->photo)
		fill(*params->photo);
}

/**
 * \copydoc libcamera::ipa::Algorithm::process
 */
void Gamma::process([[maybe_unused]] IPAContext &context,
		    [[maybe_unused]] const uint32_t frame, IPAFrameContext &frameContext,
		    [[maybe_unused]] const mt6833_raw_stats *stats, ControlList &metadata)
{
	gamma_.process(frameContext.gamma, metadata);
}

REGISTER_IPA_ALGORITHM(Gamma, "Gamma")

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
