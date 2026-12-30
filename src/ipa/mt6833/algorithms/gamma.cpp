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
