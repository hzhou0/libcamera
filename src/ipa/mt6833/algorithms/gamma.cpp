/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Ideas On Board
 *
 * MediaTek MT6833 gamma
 */

#include "gamma.h"

#include <algorithm>
#include <array>
#include <span>

namespace libcamera {

namespace ipa::mt6833::algorithms {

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

	return gamma_.init(context.ctrlMap, tuningData, segments);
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

		gamma_.prepare(frameContext.gamma, std::span{ config->r });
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
