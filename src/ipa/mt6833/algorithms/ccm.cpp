/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024-2026, Ideas On Board
 *
 * MediaTek MT6833 colour correction matrix
 */

#include "ccm.h"

namespace libcamera {

namespace ipa::mt6833::algorithms {

/**
 * \copydoc libcamera::ipa::Algorithm::init
 */
int Ccm::init(IPAContext &context, const ValueNode &tuningData)
{
	return ccm_.init(tuningData, context.ctrlMap);
}

/**
 * \copydoc libcamera::ipa::Algorithm::configure
 */
int Ccm::configure(IPAContext &context,
		   [[maybe_unused]] const IPACameraSensorInfo &configInfo)
{
	return ccm_.configure(context.activeState.ccm,
			      context.activeState.awb.automatic.colourTemperature);
}

/**
 * \copydoc libcamera::ipa::Algorithm::queueRequest
 */
void Ccm::queueRequest(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		       IPAFrameContext &frameContext, const ControlList &controls)
{
	/* With automatic white balance, prepare() picks the matrix. */
	if (frameContext.awb.autoEnabled)
		return;

	ccm_.queueRequest(context.activeState.ccm, frameContext.ccm, controls);
}

/**
 * \copydoc libcamera::ipa::Algorithm::prepare
 */
void Ccm::prepare(IPAContext &context, const uint32_t frame,
		  IPAFrameContext &frameContext, Params *params)
{
	if (frameContext.awb.autoEnabled)
		ccm_.prepare(context.activeState.ccm, frameContext.ccm, frame,
			     frameContext.awb.colourTemperature);

	params->forEachDip([&](DipParams &dip) {
		auto config = dip.block<DipBlock::Ccm>();
		config.setEnabled(true);

		for (unsigned int i = 0; i < 3; i++) {
			for (unsigned int j = 0; j < 3; j++) {
				/* The driver wants the sign in all 16 bits. */
				Q<4, 9> coef(frameContext.ccm.ccm[i][j]);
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
	ccm_.process(frameContext.ccm, metadata);
}

REGISTER_IPA_ALGORITHM(Ccm, "Ccm")

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
