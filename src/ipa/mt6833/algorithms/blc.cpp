/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2021-2022, Ideas On Board
 *
 * MediaTek MT6833 black level correction
 */

#include "blc.h"

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

namespace libcamera {

namespace ipa::mt6833::algorithms {

LOG_DEFINE_CATEGORY(MT6833Blc)

/**
 * \copydoc libcamera::ipa::Algorithm::init
 */
int BlackLevelCorrection::init(IPAContext &context,
			       [[maybe_unused]] const ValueNode &tuningData)
{
	auto blackLevel = context.camHelper->blackLevel();
	if (!blackLevel) {
		LOG(MT6833Blc, Warning) << "No black level known for the sensor";
		return 0;
	}

	/* From 16 bits to the block's 12 */
	level_ = *blackLevel >> 4;

	return 0;
}

/**
 * \copydoc libcamera::ipa::Algorithm::prepare
 */
void BlackLevelCorrection::prepare([[maybe_unused]] IPAContext &context,
				   const uint32_t frame,
				   [[maybe_unused]] IPAFrameContext &frameContext,
				   Params *params)
{
	auto fill = [&](auto config) {
		config.setEnabled(true);

		config->r = level_;
		config->gr = level_;
		config->gb = level_;
		config->b = level_;
	};

	if (frame == 0)
		fill(params->raw.block<RawBlock::Blc>());
	if (params->photo)
		fill(params->photo->block<DipBlock::Blc>());
}

/**
 * \copydoc libcamera::ipa::Algorithm::process
 */
void BlackLevelCorrection::process([[maybe_unused]] IPAContext &context,
				   [[maybe_unused]] const uint32_t frame,
				   [[maybe_unused]] IPAFrameContext &frameContext,
				   [[maybe_unused]] const mt6833_raw_stats *stats,
				   ControlList &metadata)
{
	const int32_t level = level_ << 4;

	metadata.set(controls::SensorBlackLevels, { level, level, level, level });
}

REGISTER_IPA_ALGORITHM(BlackLevelCorrection, "BlackLevelCorrection")

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
