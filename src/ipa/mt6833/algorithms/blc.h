/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2021-2022, Ideas On Board
 *
 * MediaTek MT6833 black level correction
 */

#pragma once

#include "algorithm.h"

namespace libcamera {

namespace ipa::mt6833::algorithms {

class BlackLevelCorrection : public Algorithm
{
public:
	BlackLevelCorrection() = default;
	~BlackLevelCorrection() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext, Params *params) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext, const mt6833_raw_stats *stats,
		     ControlList &metadata) override;

private:
	uint16_t level_ = 0;
};

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
