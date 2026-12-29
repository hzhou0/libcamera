/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Ideas On Board
 *
 * MediaTek MT6833 gamma
 */

#pragma once

#include <libipa/fixedpoint.h>
#include <libipa/gamma.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::mt6833::algorithms {

class Gamma : public Algorithm
{
public:
	Gamma() = default;
	~Gamma() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPACameraSensorInfo &configInfo) override;
	void queueRequest(IPAContext &context, const uint32_t frame,
			  IPAFrameContext &frameContext,
			  const ControlList &controls) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext, Params *params) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext, const mt6833_raw_stats *stats,
		     ControlList &metadata) override;

private:
	GammaAlgorithm<MT6833_DIP_GGM_POINTS, UQ<0, 10>> gamma_;
};

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
