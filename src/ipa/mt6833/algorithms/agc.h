/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2021-2023, Ideas On Board
 *
 * MediaTek MT6833 exposure and gain control
 */

#pragma once

#include <libipa/agc.h>

#include "metering.h"

#include "algorithm.h"

namespace libcamera {

namespace ipa::mt6833::algorithms {

class Agc : public Algorithm
{
public:
	Agc() = default;
	~Agc() = default;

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
	AgcAlgorithm agc_;
	Metering metering_;
};

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
