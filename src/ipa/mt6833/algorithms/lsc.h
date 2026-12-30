/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * MediaTek MT6833 lens shading correction
 */

#pragma once

#include <array>
#include <string>

#include <libipa/fixedpoint.h>
#include <libipa/lsc.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::mt6833::algorithms {

class LensShadingCorrection : public Algorithm
{
public:
	LensShadingCorrection() = default;
	~LensShadingCorrection() = default;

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
	LscAlgorithm<UQ<4, 12>> lsc_;
	/* The names of the colours in the order in which the sensor sends them */
	std::array<std::string, 4> colours_;
	unsigned int colourTemperature_;
};

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
