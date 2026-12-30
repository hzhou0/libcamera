/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2021-2022, Ideas On Board
 *
 * MediaTek MT6833 white balance
 */

#pragma once

#include <optional>
#include <utility>
#include <vector>
#include <libipa/awb.h>
#include <libipa/fixedpoint.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::mt6833::algorithms {

class Awb : public Algorithm
{
public:
	Awb() = default;
	~Awb() = default;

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
	struct Light {
		double left;
		double right;
		double bottom;
		double top;
		/* By brightness, one for each stop */
		std::vector<double> weights;
	};

	std::optional<RGB<double>> calculateGains(const mt6833_raw_stats *stats,
						  const RGB<double> &colourGains,
						  unsigned int windowPixels, double lv) const;
	unsigned int estimateColourTemperature(const RGB<double> &gains) const;

	AwbAlgorithm<UQ<4, 9>> awb_;
	/* Red gain and colour temperature of known lights, by rising red gain */
	std::vector<std::pair<double, double>> temperatures_;
	std::vector<Light> lights_;
};

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
