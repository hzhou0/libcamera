/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024-2026, Ideas On Board
 *
 * MediaTek MT6833 colour correction matrix
 */

#pragma once

#include <vector>

#include <libcamera/internal/matrix.h>
#include <libcamera/internal/vector.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::mt6833::algorithms {

class Ccm : public Algorithm
{
public:
	Ccm() = default;
	~Ccm() = default;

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
		/* White balance gains of red and blue */
		Vector<double, 2> gains;
		Matrix<float, 3, 3> ccm;
	};

	Matrix<float, 3, 3> matrixForGains(const RGB<double> &gains) const;

	/* By rising red gain */
	std::vector<Light> lights_;
};

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
