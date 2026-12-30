/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * MediaTek MT6833 tone curves
 */

#pragma once

#include <optional>

#include "tone_curves.h"

#include "algorithm.h"

namespace libcamera {

namespace ipa::mt6833::algorithms {

class ToneCurves : public Algorithm
{
public:
	ToneCurves() = default;
	~ToneCurves() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPACameraSensorInfo &configInfo) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext, Params *params) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext, const mt6833_raw_stats *stats,
		     ControlList &metadata) override;

private:
	void prepareLocal(DipParams &dip, const Size &sensor, const Rectangle &crop,
			  const Size &output) const;

	LocalToneCurve localCurve_;
	std::optional<GlobalToneCurve> globalCurve_;

	std::optional<LocalToneCurve::Result> local_;
	GlobalToneCurve::Result global_;
};

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
