/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * MediaTek MT6833 tone curves
 */

#pragma once

#include <array>
#include <span>
#include <stdint.h>
#include <vector>

#include <linux/media/mediatek/mt6833-isp.h>

#include "libcamera/internal/value_node.h"

namespace libcamera {

namespace ipa::mt6833 {

class LocalToneCurve
{
public:
	struct Result {
		/* Eight points, in the units of the tone map */
		std::array<double, MT6833_DIP_LCE_POINTS> in;
		std::array<double, MT6833_DIP_LCE_POINTS> out;
		/* 64 is 1.0 */
		double maxSlope;
		/* From dark to bright, 0 to 10 */
		double range;
	};

	int init(const ValueNode &tuningData);
	Result compute(const mt6833_tone_map &map, double lv) const;

private:
	using Curve = std::vector<double>;

	double brightEnd(std::span<const double> all) const;
	double darkEnd(std::span<const double> all, std::span<const double> detail,
		       std::span<const double> weighted) const;
	double targetFor(std::span<const double> all, std::span<const double> weighted,
			 double lv) const;
	std::vector<double> targetCurve(std::span<const double> all, double lv, double target,
					double range) const;
	double maxSlope(std::span<const double> differences) const;

	/* The brightness that the rule works with, 12 bits */
	Curve gammaIn_;
	Curve gammaOut_;

	Curve target_;
	Curve maxTarget_;
	Curve maxGain_;
	Curve backlightShare_;
	Curve backlightStart_;
	Curve flatStart_;
	Curve flatEnd_;
	Curve spreadLv_;
	Curve darkSpread_;
	Curve brightSpread_;
	std::vector<Curve> darkStrength_;
	std::vector<Curve> brightStrength_;
	Curve slopes_;
};

class GlobalToneCurve
{
public:
	using Result = std::array<unsigned int, MT6833_DIP_DCE_POINTS>;

	int init(const ValueNode &tuningData);
	Result compute(std::span<const mt6833_dip_stats> strips, double lv, double range) const;

	static Result identity();

private:
	static constexpr unsigned int kParts = 2;

	std::vector<double> maxSlope_;
	std::array<std::vector<std::vector<double>>, kParts> strength_;
};

} /* namespace ipa::mt6833 */

} /* namespace libcamera */
