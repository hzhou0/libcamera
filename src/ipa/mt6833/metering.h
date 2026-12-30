/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * MediaTek MT6833 exposure metering
 */

#pragma once

#include <vector>

#include <linux/media/mediatek/mt6833-isp.h>

#include "libcamera/internal/value_node.h"

#include "libipa/colours.h"
#include "libipa/histogram.h"

namespace libcamera {

namespace ipa::mt6833 {

class Metering
{
public:
	struct Result {
		/* The scene's brightness in stops */
		double lv;
		/* What to multiply the exposure with */
		double gain;
		Histogram histogram;
	};

	int init(const ValueNode &tuningData);
	Result measure(const mt6833_raw_stats *stats, unsigned int windowPixels,
		       double exposure, const RGB<double> &gains) const;

private:
	/* Values at a few points, blended in between */
	using Curve = std::vector<double>;
	using Table = std::vector<Curve>;

	struct Place {
		double place;
		Table bright;
		Table midtones;
	};

	struct {
		Curve lv;
		Curve target;
		Curve boost;
	} average_;
	struct {
		Curve lv;
		Curve share;
		Curve range;
		Table targets;
	} bright_;
	struct {
		Curve lv;
		Curve range;
		Table targets;
	} midtones_;
	struct {
		Curve lv;
		Curve range;
		std::vector<Place> places;
	} weights_;
};

} /* namespace ipa::mt6833 */

} /* namespace libcamera */
