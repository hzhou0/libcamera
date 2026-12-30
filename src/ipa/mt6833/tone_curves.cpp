/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * MediaTek MT6833 tone curves
 */

#include "tone_curves.h"

#include <algorithm>
#include <cmath>
#include <errno.h>
#include <numeric>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include "tables.h"

/**
 * \file tone_curves.h
 */

namespace libcamera {

namespace ipa::mt6833 {

/**
 * \class LocalToneCurve
 * \brief The curve that brightens dark areas
 *
 * This is the rule of the vendor's camera without its case for faces. It assumes
 * that the brightness of a good picture is spread like a normal distribution
 * around a target. The curve moves the picture's histogram some of the way there.
 * How far depends on how bright the scene is and on its range from dark to bright.
 */

/**
 * \class GlobalToneCurve
 * \brief The curve that adds contrast where the picture has detail
 *
 * This is the rule of the vendor's camera. The histogram of the details is cut in
 * two at the mean brightness, and each part is spread out over the range that it
 * already has.
 */

LOG_DEFINE_CATEGORY(MT6833Tone)

namespace {

/* Tables have a column for each stop of the scene's brightness, and rows by range */
const std::vector<double> kLv = [] {
	std::vector<double> nodes(19);
	std::iota(nodes.begin(), nodes.end(), 0.0);
	return nodes;
}();
const std::vector<double> kRanges = [] {
	std::vector<double> nodes(11);
	std::iota(nodes.begin(), nodes.end(), 0.0);
	return nodes;
}();

/* The tone map's units: 1024 * log10 of a 12-bit value */
constexpr double kLogScale = 1024.0;
constexpr double kMaxLog = 3699.0;
constexpr double kMaxValue = 4095.0;
constexpr unsigned int kBins = MT6833_TONE_MAP_BINS;
constexpr double kLogPerBin = 32.0;

/* The shares of the picture that its bright and its dark end are above and below */
constexpr double kBrightShare = 0.8;
constexpr double kDarkShare = 0.6;
constexpr double kBrightestShare = 0.98;
constexpr double kBrightestStart = 3560.0;
/* Subtracted from the range between them, and the range of a table's row */
constexpr double kRangeOffset = 500.0;
constexpr double kRangePerRow = 100.0;

/* Dark parts with detail count less as the dark end */
constexpr double kDetailShare = 0.8;
constexpr double kDetailRatio = 2.0;
constexpr double kDetailWeight = 0.5;

/* Flat areas: the bins that count, and what is noise */
constexpr double kFlatBins = 116.625;
constexpr double kFlatNoise = 0.05;
constexpr double kFlatShare = 0.4;

/* The input values of the curve */
constexpr std::array<double, 22> kPoints = {
	0, 8, 16, 32, 64, 128, 256, 512, 768, 1024, 1280,
	1536, 1792, 2048, 2304, 2560, 2816, 3072, 3328, 3584, 3840, 4095
};
/* From here on the curve may not brighten */
constexpr unsigned int kFirstBright = 17;
/* The last point of the dark part */
constexpr unsigned int kLastDark = 7;

/* The hardware's points between black and white, as shares of the picture */
constexpr std::array<double, 6> kShares = { 0.001, 0.002, 0.25, 0.5, 0.75, 0.95 };

constexpr double kSlopeOne = 64.0;
constexpr double kSlopeShare = 0.02;
constexpr unsigned int kSlopeBins = 12;
constexpr unsigned int kSlopeBinsUsed = 4;

double toLog(double value)
{
	return value < 1.0 ? 0.0 : kLogScale * std::log10(value);
}

double fromLog(double value)
{
	return std::pow(10.0, value / kLogScale);
}

double mix(double a, double b, double t)
{
	return a + (b - a) * t;
}

double sum(std::span<const double> bins)
{
	return std::accumulate(bins.begin(), bins.end(), 0.0);
}

/* Bins count as single values. The one that contains \a end counts in part. */
struct Part {
	double count = 0.0;
	double mean = 0.0;
};

Part below(std::span<const double> bins, double end)
{
	Part part;

	for (unsigned int i = 0; i < bins.size() && i * kLogPerBin < end + kLogPerBin; i++) {
		double weight = std::min(1.0, end / kLogPerBin + 1.0 - i);
		part.count += bins[i] * weight;
		part.mean += bins[i] * weight * i * kLogPerBin;
	}
	part.mean = part.count > 0.0 ? part.mean / part.count : 0.0;

	return part;
}

Part above(std::span<const double> bins, double start)
{
	Part part;

	for (unsigned int i = 0; i < bins.size(); i++) {
		double weight = std::clamp(i + 1.0 - start / kLogPerBin, 0.0, 1.0);
		part.count += bins[i] * weight;
		part.mean += bins[i] * weight * i * kLogPerBin;
	}
	part.mean = part.count > 0.0 ? part.mean / part.count : 0.0;

	return part;
}

/* The brightness that \a share of the pixels are below */
double position(std::span<const double> bins, double share)
{
	double wanted = share * sum(bins), count = 0.0;

	for (unsigned int i = 0; i < bins.size(); i++) {
		if (bins[i] > 0.0 && count + bins[i] >= wanted)
			return i ? (i - 1 + (wanted - count) / bins[i]) * kLogPerBin : 0.0;
		count += bins[i];
	}

	return 0.0;
}

/* The inverse of the normal distribution, limited to 3.2 */
double normalPosition(double share)
{
	double low = -3.2, high = 3.2;

	for (unsigned int i = 0; i < 20; i++) {
		double middle = (low + high) / 2;
		if (std::erfc(-middle / std::sqrt(2.0)) / 2 < share)
			low = middle;
		else
			high = middle;
	}

	return (low + high) / 2;
}

bool parseLvCurve(const ValueNode &node, std::vector<double> &values)
{
	return parseCurve(node, values, kLv.size());
}

} /* namespace */

int LocalToneCurve::init(const ValueNode &tuningData)
{
	const ValueNode &spread = tuningData["spread"];

	if (!parseNodes(tuningData["gamma"]["in"], gammaIn_) ||
	    !parseNodes(tuningData["gamma"]["out"], gammaOut_) ||
	    gammaIn_.size() != gammaOut_.size() ||
	    !parseLvCurve(tuningData["target"], target_) ||
	    !parseLvCurve(tuningData["max-target"], maxTarget_) ||
	    !parseLvCurve(tuningData["max-gain"], maxGain_) ||
	    !parseLvCurve(tuningData["backlight"]["share"], backlightShare_) ||
	    !parseLvCurve(tuningData["backlight"]["start"], backlightStart_) ||
	    !parseLvCurve(tuningData["flat"]["start"], flatStart_) ||
	    !parseLvCurve(tuningData["flat"]["end"], flatEnd_) ||
	    !parseNodes(spread["lv"], spreadLv_) ||
	    !parseCurve(spread["dark"], darkSpread_, spreadLv_.size()) ||
	    !parseCurve(spread["bright"], brightSpread_, spreadLv_.size()) ||
	    !parseTable(tuningData["dark-strength"], darkStrength_, kRanges.size(), kLv.size()) ||
	    !parseTable(tuningData["bright-strength"], brightStrength_, kRanges.size(),
			kLv.size()) ||
	    !parseCurve(tuningData["slopes"], slopes_, kSlopeBins)) {
		LOG(MT6833Tone, Error) << "Invalid values for the local tone curve";
		return -EINVAL;
	}

	return 0;
}

double LocalToneCurve::brightEnd(std::span<const double> all) const
{
	const Part bright = above(all, position(all, kBrightShare));
	const double brighter = above(all, bright.mean).count;
	const double brightest = above(all, position(all, kBrightestShare)).mean;

	/* More below the mean than above it means that few pixels are very bright */
	double uneven = brighter > 0.0 ? ramp(bright.count / brighter, 2.0, 3.0) : 0.0;

	return mix(bright.mean, brightest,
		   uneven * ramp(brightest, kBrightestStart, kMaxLog));
}

double LocalToneCurve::darkEnd(std::span<const double> all, std::span<const double> detail,
			       std::span<const double> weighted) const
{
	const double end = position(all, kDarkShare);
	const double dark = below(all, end).mean;

	/* How strong the detail is in the bins up to the dark end */
	double ratio = 0.0, weights = 0.0;
	for (unsigned int i = 0; i < kBins; i++) {
		double weight = std::clamp(dark / kLogPerBin + 1.0 - i, 0.0, 1.0);
		if (detail[i] <= 0.0 || weight <= 0.0)
			continue;
		ratio += std::clamp(weighted[i] / detail[i], 1.0, 10.0) * weight;
		weights += weight;
	}
	ratio = weights > 0.0 ? ratio / weights : 1.0;

	double raised = mix(dark, below(all, position(all, kDetailShare)).mean,
			    ramp(ratio, 1.0, kDetailRatio));

	/* Whether more of the detail is there than of the picture */
	double allShare = below(all, dark).count / std::max(sum(all), 1.0);
	double detailShare = below(weighted, dark).count / std::max(sum(weighted), 1.0);
	double weight = 0.0;
	if (detailShare > allShare)
		weight = detailShare >= kDetailWeight ? 1.0 : ramp(detailShare, allShare,
								   kDetailWeight);
	raised = mix(dark, raised, weight);

	weight = ramp(below(detail, end).count / std::max(sum(detail), 1.0), kDarkShare, 1.0);

	return mix(raised, below(all, position(detail, kDarkShare)).mean, weight);
}

/* The brightness for the middle of the picture, 12 bits after the gamma */
double LocalToneCurve::targetFor(std::span<const double> all,
				 std::span<const double> weighted, double lv) const
{
	std::array<double, kBins> flat{};
	const double noise = kFlatNoise * sum(all);
	double count = 0.0, mean = 0.0;

	for (unsigned int i = 0; i < kBins; i++) {
		double weight = std::clamp(kFlatBins - i, 0.0, 1.0);
		flat[i] = std::max(weighted[i] - noise, 0.0);
		count += weighted[i] * weight;
		mean += weighted[i] * weight * i * kLogPerBin;
	}
	mean = count > 0.0 ? mean / count : 0.0;

	const Part dark = below(flat, mean);
	const double average = below(all, kMaxLog).mean + kLogPerBin / 2;
	const double share = count > 0.0 ? std::min(dark.count / count / kFlatShare, 1.0) : 0.0;
	const double middle = mix(average, dark.mean,
				  share * ramp(average, toLog(evalCurve(kLv, flatStart_, lv)),
					       toLog(evalCurve(kLv, flatEnd_, lv))));
	double target = evalCurve(gammaIn_, gammaOut_, fromLog(middle));

	/* A bright background makes the rest look dark */
	const double wanted = evalCurve(kLv, target_, lv);
	if (target < wanted) {
		double bright = above(all, position(all, 1.0 - evalCurve(kLv, backlightShare_,
									 lv))).mean;
		target = mix(target, wanted,
			     ramp(bright, toLog(evalCurve(kLv, backlightStart_, lv)), kMaxLog));
	}

	return std::min(target, evalCurve(kLv, maxTarget_, lv));
}

/* The output for each of kPoints */
std::vector<double> LocalToneCurve::targetCurve(std::span<const double> all, double lv,
						double target, double range) const
{
	constexpr unsigned int kNumPoints = kPoints.size();
	const double dark = evalTable(kRanges, kLv, darkStrength_, range, lv);
	const double bright = evalTable(kRanges, kLv, brightStrength_, range, lv);
	const double darkSpread = evalCurve(spreadLv_, darkSpread_, lv);
	const double brightSpread = evalCurve(spreadLv_, brightSpread_, lv);
	const double maxGain = std::clamp(evalCurve(kLv, maxGain_, lv), 1.0, 6.0);
	const double total = std::max(sum(all), 1.0);
	std::array<double, kNumPoints> shares{}, gains{};
	std::array<bool, kNumPoints> limited{};

	/* How far the target's distribution reaches to both sides */
	double darkScale = dark <= 0.5 ? mix(1.0, darkSpread, 2 * dark) : 2 * darkSpread * dark;
	double brightScale = bright <= 0.5 ? mix(5.0, brightSpread, 2 * bright) :
					     mix(brightSpread, 1.0, 2 * bright - 1.0);
	darkScale = std::clamp(darkScale, 1.0, 8.0);
	brightScale = std::clamp(brightScale, 1.0, 5.0);

	for (unsigned int i = 0; i < kNumPoints; i++) {
		/* The pixels up to the end of the point's bin after the gamma */
		double bin = std::floor(evalCurve(gammaIn_, gammaOut_, kPoints[i]) / 32) + 1;
		double end = toLog(evalCurve(gammaOut_, gammaIn_, bin * 32)) / kLogPerBin;
		for (unsigned int j = 0; j < kBins && j < end; j++)
			shares[i] += all[j] * std::min(end - j, 1.0) / total;
		if (!i)
			continue;

		double z = normalPosition(shares[i]);
		double out = z > 0.0 ? target + z * (kMaxValue - target) / brightScale :
				       target + z * target / darkScale;
		out = std::clamp(out, 1.0, kMaxValue);
		gains[i] = evalCurve(gammaOut_, gammaIn_, out) / kPoints[i];
	}

	/* Points without pixels in between get the same gain */
	for (int i = kNumPoints - 2; i >= 0; i--) {
		if (shares[i + 1] - shares[i] < 0.0005)
			gains[i] = gains[i + 1];
	}

	for (unsigned int i = 0; i < kNumPoints; i++) {
		if (i >= kFirstBright)
			gains[i] = std::min(gains[i], 1.0);
		limited[i] = gains[i] > maxGain;
		gains[i] = std::clamp(gains[i], 1.0, maxGain);
	}

	for (unsigned int i = kLastDark + 1; i < kNumPoints - 1; i++)
		gains[i] = (gains[i - 1] + gains[i + 1]) / 2;
	for (unsigned int i = kLastDark - 1; i > 0; i--)
		gains[i] = (gains[i - 1] + gains[i + 1]) / 2;

	/* The brighter half may not get more gain than the middle */
	auto half = std::find_if(shares.begin(), shares.end(),
				 [](double share) { return share > 0.5; });
	if (half != shares.begin() && half != shares.end()) {
		unsigned int i = half - shares.begin();
		double limit = mix(gains[i - 1], gains[i],
				   (0.5 - shares[i - 1]) / (shares[i] - shares[i - 1]));
		for (; i < kNumPoints; i++) {
			limit = std::min(limit, gains[i]);
			gains[i] = limit;
		}
	}

	/* If the limit cut into the dark part, use all of what it allows */
	if (std::any_of(limited.begin(), limited.begin() + kLastDark,
			[](bool cut) { return cut; })) {
		auto line = [&](unsigned int i) {
			return mix(1.0, gains[kLastDark], kPoints[i] / kPoints[kLastDark]);
		};
		double scale = 10.0;
		bool found = false;

		for (unsigned int i = 0; i < kLastDark; i++) {
			if (gains[i] > line(i) && maxGain > line(i)) {
				scale = std::min(scale, (maxGain - line(i)) / (gains[i] - line(i)));
				found = true;
			}
		}
		for (unsigned int i = 0; found && i < kLastDark; i++) {
			if (gains[i] > line(i))
				gains[i] = line(i) + (gains[i] - line(i)) * scale;
		}
	}

	std::vector<double> curve(kNumPoints);
	for (unsigned int i = 1; i < kNumPoints; i++)
		curve[i] = std::min(std::max(kPoints[i] * gains[i], curve[i - 1] + 1.0),
				    kMaxValue - (kNumPoints - 1 - i));

	return curve;
}

double LocalToneCurve::maxSlope(std::span<const double> differences) const
{
	/* The vendor adds the 128 bins up by the lowest two bits of their number. */
	std::array<double, kSlopeBins> bins{};
	for (unsigned int i = 0; i < differences.size(); i++)
		bins[i % kSlopeBinsUsed] += differences[i];

	double wanted = kSlopeShare * sum(bins), count = 0.0;
	for (int i = kSlopeBins - 1; i >= 0; i--) {
		if (bins[i] > 0.0 && count + bins[i] >= wanted) {
			double place = i + 1 - (wanted - count) / bins[i];
			unsigned int left = std::min<unsigned int>(place, kSlopeBins - 1);
			unsigned int right = std::min(left + 1, kSlopeBins - 1);
			return kSlopeOne + mix(slopes_[left], slopes_[right], place - left);
		}
		count += bins[i];
	}

	return kSlopeOne;
}

LocalToneCurve::Result LocalToneCurve::compute(const mt6833_tone_map &map, double lv) const
{
	std::array<std::array<double, kBins>, MT6833_TONE_MAP_HISTOGRAMS> bins;

	for (const auto &[i, histogram] : utils::enumerate(map.histograms))
		for (const auto &[j, bin] : utils::enumerate(histogram))
			bins[i][j] = bin[0] << 16 | bin[1] << 8 | bin[2];

	const double range = (brightEnd(bins[0]) - darkEnd(bins[0], bins[1], bins[2]) -
			      kRangeOffset) / kRangePerRow;
	const double target = targetFor(bins[0], bins[2], lv);
	const std::vector<double> curve = targetCurve(bins[0], lv, target, range);
	Result result{};

	for (const auto &[i, share] : utils::enumerate(kShares)) {
		double in = std::max(std::round(position(bins[0], share)), result.in[i] + 1.0);
		result.in[i + 1] = std::min(in, kMaxLog - (kShares.size() - i));
	}
	result.in.back() = kMaxLog;
	result.out.back() = kMaxLog;
	for (unsigned int i = 1; i < result.in.size() - 1; i++) {
		double out = toLog(evalCurve({ kPoints.begin(), kPoints.end() }, curve,
					     fromLog(result.in[i])));
		result.out[i] = std::clamp(out, result.in[i], kMaxLog);
	}

	result.maxSlope = maxSlope(bins[3]);
	result.range = std::clamp(range, 0.0, kRanges.back());

	LOG(MT6833Tone, Debug)
		<< "Brightness " << lv << ", range " << range << ", target " << target;

	return result;
}

/* The input of point i is 16 * (i + 1) */
namespace {

constexpr unsigned int kCurveBins = MT6833_DIP_STATS_BINS;
constexpr unsigned int kCurveStep = 16;
constexpr double kCurveOne = 1024.0;
constexpr double kHistogramOne = 1024.0;

/* Shares of the picture at the ends of the two parts */
constexpr double kDarkestShare = 20.0;
constexpr double kBrightestCount = 1004.0;

/* From how much flat area on the whole picture counts, and not only the detail */
constexpr double kFlatRatioStart = 717.0 / 1024;
constexpr double kFlatRatioEnd = 950.0 / 1024;

/* Bins at both sides to smooth the curve with */
constexpr int kSmooth = 7;

double meanBin(std::span<const double> bins, unsigned int first, unsigned int last)
{
	double count = 0.0, mean = 0.0;

	for (unsigned int i = first; i <= last; i++) {
		count += bins[i];
		mean += bins[i] * i;
	}

	return count > 0.0 ? std::floor(mean / count + 0.5) : first;
}

/* The last bin before the sum gets to \a wanted */
unsigned int findBin(std::span<const double> bins, unsigned int last, double wanted)
{
	double count = 0.0;

	for (unsigned int i = 0; i <= last; i++) {
		count += bins[i];
		if (count == wanted)
			return i;
		if (count > wanted)
			return i ? i - 1 : 0;
	}

	return 0;
}

void normalise(std::span<double> bins)
{
	double total = sum(bins);

	for (double &bin : bins)
		bin = std::min(std::floor(bin * kHistogramOne / total + 0.5), kHistogramOne);
}

} /* namespace */

int GlobalToneCurve::init(const ValueNode &tuningData)
{
	if (!parseLvCurve(tuningData["max-slope"], maxSlope_) ||
	    !parseTable(tuningData["dark-strength"], strength_[0], kRanges.size(), kLv.size()) ||
	    !parseTable(tuningData["bright-strength"], strength_[1], kRanges.size(),
			kLv.size())) {
		LOG(MT6833Tone, Error) << "Invalid values for the global tone curve";
		return -EINVAL;
	}

	return 0;
}

GlobalToneCurve::Result GlobalToneCurve::identity()
{
	Result result;
	for (unsigned int i = 0; i < result.size(); i++)
		result[i] = (i + 1) * kCurveStep;

	return result;
}

GlobalToneCurve::Result GlobalToneCurve::compute(std::span<const mt6833_dip_stats> strips,
						 double lv, double range) const
{
	std::array<double, kCurveBins> luma{}, detail{}, flat;

	for (const mt6833_dip_stats &strip : strips) {
		for (unsigned int i = 0; i < kCurveBins; i++) {
			luma[i] += strip.luma[i];
			detail[i] += strip.detail[i];
		}
	}
	if (sum(luma) <= 0.0 || sum(detail) <= 0.0)
		return identity();

	for (unsigned int i = 0; i < kCurveBins; i++)
		flat[i] = std::max(luma[i] - std::floor(detail[i] / 8), 0.0);
	const std::array<double, kCurveBins> allFlat = flat, all = luma;
	normalise(luma);
	normalise(detail);
	if (sum(flat) > 0.0)
		normalise(flat);

	unsigned int first = 0, last = kCurveBins - 1;
	while (first < last && !luma[first])
		first++;
	while (last > first && !luma[last])
		last--;

	const std::array<unsigned int, kParts + 1> ends = {
		static_cast<unsigned int>(meanBin(luma, first,
						  std::max(findBin(luma, last, kDarkestShare),
							   first))),
		static_cast<unsigned int>(meanBin(luma, first, last)),
		static_cast<unsigned int>(meanBin(luma, findBin(luma, last, kBrightestCount),
						  last)),
	};

	const Result line = identity();
	std::array<double, kCurveBins> curve;
	std::copy(line.begin(), line.end(), curve.begin());
	bool steep = false;

	for (unsigned int part = 0; part < kParts; part++) {
		/* The bin in the middle belongs to the first part */
		const unsigned int start = ends[part] + (part ? 1 : 0), end = ends[part + 1];
		if (ends[part] >= end)
			continue;

		/* Without much detail, count all pixels */
		const unsigned int flatEnd = part + 1 == kParts ? end : end - 1;
		double count = 0.0, flatCount = 0.0;
		for (unsigned int i = ends[part]; i <= flatEnd; i++) {
			count += all[i];
			flatCount += allFlat[i];
		}
		double share = count > 0.0 ? ramp(flatCount / count, kFlatRatioStart,
						  kFlatRatioEnd) : 0.0;
		for (unsigned int i = ends[part]; i <= flatEnd; i++)
			detail[i] = std::floor(mix(detail[i], flat[i], share) + 0.5);

		const auto [low, high] = std::minmax_element(detail.begin() + start,
							     detail.begin() + end + 1);
		const double min = *low, max = *high;
		if (max <= 0.0)
			continue;

		/* Cut the highest bins, by a share of the area above the lowest one */
		const double strength = evalTable(kRanges, kLv, strength_[part], range, lv);
		double area = 0.0;
		for (unsigned int i = start; i <= end; i++)
			area += detail[i] - min;
		double limit = max, cut = 0.0;
		while (area > 0.0 && limit > min + 1.0) {
			for (unsigned int i = start; i <= end; i++)
				cut += detail[i] >= limit;
			if (cut * kHistogramOne >= area * (kHistogramOne - strength))
				break;
			limit -= 1.0;
		}

		/* Spread the rest */
		double total = 0.0, output = start * kCurveStep;
		for (unsigned int i = start; i <= end; i++)
			total += std::min(detail[i], limit);
		if (total <= 0.0)
			continue;
		const double room = (end - ends[part] + 1) * kCurveStep;
		for (unsigned int i = start; i <= end; i++) {
			output += std::floor(std::min(detail[i], limit) * room / total + 0.5);
			curve[i] = std::min(output, kCurveOne);
		}

		/* Blend with a straight line if it is too steep somewhere */
		double slope = 0.0;
		for (unsigned int i = start; i <= end; i++)
			slope = std::max(slope, (curve[i] - (i ? curve[i - 1] : 0.0)) / kCurveStep);
		const double maxSlope = std::max(evalCurve(kLv, maxSlope_, lv), 1.0);
		double blend = 0.0;
		if (slope > maxSlope) {
			blend = (maxSlope - 1.0) / (slope - 1.0);
			steep = true;
		}
		/* As in the vendor's rule, this also makes a part behind a steep one straight. */
		for (unsigned int i = start; steep && i <= end; i++)
			curve[i] = std::floor(mix(line[i], curve[i], blend) + 0.5);
	}

	Result result;
	for (int i = 0; i < static_cast<int>(kCurveBins); i++) {
		int width = std::min({ kSmooth, i, static_cast<int>(kCurveBins) - 1 - i });
		double mean = std::accumulate(curve.begin() + i - width,
					      curve.begin() + i + width + 1, 0.0) /
			      (2 * width + 1);
		result[i] = std::lround(mean);
	}
	for (unsigned int i = 1; i < result.size(); i++) {
		result[i - 1] = std::min<unsigned int>(result[i - 1], kCurveOne - result.size() + i);
		result[i] = std::max(result[i], result[i - 1] + 1);
	}
	result.back() = kCurveOne;

	return result;
}

} /* namespace ipa::mt6833 */

} /* namespace libcamera */
