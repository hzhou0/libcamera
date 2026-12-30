/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * MediaTek MT6833 exposure metering
 */

#include "metering.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <errno.h>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

/**
 * \file metering.h
 */

namespace libcamera {

namespace ipa::mt6833 {

/**
 * \class Metering
 * \brief The exposure that a scene needs
 *
 * This is the rule of the vendor's camera without its cases for faces and night
 * mode. It has a wanted value for the mean of the whole picture, for the brightest
 * pixels and for the midtones. The gains that lead there are blended. The wanted
 * values and the weights depend on how bright the scene is and on its range from
 * dark to bright.
 */

LOG_DEFINE_CATEGORY(MT6833Metering)

namespace {

/* The histograms of the statistics. Red is the first of the three colours. */
constexpr unsigned int kHistogramBins = 1024;
constexpr unsigned int kHistogramRed = 1;
constexpr unsigned int kBytesPerBin = 3;

/* Targets are on the 12-bit scale of the windows' means */
constexpr double kMaxValue = 4095.0;
constexpr double kValuesPerBin = 4.0;

/* What the picture should measure without tuning data */
constexpr double kFixedTarget = 700.0;

/* The brightness of a scene that measures kLvValue after a second at gain 1.0 */
constexpr double kLvAtOneSecond = 5.0;
constexpr double kLvValue = 752.0;

/* The picture is measured in 15 x 15 blocks, the outermost ones don't count */
constexpr unsigned int kBlocks = 15;
constexpr std::array<double, kBlocks> kBlockWeights = {
	0.0, 0.578, 0.672, 0.773, 0.875, 0.914, 0.953, 1.0,
	0.953, 0.914, 0.875, 0.773, 0.672, 0.578, 0.0
};

/* The shares of pixels that tell the range and where the midtones are */
constexpr double kRangeDark = 0.2;
constexpr double kRangeMidtones = 0.88;
constexpr double kRangeBright = 0.96;
constexpr double kMidtones = 0.85;

/* Scenes with less range than the second value count as having bright midtones */
constexpr double kFlatRange = 0.5;
constexpr double kNotFlatRange = 2.5;
constexpr double kFlatPlace = 0.65;

/* The place of the midtones between dark and bright where the boost starts and ends */
constexpr double kBoostStart = 0.5;
constexpr double kBoostEnd = 0.8;

double ramp(double x, double start, double end)
{
	return std::clamp((x - start) / (end - start), 0.0, 1.0);
}

/* Blend \a eval(index) between the two nodes around \a x */
template<typename Nodes, typename Eval>
double interpolate(const Nodes &nodes, double x, Eval eval)
{
	auto next = std::upper_bound(nodes.begin(), nodes.end(), x);
	if (next == nodes.begin())
		return eval(0);
	if (next == nodes.end())
		return eval(nodes.size() - 1);

	unsigned int i = next - nodes.begin();
	double t = (x - nodes[i - 1]) / (nodes[i] - nodes[i - 1]);

	return eval(i - 1) * (1 - t) + eval(i) * t;
}

double evalCurve(const std::vector<double> &nodes, const std::vector<double> &values,
		 double x)
{
	return interpolate(nodes, x, [&](unsigned int i) { return values[i]; });
}

double evalTable(const std::vector<double> &rows, const std::vector<double> &columns,
		 const std::vector<std::vector<double>> &values, double row, double column)
{
	return interpolate(rows, row, [&](unsigned int i) {
		return evalCurve(columns, values[i], column);
	});
}

bool parseCurve(const ValueNode &node, std::vector<double> &values, size_t size = 0)
{
	values = node.get<std::vector<double>>().value_or(std::vector<double>{});

	return !values.empty() && (!size || values.size() == size);
}

bool parseNodes(const ValueNode &node, std::vector<double> &values)
{
	return parseCurve(node, values) &&
	       std::is_sorted(values.begin(), values.end(), std::less_equal<>{});
}

bool parseTable(const ValueNode &node, std::vector<std::vector<double>> &values,
		size_t rows, size_t columns)
{
	for (const auto &row : node.asList()) {
		if (!parseCurve(row, values.emplace_back(), columns))
			return false;
	}

	return values.size() == rows;
}

/* All colours after the white balance */
Histogram colourHistogram(const mt6833_raw_stats *stats, const RGB<double> &gains)
{
	std::array<uint32_t, kHistogramBins> bins{};

	for (unsigned int colour = 0; colour < 3; colour++) {
		const uint8_t *data = stats->histograms + (kHistogramRed + colour) *
							  kHistogramBins * kBytesPerBin;

		for (unsigned int bin = 0; bin < kHistogramBins; bin++) {
			unsigned int balanced = std::min<unsigned int>(bin * gains[colour],
								       kHistogramBins - 1);

			bins[balanced] += data[0] | data[1] << 8 | data[2] << 16;
			data += kBytesPerBin;
		}
	}

	return Histogram(bins);
}

/* The largest colour of each window after the white balance */
double averageValue(const mt6833_raw_stats *stats, unsigned int windowPixels,
		    const RGB<double> &gains)
{
	double sum = 0.0, weights = 0.0;

	for (unsigned int row = 0; row < MT6833_RAW_WINDOWS_V; row++) {
		double rowWeight = kBlockWeights[row * kBlocks / MT6833_RAW_WINDOWS_V];

		for (unsigned int column = 0; column < MT6833_RAW_WINDOWS_H; column++) {
			const mt6833_raw_window &window = stats->windows[row][column];
			double weight = rowWeight *
				kBlockWeights[column * kBlocks / MT6833_RAW_WINDOWS_H];
			double value = 0.0;

			for (unsigned int colour = 0; colour < 3; colour++)
				value = std::max(value, (window.sum[colour] & 0xffffff) *
							gains[colour] / windowPixels);

			sum += weight * std::min(value, kMaxValue);
			weights += weight;
		}
	}

	return sum / weights;
}

} /* namespace */

/**
 * \brief Read the wanted values and weights
 * \param[in] tuningData The tuning data
 * \return 0 on success, or a negative error code
 */
int Metering::init(const ValueNode &tuningData)
{
	if (!tuningData) {
		LOG(MT6833Metering, Warning)
			<< "No metering in the tuning file, using a fixed target";
		return 0;
	}

	const ValueNode &average = tuningData["average"];
	const ValueNode &bright = tuningData["bright"];
	const ValueNode &midtones = tuningData["midtones"];
	const ValueNode &weights = tuningData["weights"];

	bool valid = parseNodes(average["lv"], average_.lv) &&
		     parseCurve(average["target"], average_.target, average_.lv.size()) &&
		     parseCurve(average["boost"], average_.boost, average_.lv.size()) &&
		     parseNodes(bright["lv"], bright_.lv) &&
		     parseCurve(bright["share"], bright_.share, bright_.lv.size()) &&
		     parseNodes(bright["range"], bright_.range) &&
		     parseTable(bright["targets"], bright_.targets, bright_.lv.size(),
				bright_.range.size()) &&
		     parseNodes(midtones["lv"], midtones_.lv) &&
		     parseNodes(midtones["range"], midtones_.range) &&
		     parseTable(midtones["targets"], midtones_.targets, midtones_.lv.size(),
				midtones_.range.size()) &&
		     parseNodes(weights["lv"], weights_.lv) &&
		     parseNodes(weights["range"], weights_.range);

	for (const auto &node : weights["places"].asList()) {
		Place &place = weights_.places.emplace_back();

		place.place = node["place"].get<double>(0.0);
		valid = valid &&
			parseTable(node["bright"], place.bright, weights_.lv.size(),
				   weights_.range.size()) &&
			parseTable(node["midtones"], place.midtones, weights_.lv.size(),
				   weights_.range.size());
	}

	if (!valid || weights_.places.empty()) {
		LOG(MT6833Metering, Error) << "Invalid metering in the tuning file";
		return -EINVAL;
	}

	return 0;
}

/**
 * \brief Measure a frame
 * \param[in] stats The frame's statistics
 * \param[in] windowPixels The number of red, or blue, pixels in a window
 * \param[in] exposure The frame's exposure time in seconds times its gain
 * \param[in] gains The white balance gains
 * \return The scene's brightness, the change that the exposure needs and the
 * histogram of all colours after the white balance
 */
Metering::Result Metering::measure(const mt6833_raw_stats *stats, unsigned int windowPixels,
				   double exposure, const RGB<double> &gains) const
{
	const Histogram histogram = colourHistogram(stats, gains);
	auto mean = [&](double low, double high) {
		return std::max(histogram.interQuantileMean(low, high) * kValuesPerBin, 1.0);
	};

	const double average = std::max(averageValue(stats, windowPixels, gains), 1.0);
	const double lv = kLvAtOneSecond + std::log2(average / kLvValue / exposure);

	if (weights_.places.empty())
		return { lv, kFixedTarget / average, histogram };

	const double dark = mean(0.0, kRangeDark);
	const double range = std::max(std::log2(mean(kRangeBright, 1.0) / dark), 0.001);
	const double midtones = std::log2(mean(kRangeDark, kRangeMidtones) / dark);
	const double place = midtones / range;

	/* The whole picture */
	const double flat = 1.0 - ramp(range, kFlatRange, kNotFlatRange);
	const double boost = ramp(place * (1.0 - flat) + kFlatPlace * flat,
				  kBoostStart, kBoostEnd) *
			     evalCurve(average_.lv, average_.boost, lv);
	const double averageGain = evalCurve(average_.lv, average_.target, lv) *
				   std::exp2(boost) / average;

	/* Its brightest pixels and the midtones */
	const double share = evalCurve(bright_.lv, bright_.share, lv);
	const double brightGain = evalTable(bright_.lv, bright_.range, bright_.targets,
					    lv, range) /
				  mean(1.0 - share, 1.0);
	const double midtonesGain = evalTable(midtones_.lv, midtones_.range,
					      midtones_.targets, lv, range - midtones) /
				    mean(kRangeDark, kMidtones);

	auto weight = [&](Table Place::*table) {
		std::vector<double> places;
		for (const Place &p : weights_.places)
			places.push_back(p.place);

		return interpolate(places, place, [&](unsigned int i) {
			return evalTable(weights_.lv, weights_.range,
					 weights_.places[i].*table, lv, range) / 100.0;
		});
	};
	const double brightWeight = weight(&Place::bright);
	const double midtonesWeight = weight(&Place::midtones);
	const double gain = brightGain * brightWeight + midtonesGain * midtonesWeight +
			    averageGain * (1.0 - brightWeight - midtonesWeight);

	LOG(MT6833Metering, Debug)
		<< "lv " << lv << " range " << range << " place " << place
		<< " average " << average << " bright " << mean(1.0 - share, 1.0)
		<< " midtones " << mean(kRangeDark, kMidtones) << " dark " << dark
		<< " gains " << averageGain << " " << brightGain << " " << midtonesGain
		<< " weights " << brightWeight << " " << midtonesWeight
		<< " gives " << gain;

	return { lv, gain, histogram };
}

} /* namespace ipa::mt6833 */

} /* namespace libcamera */
