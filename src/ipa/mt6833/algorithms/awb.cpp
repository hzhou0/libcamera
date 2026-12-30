/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2021-2022, Ideas On Board
 *
 * MediaTek MT6833 white balance
 */

#include "awb.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <numeric>

#include <libcamera/base/log.h>

#include <libipa/colours.h>

namespace libcamera {

namespace ipa::mt6833::algorithms {

LOG_DEFINE_CATEGORY(MT6833Awb)

namespace {

/* \todo There is no brightness estimate in lux yet. */
constexpr unsigned int kDefaultLux = 500;

/* Darker windows are mostly noise, on a 12-bit scale */
constexpr unsigned int kMinWindowMean = 16;

class MT6833AwbStats final : public AwbStats
{
public:
	MT6833AwbStats(const RGB<double> &rgbMeans)
		: rgbMeans_(rgbMeans)
	{
	}

	double computeColourError(const RGB<double> &gains) const override
	{
		/*
		 * Compute the sum of the squared colour error (non-greyness) as
		 * it appears in the log likelihood equation.
		 */
		double green = std::max(rgbMeans_.g(), 0.001);
		double deltaR = gains.r() * rgbMeans_.r() / green - 1.0;
		double deltaB = gains.b() * rgbMeans_.b() / green - 1.0;

		return deltaR * deltaR + deltaB * deltaB;
	}

	bool valid() const override
	{
		return rgbMeans_.g() > 0.0;
	}

	RGB<double> rgbMeans() const override
	{
		return rgbMeans_;
	}

private:
	RGB<double> rgbMeans_;
};

/* Statistics windows are joined to blocks of this size in both directions. */
constexpr unsigned int kWindowsPerBlock = 5;
constexpr unsigned int kBlocksH = MT6833_RAW_WINDOWS_H / kWindowsPerBlock;
constexpr unsigned int kBlocksV = MT6833_RAW_WINDOWS_V / kWindowsPerBlock;

/* Share of the blocks that have to look like a known light */
constexpr double kMinLightShare = 0.06;

/* The brightness value of the first weight */
constexpr double kFirstWeightLv = -4.0;

/* The mean of a block's windows that are neither dark nor have clipped pixels */
RGB<double> blockMeans(const mt6833_raw_stats *stats, unsigned int blockRow,
		       unsigned int blockCol, unsigned int windowPixels)
{
	const unsigned int unclipped = windowPixels / 4;
	RGB<double> sum{ 0.0 };
	unsigned int count = 0;

	for (unsigned int row = 0; row < kWindowsPerBlock; row++) {
		for (unsigned int col = 0; col < kWindowsPerBlock; col++) {
			const uint32_t *mean =
				stats->windows[blockRow * kWindowsPerBlock + row]
					      [blockCol * kWindowsPerBlock + col].mean;

			if ((mean[1] & 0xffff) < kMinWindowMean ||
			    std::any_of(mean, mean + 3, [&](uint32_t value) {
				    return value >> 24 < unclipped;
			    }))
				continue;

			sum += RGB<double>{ { static_cast<double>(mean[0] & 0xffff),
					      static_cast<double>(mean[1] & 0xffff),
					      static_cast<double>(mean[2] & 0xffff) } };
			count++;
		}
	}

	return count ? sum / count : RGB<double>{ 0.0 };
}

/*
 * A colour's place in the plane of the light areas: from blue to red light, and
 * from magenta to green, in 1/256 stops and turned a little.
 */
std::pair<double, double> chromaticity(const RGB<double> &means)
{
	constexpr double kAngle = -8.0 / 256;

	double red = std::log2(means.r() / means.g());
	double blue = std::log2(means.b() / means.g());
	double x = 256 * (blue - red);
	double y = 256 * (blue + red);

	return { x + y * kAngle, y - x * kAngle };
}

} /* namespace */

/**
 * \copydoc libcamera::ipa::Algorithm::init
 */
int Awb::init(IPAContext &context, const ValueNode &tuningData)
{
	for (const auto &node : tuningData["colourGains"].asList()) {
		auto ct = node["ct"].get<double>();
		auto gains = node["gains"].get<Vector<double, 2>>();

		if (ct && gains)
			temperatures_.emplace_back((*gains)[0], *ct);
	}
	std::sort(temperatures_.begin(), temperatures_.end());

	for (const auto &node : tuningData["lights"].asList()) {
		auto area = node["area"].get<std::vector<double>>();
		auto weights = node["weights"].get<std::vector<double>>();

		if (!area || area->size() != 4 || !weights || weights->empty()) {
			LOG(MT6833Awb, Error) << "Invalid light in the tuning file";
			return -EINVAL;
		}

		lights_.push_back({ (*area)[0], (*area)[1], (*area)[2], (*area)[3],
				    *weights });
	}

	return awb_.init(tuningData, context.ctrlMap);
}

/**
 * \brief Find the gains for the lights in the picture
 * \param[in] stats The statistics
 * \param[in] colourGains What brings the module's colours to the reference's
 * \param[in] windowPixels The number of red, or blue, pixels in a window
 * \param[in] lv The scene's brightness
 *
 * Every light has an area in the plane of colours in which it makes grey things
 * appear. Blocks outside all areas are coloured things and don't count. The
 * result is the mean of the lights' gains by their share of the picture and by
 * how likely they are at this brightness: no daylight lamp outshines the sun.
 *
 * \return The gains, or nothing if there is too little to go by
 */
std::optional<RGB<double>> Awb::calculateGains(const mt6833_raw_stats *stats,
					       const RGB<double> &colourGains,
					       unsigned int windowPixels, double lv) const
{
	std::vector<RGB<double>> sums(lights_.size(), RGB<double>{ 0.0 });
	std::vector<unsigned int> counts(lights_.size(), 0);

	for (unsigned int row = 0; row < kBlocksV; row++) {
		for (unsigned int col = 0; col < kBlocksH; col++) {
			const RGB<double> means =
				blockMeans(stats, row, col, windowPixels) * colourGains;
			if (means.r() <= 0.0 || means.g() <= 0.0 || means.b() <= 0.0)
				continue;

			const auto [x, y] = chromaticity(means);
			for (unsigned int i = 0; i < lights_.size(); i++) {
				const Light &light = lights_[i];

				if (x < light.left || x >= light.right ||
				    y < light.bottom || y >= light.top)
					continue;

				sums[i] += means;
				counts[i]++;
				break;
			}
		}
	}

	if (std::accumulate(counts.begin(), counts.end(), 0U) <
	    kMinLightShare * kBlocksH * kBlocksV)
		return std::nullopt;

	RGB<double> gains{ 0.0 };
	double total = 0.0;
	for (unsigned int i = 0; i < lights_.size(); i++) {
		if (!counts[i])
			continue;

		const std::vector<double> &weights = lights_[i].weights;
		double position = std::clamp(lv - kFirstWeightLv, 0.0, weights.size() - 1.0);
		size_t index = position;
		double next = weights[std::min(index + 1, weights.size() - 1)];
		double weight = counts[i] * std::lerp(weights[index], next, position - index);

		gains += RGB<double>{ { sums[i].g() / sums[i].r(), 1.0,
					sums[i].g() / sums[i].b() } } * weight;
		total += weight;
	}

	return gains / total;
}

/* Warm light needs less red gain, so this alone tells the colour temperature. */
unsigned int Awb::estimateColourTemperature(const RGB<double> &gains) const
{
	auto upper = std::find_if(temperatures_.begin(), temperatures_.end(),
				  [&](const auto &light) {
					  return light.first > gains.r();
				  });
	if (upper == temperatures_.begin())
		return upper->second;
	if (upper == temperatures_.end())
		return temperatures_.back().second;

	auto lower = std::prev(upper);
	double ratio = (gains.r() - lower->first) / (upper->first - lower->first);

	return lower->second + ratio * (upper->second - lower->second);
}

/**
 * \copydoc libcamera::ipa::Algorithm::configure
 */
int Awb::configure(IPAContext &context,
		   [[maybe_unused]] const IPACameraSensorInfo &configInfo)
{
	return awb_.configure(context.activeState.awb);
}

/**
 * \copydoc libcamera::ipa::Algorithm::queueRequest
 */
void Awb::queueRequest(IPAContext &context, const uint32_t frame,
		       IPAFrameContext &frameContext, const ControlList &controls)
{
	awb_.queueRequest(context.activeState.awb, frame, frameContext.awb, controls);
}

/**
 * \copydoc libcamera::ipa::Algorithm::prepare
 */
void Awb::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, Params *params)
{
	awb_.prepare(context.activeState.awb, frameContext.awb);

	/* All gains elsewhere are those for the module that the tuning was made with. */
	const RGB<double> gains = frameContext.awb.gains * context.module.colourGains;
	auto fill = [&](auto config) {
		config.setEnabled(true);

		config->r = UQ<4, 9>(static_cast<float>(gains.r())).quantized();
		config->gr = UQ<4, 9>(static_cast<float>(gains.g())).quantized();
		config->gb = config->gr;
		config->b = UQ<4, 9>(static_cast<float>(gains.b())).quantized();
	};

	fill(params->raw.block<RawBlock::Wb>());
	if (params->photo)
		fill(params->photo->block<DipBlock::Wb>());
}

/**
 * \copydoc libcamera::ipa::Algorithm::process
 */
void Awb::process(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, const mt6833_raw_stats *stats,
		  ControlList &metadata)
{
	auto &automatic = context.activeState.awb.automatic;

	/* The statistics are taken before the gains are applied. */
	const RGB<double> gains =
		calculateGains(stats, context.module.colourGains,
			       context.configuration.windowPixels, frameContext.lv)
			.value_or(automatic.gains);
	MT6833AwbStats awbStats(RGB<double>{ 1.0 } / gains);

	awb_.process(context.activeState.awb, frameContext.awb, awbStats, kDefaultLux,
		     metadata);

	if (!temperatures_.empty())
		automatic.colourTemperature = estimateColourTemperature(automatic.gains);
}

REGISTER_IPA_ALGORITHM(Awb, "Awb")

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
