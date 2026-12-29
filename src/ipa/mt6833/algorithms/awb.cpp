/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2021-2022, Ideas On Board
 *
 * MediaTek MT6833 white balance
 */

#include "awb.h"

#include <algorithm>

#include <libipa/colours.h>

namespace libcamera {

namespace ipa::mt6833::algorithms {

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

/* The average of all windows that are neither dark nor have clipped pixels */
RGB<double> calculateRgbMeans(const mt6833_raw_stats *stats, unsigned int windowPixels)
{
	const unsigned int unclipped = windowPixels / 4;
	RGB<double> sum{ 0.0 };
	unsigned int count = 0;

	for (const auto &row : stats->windows) {
		for (const mt6833_raw_window &window : row) {
			const uint32_t *mean = window.mean;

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

} /* namespace */

/**
 * \copydoc libcamera::ipa::Algorithm::init
 */
int Awb::init(IPAContext &context, const ValueNode &tuningData)
{
	return awb_.init(tuningData, context.ctrlMap);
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

	const RGB<double> &gains = frameContext.awb.gains;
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
	/* The statistics are taken before the gains are applied. */
	MT6833AwbStats awbStats(calculateRgbMeans(stats, context.configuration.windowPixels));

	awb_.process(context.activeState.awb, frameContext.awb, awbStats, kDefaultLux,
		     metadata);
}

REGISTER_IPA_ALGORITHM(Awb, "Awb")

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
