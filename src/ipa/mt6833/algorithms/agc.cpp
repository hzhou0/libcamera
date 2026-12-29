/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2021, Ideas On Board
 *
 * MediaTek MT6833 exposure and gain control
 */

#include "agc.h"

#include <algorithm>
#include <array>
#include <vector>

#include <libcamera/base/utils.h>

#include <libcamera/control_ids.h>

#include <libipa/colours.h>
#include <libipa/histogram.h>

namespace libcamera {

namespace ipa::mt6833::algorithms {

namespace {

/* The statistics' histograms, and the one of the brightness */
constexpr unsigned int kHistogramBins = 1024;
constexpr unsigned int kHistogramLuma = 4;
constexpr unsigned int kBytesPerBin = 3;

/* Means of a window are on a 12-bit scale */
constexpr double kMaxValue = 4095.0;

class AgcTraits final : public AgcMeanLuminance::Traits
{
public:
	AgcTraits(const mt6833_raw_stats *stats, unsigned int windowPixels)
	{
		const double scale = 1.0 / (kMaxValue * windowPixels);

		windows_.reserve(MT6833_RAW_WINDOWS_V * MT6833_RAW_WINDOWS_H);
		for (const auto &row : stats->windows) {
			for (const mt6833_raw_window &window : row)
				windows_.push_back({ { (window.sum[0] & 0xffffff) * scale,
						       (window.sum[1] & 0xffffff) * scale,
						       (window.sum[2] & 0xffffff) * scale } });
		}
	}

	double estimateLuminance(double gain) const override
	{
		RGB<double> sum{ 0.0 };

		for (const RGB<double> &window : windows_)
			sum += (window * gain).min(1.0);

		return rec601LuminanceFromRGB(sum) / windows_.size();
	}

private:
	std::vector<RGB<double>> windows_;
};

Histogram lumaHistogram(const mt6833_raw_stats *stats)
{
	const uint8_t *data = stats->histograms +
			      kHistogramLuma * kHistogramBins * kBytesPerBin;
	std::array<uint32_t, kHistogramBins> bins;

	for (uint32_t &bin : bins) {
		bin = data[0] | data[1] << 8 | data[2] << 16;
		data += kBytesPerBin;
	}

	return Histogram(bins);
}

} /* namespace */

/**
 * \copydoc libcamera::ipa::Algorithm::init
 */
int Agc::init(IPAContext &context, const ValueNode &tuningData)
{
	return agc_.init(tuningData, context.camHelper.get(), {
		.sensorInfo = context.sensorInfo,
		.sensorControls = context.sensorControls,
		.ctrlMap = context.ctrlMap,
	});
}

/**
 * \copydoc libcamera::ipa::Algorithm::configure
 */
int Agc::configure(IPAContext &context,
		   [[maybe_unused]] const IPACameraSensorInfo &configInfo)
{
	return agc_.configure(context.configuration.agc, context.activeState.agc, {
		.sensorInfo = context.sensorInfo,
		.sensorControls = context.sensorControls,
		.ctrlMap = context.ctrlMap,
	});
}

/**
 * \copydoc libcamera::ipa::Algorithm::queueRequest
 */
void Agc::queueRequest(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		       IPAFrameContext &frameContext, const ControlList &controls)
{
	agc_.queueRequest(context.configuration.agc, context.activeState.agc,
			  frameContext.agc, controls);
}

/**
 * \copydoc libcamera::ipa::Algorithm::prepare
 */
void Agc::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, [[maybe_unused]] Params *params)
{
	agc_.prepare(context.activeState.agc, frameContext.agc);
}

/**
 * \copydoc libcamera::ipa::Algorithm::process
 */
void Agc::process(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, const mt6833_raw_stats *stats,
		  ControlList &metadata)
{
	AgcTraits traits(stats, context.configuration.windowPixels);
	Histogram yHist = lumaHistogram(stats);

	agc_.process(context.configuration.agc, context.activeState.agc, frameContext.agc, { {
		.traits = traits,
		.yHist = yHist,
		.exposure = frameContext.sensor.exposure,
		.gain = frameContext.sensor.gain,
	} }, metadata);

	/* What the sensor used, not what the request asked for */
	utils::Duration exposureTime = context.configuration.agc.lineDuration *
				       frameContext.sensor.exposure;
	metadata.set(controls::ExposureTime, exposureTime.get<std::micro>());
	metadata.set(controls::AnalogueGain, frameContext.sensor.gain);
}

REGISTER_IPA_ALGORITHM(Agc, "Agc")

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
