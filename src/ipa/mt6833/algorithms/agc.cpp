/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2021, Ideas On Board
 *
 * MediaTek MT6833 exposure and gain control
 */

#include "agc.h"

#include <libcamera/base/utils.h>

#include <libcamera/control_ids.h>

namespace libcamera {

namespace ipa::mt6833::algorithms {

namespace {

/* The default of AgcMeanLuminance */
constexpr double kLuminanceTarget = 0.16;

/*
 * The metering tells how much the exposure has to change. Here that is the same as
 * a picture that measures the target when the gain is the wanted one.
 */
class AgcTraits final : public AgcMeanLuminance::Traits
{
public:
	AgcTraits(double wantedGain)
		: wantedGain_(wantedGain)
	{
	}

	double estimateLuminance(double gain) const override
	{
		return kLuminanceTarget * gain / wantedGain_;
	}

private:
	double wantedGain_;
};

} /* namespace */

/**
 * \copydoc libcamera::ipa::Algorithm::init
 */
int Agc::init(IPAContext &context, const ValueNode &tuningData)
{
	int ret = metering_.init(tuningData["metering"]);
	if (ret)
		return ret;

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
	const utils::Duration exposureTime = context.configuration.agc.lineDuration *
					     frameContext.sensor.exposure;
	const Metering::Result metering =
		metering_.measure(stats, context.configuration.windowPixels,
				  exposureTime.get<std::ratio<1>>() * frameContext.sensor.gain,
				  frameContext.awb.gains * context.module.colourGains);
	AgcTraits traits(metering.gain);

	frameContext.lv = metering.lv;

	agc_.process(context.configuration.agc, context.activeState.agc, frameContext.agc, { {
		.traits = traits,
		.yHist = metering.histogram,
		.exposure = frameContext.sensor.exposure,
		.gain = frameContext.sensor.gain,
	} }, metadata);

	/* What the sensor used, not what the request asked for */
	metadata.set(controls::ExposureTime, exposureTime.get<std::micro>());
	metadata.set(controls::AnalogueGain, frameContext.sensor.gain);
}

REGISTER_IPA_ALGORITHM(Agc, "Agc")

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
