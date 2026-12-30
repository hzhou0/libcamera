/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * MediaTek MT6833 tone curves
 */

#include "tone.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

namespace libcamera {

namespace ipa::mt6833::algorithms {

LOG_DEFINE_CATEGORY(MT6833ToneCurves)

namespace {

/* How far the curves move to the wanted ones with each frame */
constexpr double kSpeed = 0.1;

/* The share of the local curve that is left for the single pixels */
constexpr double kPixelShare = 0.5;

/* Pixels of the sensor for each value of the tone map */
constexpr unsigned int kToneMapScale = 10;
constexpr double kPositionOne = 32768.0;
constexpr double kMaxStep = 32767.0;

constexpr unsigned int kMinSlope = 64;

/* At least by one, or small differences would stay */
double approach(double value, double target)
{
	double step = (target - value) * kSpeed;

	if (std::abs(target - value) <= 1.0)
		return target;

	return value + std::copysign(std::max(std::abs(step), 1.0), step);
}

} /* namespace */

/**
 * \copydoc libcamera::ipa::Algorithm::init
 */
int ToneCurves::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	int ret = localCurve_.init(tuningData["local"]);
	if (ret)
		return ret;

	if (!tuningData.contains("global"))
		return 0;

	return globalCurve_.emplace().init(tuningData["global"]);
}

/**
 * \copydoc libcamera::ipa::Algorithm::configure
 */
int ToneCurves::configure([[maybe_unused]] IPAContext &context,
			  [[maybe_unused]] const IPACameraSensorInfo &configInfo)
{
	local_.reset();
	global_ = GlobalToneCurve::identity();

	return 0;
}

void ToneCurves::prepareLocal(DipParams &dip, const Size &sensor, const Rectangle &crop,
			      const Size &output) const
{
	const Size map = (sensor / kToneMapScale).alignedDownTo(2, 2);
	/* The first and the last value belong to the first and the last pixel. */
	const double scaleX = kPositionOne * (map.width - 1) / (sensor.width - 1);
	const double scaleY = kPositionOne * (map.height - 1) / (sensor.height - 1);

	double stepX = scaleX * (crop.width - 1) / (output.width - 1);
	double stepY = scaleY * (crop.height - 1) / (output.height - 1);
	double pixelShare = kPixelShare;

	/* The tone map can't be shrunk. Small pictures do without the local contrast. */
	if (std::max(stepX, stepY) > kMaxStep) {
		stepX = std::min(stepX, kMaxStep);
		stepY = std::min(stepY, kMaxStep);
		pixelShare = 1.0;
	}

	auto config = dip.block<DipBlock::Lce>();
	config.setEnabled(true);

	for (unsigned int i = 0; i < MT6833_DIP_LCE_POINTS; i++) {
		double in = local_->in[i], out = local_->out[i];

		config->in[i] = std::lround(in);
		config->mid[i] = std::lround(out + (in - out) * pixelShare);
		config->out[i] = std::lround(out);
	}
	config->max_slope = std::lround(local_->maxSlope);
	config->min_slope = kMinSlope;
	config->width = map.width;
	config->height = map.height;
	config->x = crop.x * scaleX;
	config->y = crop.y * scaleY;
	config->step_x = stepX;
	config->step_y = stepY;
}

/**
 * \copydoc libcamera::ipa::Algorithm::prepare
 */
void ToneCurves::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
			 IPAFrameContext &frameContext, Params *params)
{
	const Matrix<float, 3, 3> &ccm = frameContext.ccm.ccm;
	auto toneMap = params->raw.block<RawBlock::ToneMap>();
	toneMap.setEnabled(true);
	for (unsigned int i = 0; i < 3; i++)
		for (unsigned int j = 0; j < 3; j++)
			toneMap->coef[i][j] = std::clamp<long>(std::lround(ccm[i][j] * 512),
							       -4096, 4095);

	if (globalCurve_) {
		params->forEachDip([&](DipParams &dip) {
			auto config = dip.block<DipBlock::Dce>();
			config.setEnabled(true);
			std::copy(global_.begin(), global_.end(), config->curve);
		});
	}

	if (!local_)
		return;

	const Size &sensor = context.sensorInfo.outputSize;
	const IPASessionConfiguration &session = context.configuration;

	if (!session.outputSize.isNull())
		prepareLocal(params->dip, sensor, session.crop, session.outputSize);
	if (params->photo)
		prepareLocal(*params->photo, sensor, Rectangle(sensor), sensor);
	frameContext.dip.usesToneMap = true;
}

/**
 * \copydoc libcamera::ipa::Algorithm::process
 */
void ToneCurves::process(IPAContext &context, [[maybe_unused]] const uint32_t frame,
			 IPAFrameContext &frameContext,
			 [[maybe_unused]] const mt6833_raw_stats *stats,
			 [[maybe_unused]] ControlList &metadata)
{
	if (!frameContext.toneMap)
		return;

	const LocalToneCurve::Result wanted =
		localCurve_.compute(*frameContext.toneMap, frameContext.lv);
	if (!local_) {
		local_ = wanted;
	} else {
		for (unsigned int i = 0; i < wanted.in.size(); i++) {
			local_->in[i] = approach(local_->in[i], wanted.in[i]);
			local_->out[i] = approach(local_->out[i], wanted.out[i]);
		}
		local_->maxSlope = wanted.maxSlope;
		local_->range = wanted.range;
	}

	for (unsigned int i = 0; i < wanted.in.size(); i++)
		LOG(MT6833ToneCurves, Debug)
			<< "Local point " << i << ": " << local_->in[i] << " to "
			<< local_->out[i] << ", slope " << local_->maxSlope;

	const std::vector<mt6833_dip_stats> &strips = context.activeState.dipStats;
	if (!globalCurve_ || strips.empty())
		return;

	const GlobalToneCurve::Result curve =
		globalCurve_->compute(strips, frameContext.lv, local_->range);
	for (unsigned int i = 0; i < curve.size(); i++)
		global_[i] = std::lround(approach(global_[i], curve[i]));

	for (unsigned int i = 0; i < curve.size(); i++)
		LOG(MT6833ToneCurves, Debug)
			<< "Global point " << (i + 1) * 16 << ": " << global_[i];
}

REGISTER_IPA_ALGORITHM(ToneCurves, "ToneCurves")

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
