/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2022-2023, Raspberry Pi Ltd
 *
 * MediaTek MT6833 focus
 */

#include "af.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>

/**
 * \file af.h
 */

namespace libcamera {

namespace ipa::mt6833::algorithms {

/**
 * \class Af
 * \brief Autofocus with phase detection and contrast detection
 *
 * This is the Raspberry Pi's algorithm, see src/ipa/rpi/controller/rpi/af.cpp,
 * without its windows and infrared check. A closed loop follows the phase as long
 * as it is reliable. Otherwise a coarse and a fine scan estimate the lens position
 * with the most contrast. In continuous mode, a scan starts when the picture has
 * changed and then stayed the same for a number of frames.
 *
 * What differs is how contrast and phase are measured, that the phase is in
 * dioptres and allows for the time until it arrives, and that the lens goes to a
 * default position if there is nothing to focus on.
 */

LOG_DEFINE_CATEGORY(MT6833Af)

namespace {

/* Noise can look like a phase for a frame, but not for so many in a row */
constexpr unsigned int kMinConfidentFrames = 3;

/*
 * The edges in relation to the brightness, so that the exposure doesn't matter.
 * The square root keeps single windows from deciding: a light that is out of
 * focus becomes a disc, whose border has more edges than all the rest.
 */
double getContrast(const mt6833_raw_stats *stats)
{
	double sum = 0.0;

	for (const auto &row : stats->focus) {
		for (const mt6833_raw_focus_window &window : row)
			sum += std::sqrt(static_cast<double>(window.narrow) /
					 std::max(window.g, 1U));
	}

	return 1000.0 * sum / (MT6833_RAW_FOCUS_WINDOWS_H * MT6833_RAW_FOCUS_WINDOWS_V);
}

template<typename T>
bool readNumber(T &dest, const ValueNode &params, const char *name)
{
	auto value = params[name].get<T>();
	if (!value) {
		LOG(MT6833Af, Error) << "Missing parameter \"" << name << "\"";
		return false;
	}

	dest = *value;
	return true;
}

} /* namespace */

/**
 * \copydoc libcamera::ipa::Algorithm::init
 */
int Af::init(IPAContext &context, const ValueNode &tuningData)
{
	if (!readNumber(cfg_.focusMin, tuningData, "min") ||
	    !readNumber(cfg_.focusMax, tuningData, "max") ||
	    !readNumber(cfg_.focusDefault, tuningData, "default") ||
	    !readNumber(cfg_.stepCoarse, tuningData, "stepCoarse") ||
	    !readNumber(cfg_.stepFine, tuningData, "stepFine") ||
	    !readNumber(cfg_.contrastRatio, tuningData, "contrastRatio") ||
	    !readNumber(cfg_.minContrast, tuningData, "minContrast") ||
	    !readNumber(cfg_.retriggerRatio, tuningData, "retriggerRatio") ||
	    !readNumber(cfg_.retriggerDelay, tuningData, "retriggerDelay") ||
	    !readNumber(cfg_.pdafGain, tuningData, "pdafGain") ||
	    !readNumber(cfg_.pdafSquelch, tuningData, "pdafSquelch") ||
	    !readNumber(cfg_.pdafFrames, tuningData, "pdafFrames") ||
	    !readNumber(cfg_.dropoutFrames, tuningData, "dropoutFrames") ||
	    !readNumber(cfg_.confEpsilon, tuningData, "confEpsilon") ||
	    !readNumber(cfg_.confThresh, tuningData, "confThresh") ||
	    !readNumber(cfg_.confClip, tuningData, "confClip") ||
	    !readNumber(cfg_.phaseSlope, tuningData, "phaseSlope") ||
	    !readNumber(cfg_.maxSlew, tuningData, "maxSlew") ||
	    !readNumber(cfg_.stepFrames, tuningData, "stepFrames") ||
	    !readNumber(cfg_.skipFrames, tuningData, "skipFrames"))
		return -EINVAL;

	cfg_.map = tuningData["map"].get<Pwl>(Pwl{});
	if (cfg_.map.size() < 2) {
		LOG(MT6833Af, Error) << "Missing parameter \"map\"";
		return -EINVAL;
	}

	if (context.module.lens) {
		const auto &[distant, close] = *context.module.lens;
		const double slope = (close.second - distant.second) /
				     (close.first - distant.first);
		const Pwl::Interval domain = cfg_.map.domain();

		cfg_.map = Pwl{};
		for (double focus : { domain.start, domain.end })
			cfg_.map.append(focus, distant.second +
						       slope * (focus - distant.first));
	}

	context.ctrlMap[&controls::AfMode] =
		ControlInfo(controls::AfModeValues, controls::AfModeContinuous);
	context.ctrlMap[&controls::AfTrigger] = ControlInfo(controls::AfTriggerValues);
	context.ctrlMap[&controls::LensPosition] =
		ControlInfo(static_cast<float>(std::max(cfg_.map.domain().start, 0.0)),
			    static_cast<float>(cfg_.map.domain().end),
			    static_cast<float>(cfg_.focusDefault));

	return 0;
}

/**
 * \copydoc libcamera::ipa::Algorithm::configure
 */
int Af::configure(IPAContext &context,
		  [[maybe_unused]] const IPACameraSensorInfo &configInfo)
{
	initted_ = false;
	mode_ = controls::AfModeManual;
	setMode(controls::AfModeContinuous);

	ftarget_ = cfg_.focusDefault;
	updateLensPosition();
	context.activeState.af.position = std::lround(cfg_.map.eval(fsmooth_));

	return 0;
}

/**
 * \copydoc libcamera::ipa::Algorithm::queueRequest
 */
void Af::queueRequest([[maybe_unused]] IPAContext &context,
		      [[maybe_unused]] const uint32_t frame,
		      [[maybe_unused]] IPAFrameContext &frameContext,
		      const ControlList &controls)
{
	const auto &mode = controls.get(controls::AfMode);
	if (mode)
		setMode(static_cast<controls::AfModeEnum>(*mode));

	const auto &trigger = controls.get(controls::AfTrigger);
	if (trigger && mode_ == controls::AfModeAuto) {
		if (*trigger == controls::AfTriggerCancel)
			goIdle();
		else if (scanState_ == ScanState::Idle)
			scanState_ = ScanState::Trigger;
	}

	const auto &position = controls.get(controls::LensPosition);
	if (position && mode_ == controls::AfModeManual)
		ftarget_ = cfg_.map.domain().clamp(*position);
}

/**
 * \copydoc libcamera::ipa::Algorithm::process
 */
void Af::process(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		 [[maybe_unused]] IPAFrameContext &frameContext,
		 const mt6833_raw_stats *stats, ControlList &metadata)
{
	const ScanState oldState = scanState_;

	double phase = 0.0, conf = 0.0;

	prevContrast_ = getContrast(stats);
	getAverage(stats);
	/*
	 * The phase belongs to where the lens was when the picture was taken.
	 * What it has moved since then is no longer to go.
	 */
	if (getPhase(context, phase, conf))
		phase -= fsmooth_ - lensHistory_.front();
	context.activeState.af.phase.reset();

	metadata.set(controls::AfMode, mode_);
	metadata.set(controls::LensPosition, static_cast<float>(std::max(fsmooth_, 0.0)));
	metadata.set(controls::FocusFoM, static_cast<int32_t>(std::lround(prevContrast_)));

	/* Initialize for triggered scan or start of CAF mode */
	if (scanState_ == ScanState::Trigger)
		startAF();

	doAF(prevContrast_, phase, conf);
	updateLensPosition();
	context.activeState.af.position = std::lround(cfg_.map.eval(fsmooth_));

	LOG(MT6833Af, Debug) << "report " << reportState_
			     << " state " << static_cast<int>(oldState)
			     << "->" << static_cast<int>(scanState_)
			     << " step " << stepCount_
			     << " change " << sceneChangeCount_
			     << " target " << ftarget_
			     << " lens " << fsmooth_
			     << " contrast " << prevContrast_
			     << " phase " << phase
			     << " conf " << conf;

	if (mode_ == controls::AfModeManual)
		metadata.set(controls::AfState, controls::AfStateIdle);
	else if (mode_ == controls::AfModeAuto && scanState_ != ScanState::Idle)
		metadata.set(controls::AfState, controls::AfStateScanning);
	else
		metadata.set(controls::AfState, reportState_);
}

/* Get the average R, G, B values of the picture's center */
void Af::getAverage(const mt6833_raw_stats *stats)
{
	uint64_t sums[3] = {};

	for (unsigned int row = MT6833_RAW_WINDOWS_V / 3; row < 2 * MT6833_RAW_WINDOWS_V / 3; row++) {
		for (unsigned int col = MT6833_RAW_WINDOWS_H / 4;
		     col < 3 * MT6833_RAW_WINDOWS_H / 4; col++) {
			for (unsigned int i = 0; i < 3; i++)
				sums[i] += stats->windows[row][col].mean[i];
		}
	}

	for (unsigned int i = 0; i < 3; i++)
		prevAverage_[i] = sums[i];
}

/* Get the way to go, in dioptres, and the confidence from the phase detection */
bool Af::getPhase(const IPAContext &context, double &phase, double &conf) const
{
	const auto &regions = context.activeState.af.phase;
	const auto &slopes = context.module.phaseSlopes;
	const Pwl::Interval domain = cfg_.map.domain();
	const double positions = (cfg_.map.eval(domain.end) - cfg_.map.eval(domain.start)) /
				 (domain.end - domain.start);
	double sumWc = 0.0, sumWcp = 0.0;

	if (!regions)
		return false;

	for (const PhaseRegion &region : *regions) {
		if (region.confidence < cfg_.confThresh)
			continue;

		double slope = cfg_.phaseSlope;
		if (slopes) {
			unsigned int row = region.y * ModuleData::kSlopeCells;
			unsigned int col = region.x * ModuleData::kSlopeCells;
			slope = (*slopes)[row * ModuleData::kSlopeCells + col];
		}

		double c = std::min(region.confidence, cfg_.confClip) - cfg_.confThresh / 2;
		sumWc += c;
		sumWcp += c * region.shift * slope / positions;
	}

	if (sumWc <= 0.0)
		return false;

	phase = sumWcp / sumWc;
	conf = sumWc / regions->size();
	return true;
}

void Af::doPDAF(double phase, double conf)
{
	/* Apply loop gain */
	phase *= cfg_.pdafGain;

	if (mode_ == controls::AfModeContinuous) {
		/*
		 * PDAF in Continuous mode. Scale down lens movement when
		 * delta is small or confidence is low, to suppress wobble.
		 */
		phase *= conf / (conf + cfg_.confEpsilon);
		if (std::abs(phase) < cfg_.pdafSquelch) {
			double a = phase / cfg_.pdafSquelch;
			phase *= a * a;
		}
	} else {
		/*
		 * PDAF in triggered-auto mode. Allow early termination when
		 * phase delta is small; scale down lens movements towards
		 * the end of the sequence, to ensure a stable image.
		 */
		if (stepCount_ >= cfg_.stepFrames) {
			if (std::abs(phase) < cfg_.pdafSquelch)
				stepCount_ = cfg_.stepFrames;
		} else {
			phase *= stepCount_ / cfg_.stepFrames;
		}
	}

	/* Apply slew rate limit. Report failure if out of bounds. */
	if (phase < -cfg_.maxSlew) {
		phase = -cfg_.maxSlew;
		reportState_ = (ftarget_ <= cfg_.focusMin) ? controls::AfStateFailed
							   : controls::AfStateScanning;
	} else if (phase > cfg_.maxSlew) {
		phase = cfg_.maxSlew;
		reportState_ = (ftarget_ >= cfg_.focusMax) ? controls::AfStateFailed
							   : controls::AfStateScanning;
	} else {
		reportState_ = controls::AfStateFocused;
	}

	ftarget_ = fsmooth_ + phase;
}

bool Af::earlyTerminationByPhase(double phase)
{
	if (!scanData_.empty() && scanData_.back().conf >= cfg_.confThresh) {
		double oldFocus = scanData_.back().focus;
		double oldPhase = scanData_.back().phase;

		/*
		 * Check that the gradient is finite and has the expected sign;
		 * Interpolate/extrapolate the lens position for zero phase.
		 * Check that the extrapolation is well-conditioned.
		 */
		if ((ftarget_ - oldFocus) * (phase - oldPhase) * cfg_.pdafGain < 0.0) {
			double param = phase / (phase - oldPhase);
			if ((-2.5 <= param || mode_ == controls::AfModeContinuous) &&
			    param <= 3.0) {
				param = std::max(param, -2.5);
				ftarget_ += param * (oldFocus - ftarget_);
				return true;
			}
		}
	}

	return false;
}

double Af::findPeak(unsigned int i) const
{
	double f = scanData_[i].focus;

	if (scanData_.size() >= 3) {
		/*
		 * Given the sample with the highest contrast score and its two
		 * neighbours either side (or same side if at the end of a scan),
		 * solve for the best lens position by fitting a parabola.
		 */
		if (i == 0)
			i++;
		else if (i + 1 >= scanData_.size())
			i--;

		double abx = scanData_[i - 1].focus - scanData_[i].focus;
		double aby = scanData_[i - 1].contrast - scanData_[i].contrast;
		double cbx = scanData_[i + 1].focus - scanData_[i].focus;
		double cby = scanData_[i + 1].contrast - scanData_[i].contrast;
		double denom = 2.0 * (aby * cbx - cby * abx);
		if (std::abs(denom) >= (1.0 / 64.0) && denom * abx > 0.0) {
			f = (aby * cbx * cbx - cby * abx * abx) / denom;
			f = std::clamp(f, std::min(abx, cbx), std::max(abx, cbx));
			f += scanData_[i].focus;
		}
	}

	LOG(MT6833Af, Debug) << "FindPeak: " << f;
	return f;
}

void Af::doScan(double contrast, double phase, double conf)
{
	/* Record lens position and contrast for the current scan */
	if (scanData_.empty() || contrast > scanMaxContrast_) {
		scanMaxContrast_ = contrast;
		scanMaxIndex_ = scanData_.size();
		if (scanState_ != ScanState::Fine)
			std::copy(prevAverage_, prevAverage_ + 3, oldSceneAverage_);
	}
	scanMinContrast_ = std::min(scanMinContrast_, contrast);
	scanData_.push_back({ ftarget_, contrast, phase, conf });

	if ((scanStep_ >= 0.0 && ftarget_ >= cfg_.focusMax) ||
	    (scanStep_ <= 0.0 && ftarget_ <= cfg_.focusMin) ||
	    (scanState_ == ScanState::Fine && scanData_.size() >= 3) ||
	    contrast < cfg_.contrastRatio * scanMaxContrast_) {
		double pk = findPeak(scanMaxIndex_);
		/*
		 * Finished a scan, by hitting a limit or due to contrast dropping off.
		 * If this is a first coarse scan and we didn't bracket the peak, reverse!
		 * If this is a fine scan, or no fine step was defined, we've finished.
		 * Otherwise, start fine scan in opposite direction.
		 */
		if (scanState_ == ScanState::Coarse1 &&
		    scanData_[0].contrast >= cfg_.contrastRatio * scanMaxContrast_) {
			scanStep_ = -scanStep_;
			scanState_ = ScanState::Coarse2;
		} else if (scanState_ == ScanState::Fine || cfg_.stepFine <= 0.0) {
			ftarget_ = scanMaxContrast_ >= cfg_.minContrast ? pk : cfg_.focusDefault;
			scanState_ = ScanState::Settle;
		} else if (scanStep_ >= 0.0) {
			ftarget_ = std::min(pk + cfg_.stepFine, cfg_.focusMax);
			scanStep_ = -cfg_.stepFine;
			scanState_ = ScanState::Fine;
		} else {
			ftarget_ = std::max(pk - cfg_.stepFine, cfg_.focusMin);
			scanStep_ = cfg_.stepFine;
			scanState_ = ScanState::Fine;
		}
		scanData_.clear();
	} else {
		ftarget_ += scanStep_;
	}

	stepCount_ = (ftarget_ == fsmooth_) ? 0 : cfg_.stepFrames;
}

bool Af::sceneChanged(double contrast) const
{
	auto differs = [&](double a, double b) {
		return a + 1.0 < cfg_.retriggerRatio * b ||
		       b + 1.0 < cfg_.retriggerRatio * a;
	};

	return differs(contrast, oldSceneContrast_) ||
	       differs(prevAverage_[0], oldSceneAverage_[0]) ||
	       differs(prevAverage_[1], oldSceneAverage_[1]) ||
	       differs(prevAverage_[2], oldSceneAverage_[2]);
}

void Af::doAF(double contrast, double phase, double conf)
{
	/* Skip frames at startup */
	if (skipCount_ > 0) {
		skipCount_--;
		return;
	}

	/* Count frames for which PDAF phase has had same sign */
	if (phase * prevPhase_ <= 0.0)
		sameSignCount_ = 0;
	else
		sameSignCount_++;
	prevPhase_ = phase;

	confidentCount_ = conf >= cfg_.confEpsilon ? confidentCount_ + 1 : 0;

	if (mode_ == controls::AfModeManual)
		return; /* nothing to do */

	if (scanState_ == ScanState::Pdaf) {
		/*
		 * Use PDAF closed-loop control whenever available, in both CAF
		 * mode and (for a limited number of iterations) when triggered.
		 * If PDAF fails (due to poor contrast, noise or large defocus)
		 * for at least dropoutFrames, fall back to a CDAF-based scan
		 * immediately (in triggered-auto) or on scene change (in CAF).
		 */
		if (conf >= cfg_.confEpsilon) {
			if (mode_ == controls::AfModeAuto || sameSignCount_ >= 3)
				doPDAF(phase, conf);
			if (stepCount_ > 0)
				stepCount_--;
			else if (mode_ != controls::AfModeContinuous)
				scanState_ = ScanState::Idle;
			if (confidentCount_ >= kMinConfidentFrames) {
				oldSceneContrast_ = contrast;
				std::copy(prevAverage_, prevAverage_ + 3, oldSceneAverage_);
				sceneChangeCount_ = 0;
				dropCount_ = 0;
			}
			return;
		} else {
			dropCount_++;
			if (dropCount_ < cfg_.dropoutFrames)
				return;
			if (mode_ != controls::AfModeContinuous) {
				startProgrammedScan();
				return;
			}
			/* else fall through to waiting for a scene change */
		}
	}

	if (scanState_ < ScanState::Coarse1 && mode_ == controls::AfModeContinuous) {
		/*
		 * In CAF mode, not in a scan, and PDAF is unavailable.
		 * Wait for a scene change, followed by stability.
		 */
		if (sceneChanged(contrast)) {
			oldSceneContrast_ = contrast;
			std::copy(prevAverage_, prevAverage_ + 3, oldSceneAverage_);
			sceneChangeCount_ = 1;
		} else if (sceneChangeCount_) {
			sceneChangeCount_++;
		}
		if (sceneChangeCount_ >= cfg_.retriggerDelay)
			startProgrammedScan();
	} else if (scanState_ >= ScanState::Coarse1 && fsmooth_ == ftarget_) {
		/*
		 * CDAF-based scanning sequence.
		 * Allow a delay between steps for CDAF FoM statistics to be
		 * updated, and a "settling time" at the end of the sequence.
		 * [A coarse or fine scan can be abandoned if two PDAF samples
		 * allow direct interpolation of the zero-phase lens position.]
		 */
		if (stepCount_ > 0) {
			stepCount_--;
		} else if (scanState_ == ScanState::Settle) {
			if (scanMaxContrast_ >= cfg_.minContrast &&
			    prevContrast_ >= cfg_.contrastRatio * scanMaxContrast_ &&
			    scanMinContrast_ <= cfg_.contrastRatio * scanMaxContrast_)
				reportState_ = controls::AfStateFocused;
			else
				reportState_ = controls::AfStateFailed;
			if (mode_ == controls::AfModeContinuous && cfg_.dropoutFrames > 0)
				scanState_ = ScanState::Pdaf;
			else
				scanState_ = ScanState::Idle;
			dropCount_ = 0;
			sceneChangeCount_ = 0;
			oldSceneContrast_ = std::max(scanMaxContrast_, prevContrast_);
			scanData_.clear();
		} else if (conf >= cfg_.confThresh && earlyTerminationByPhase(phase)) {
			std::copy(prevAverage_, prevAverage_ + 3, oldSceneAverage_);
			scanState_ = ScanState::Settle;
			stepCount_ = (mode_ == controls::AfModeContinuous) ? 0 : cfg_.stepFrames;
		} else {
			doScan(contrast, phase, conf);
		}
	}
}

void Af::updateLensPosition()
{
	if (scanState_ >= ScanState::Pdaf)
		ftarget_ = std::clamp(ftarget_, cfg_.focusMin, cfg_.focusMax);

	std::rotate(lensHistory_.begin(), lensHistory_.begin() + 1, lensHistory_.end());
	lensHistory_.back() = fsmooth_;

	if (initted_) {
		/* from a known lens position: apply slew rate limit */
		fsmooth_ = std::clamp(ftarget_, fsmooth_ - cfg_.maxSlew,
				      fsmooth_ + cfg_.maxSlew);
	} else {
		/* from an unknown position: go straight to target, but add delay */
		fsmooth_ = ftarget_;
		lensHistory_.fill(fsmooth_);
		initted_ = true;
		skipCount_ = cfg_.skipFrames;
	}
}

void Af::startAF()
{
	/* Use PDAF if the tuning file allows it; else CDAF. */
	if (cfg_.pdafGain != 0.0 && cfg_.dropoutFrames > 0 &&
	    (mode_ == controls::AfModeContinuous || cfg_.pdafFrames > 0)) {
		stepCount_ = (mode_ == controls::AfModeContinuous) ? 0 : cfg_.pdafFrames;
		scanState_ = ScanState::Pdaf;
		scanData_.clear();
		dropCount_ = 0;
		oldSceneContrast_ = 0.0;
		sceneChangeCount_ = 0;
		reportState_ = controls::AfStateScanning;
	} else {
		startProgrammedScan();
	}
}

void Af::startProgrammedScan()
{
	if (mode_ != controls::AfModeContinuous ||
	    fsmooth_ <= cfg_.focusMin + 2.0 * cfg_.stepCoarse) {
		ftarget_ = cfg_.focusMin;
		scanStep_ = cfg_.stepCoarse;
		scanState_ = ScanState::Coarse2;
	} else if (fsmooth_ >= cfg_.focusMax - 2.0 * cfg_.stepCoarse) {
		ftarget_ = cfg_.focusMax;
		scanStep_ = -cfg_.stepCoarse;
		scanState_ = ScanState::Coarse2;
	} else {
		scanStep_ = -cfg_.stepCoarse;
		scanState_ = ScanState::Coarse1;
	}
	scanMaxContrast_ = 0.0;
	scanMinContrast_ = 1.0e9;
	scanMaxIndex_ = 0;
	scanData_.clear();
	stepCount_ = cfg_.stepFrames;
	reportState_ = controls::AfStateScanning;
}

void Af::goIdle()
{
	scanState_ = ScanState::Idle;
	reportState_ = controls::AfStateIdle;
	scanData_.clear();
}

void Af::setMode(controls::AfModeEnum mode)
{
	if (mode_ == mode)
		return;

	mode_ = mode;
	if (mode == controls::AfModeContinuous)
		scanState_ = ScanState::Trigger;
	else if (mode != controls::AfModeAuto || scanState_ < ScanState::Coarse1)
		goIdle();
}

REGISTER_IPA_ALGORITHM(Af, "Af")

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
