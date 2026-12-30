/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2022-2023, Raspberry Pi Ltd
 *
 * MediaTek MT6833 focus
 */

#pragma once

#include <array>
#include <vector>

#include <libcamera/control_ids.h>

#include "libipa/pwl.h"

#include "algorithm.h"

namespace libcamera {

namespace ipa::mt6833::algorithms {

class Af : public Algorithm
{
public:
	Af() = default;
	~Af() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPACameraSensorInfo &configInfo) override;
	void queueRequest(IPAContext &context, const uint32_t frame,
			  IPAFrameContext &frameContext,
			  const ControlList &controls) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext, const mt6833_raw_stats *stats,
		     ControlList &metadata) override;

private:
	enum class ScanState {
		Idle = 0,
		Trigger,
		Pdaf,
		Coarse1,
		Coarse2,
		Fine,
		Settle
	};

	/* From the tuning file, focus values are in dioptres */
	struct Config {
		double focusMin;	/* lower (far) limit */
		double focusMax;	/* upper (near) limit */
		double focusDefault;	/* used if there is nothing to focus on */
		double stepCoarse;
		double stepFine;
		double contrastRatio;	/* used for scan termination and reporting */
		double minContrast;	/* less is noise */
		double retriggerRatio;	/* contrast and RGB ratio for re-triggering */
		uint32_t retriggerDelay; /* frames of stability before re-triggering */
		double pdafGain;	/* coefficient for PDAF feedback loop */
		double pdafSquelch;	/* PDAF stability parameter (device-specific) */
		uint32_t pdafFrames;	/* number of iterations when triggered */
		uint32_t dropoutFrames;	/* number of non-PDAF frames to switch to CDAF */
		double confEpsilon;	/* PDAF hysteresis threshold (sensor-specific) */
		double confThresh;	/* PDAF confidence cell min (sensor-specific) */
		double confClip;	/* PDAF confidence cell max (sensor-specific) */
		double maxSlew;		/* limit for lens movement per frame */
		uint32_t stepFrames;	/* frames to skip in between steps of a scan */
		uint32_t skipFrames;	/* frames to skip at start */
		Pwl map;		/* converts dioptres -> lens driver position */
		double phaseSlope;	/* lens driver positions per pixel of phase shift */
	};

	struct ScanRecord {
		double focus;
		double contrast;
		double phase;
		double conf;
	};

	void setMode(controls::AfModeEnum mode);
	void getAverage(const mt6833_raw_stats *stats);
	bool getPhase(const IPAContext &context, double &phase, double &conf) const;
	void doPDAF(double phase, double conf);
	bool earlyTerminationByPhase(double phase);
	double findPeak(unsigned int index) const;
	void doScan(double contrast, double phase, double conf);
	void doAF(double contrast, double phase, double conf);
	void updateLensPosition();
	void startAF();
	void startProgrammedScan();
	void goIdle();
	bool sceneChanged(double contrast) const;

	Config cfg_ = {};
	controls::AfModeEnum mode_ = controls::AfModeManual;

	ScanState scanState_ = ScanState::Idle;
	bool initted_ = false;
	double ftarget_ = 0.0, fsmooth_ = 0.0;
	/* Where the lens was in the last frames, the oldest first */
	std::array<double, 2> lensHistory_ = {};
	double prevContrast_ = 0.0, oldSceneContrast_ = 0.0, prevPhase_ = 0.0;
	double prevAverage_[3] = {}, oldSceneAverage_[3] = {};
	unsigned int skipCount_ = 0, stepCount_ = 0;
	unsigned int dropCount_ = 0, sameSignCount_ = 0, confidentCount_ = 0;
	unsigned int sceneChangeCount_ = 0;
	unsigned int scanMaxIndex_ = 0;
	double scanMaxContrast_ = 0.0, scanMinContrast_ = 0.0, scanStep_ = 0.0;
	std::vector<ScanRecord> scanData_;
	controls::AfStateEnum reportState_ = controls::AfStateIdle;
};

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
