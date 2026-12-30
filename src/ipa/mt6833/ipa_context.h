/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2021, Google Inc.
 * Copyright (C) 2024, Ideas On Board
 *
 * MediaTek MT6833 IPA context
 */

#pragma once

#include <memory>
#include <optional>
#include <vector>

#include <linux/media/mediatek/mt6833-isp.h>

#include <libcamera/controls.h>
#include <libcamera/geometry.h>

#include <libcamera/ipa/core_ipa_interface.h>

#include <libipa/agc.h>
#include <libipa/awb.h>
#include <libipa/camera_sensor_helper.h>
#include <libipa/fc_queue.h>
#include <libipa/gamma.h>
#include <libipa/lsc.h>

#include "module_data.h"
#include "phase.h"

namespace libcamera {

namespace ipa::mt6833 {

struct IPASessionConfiguration {
	agc::Session agc;
	/* Red, or blue, pixels in a window of the statistics */
	unsigned int windowPixels;
	/* The part of the sensor's picture for the preview, and its size */
	Rectangle crop;
	Size outputSize;
};

struct IPAActiveState {
	struct {
		std::optional<uint32_t> position;
		/* Of the last frame, if the sensor has such pixels */
		std::optional<PhaseRegions> phase;
	} af;
	agc::ActiveState agc;
	awb::ActiveState awb;
	struct {
		/* Set by the application */
		std::optional<Matrix<float, 3, 3>> manual;
	} ccm;
	gamma::ActiveState gamma;
	lsc::ActiveState lsc;
	/* Of the last preview, one for each strip */
	std::vector<mt6833_dip_stats> dipStats;
};

struct IPAFrameContext : public FrameContext {
	agc::FrameContext agc;
	awb::FrameContext awb;
	struct {
		std::optional<Matrix<float, 3, 3>> manual;
		Matrix<float, 3, 3> ccm;
	} ccm;
	gamma::FrameContext gamma;
	lsc::FrameContext lsc;

	struct {
		uint32_t exposure;
		double gain;
	} sensor;

	/* The scene's brightness in stops */
	double lv;

	/* Only valid while the statistics are processed */
	const mt6833_tone_map *toneMap;

	struct {
		bool havePrevious;
		bool usesPrevious;
		bool usesToneMap;
	} dip;
};

struct IPAContext {
	IPAContext(unsigned int frameContextSize)
		: frameContexts(frameContextSize)
	{
	}

	IPACameraSensorInfo sensorInfo;
	ControlInfoMap sensorControls;
	std::unique_ptr<CameraSensorHelper> camHelper;
	ModuleData module;

	IPASessionConfiguration configuration;
	IPAActiveState activeState;
	FCQueue<IPAFrameContext> frameContexts;

	ControlInfoMap::Map ctrlMap;
};

} /* namespace ipa::mt6833 */

} /* namespace libcamera */
