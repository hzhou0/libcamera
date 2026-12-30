/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * MediaTek MT6833 calibration of the camera module
 */

#pragma once

#include <array>
#include <optional>
#include <span>
#include <stdint.h>
#include <string>
#include <utility>

#include "libipa/colours.h"

namespace libcamera {

namespace ipa::mt6833 {

/* What the module's memory chip tells, as far as it has it */
struct ModuleData {
	static constexpr unsigned int kShadingPoints = 15;
	static constexpr unsigned int kSlopeCells = 8;

	/* From dioptres to lens positions, for two distances */
	using LensPoint = std::pair<double, double>;
	/* In rows, for blue, green in the rows of blue, green in those of red, red */
	using Shading = std::array<std::array<uint16_t, 4>, kShadingPoints * kShadingPoints>;
	/* Lens positions per pixel of phase shift, in rows */
	using Slopes = std::array<double, kSlopeCells * kSlopeCells>;

	void parse(const std::string &sensorModel, std::span<const uint8_t> data);

	std::optional<std::pair<LensPoint, LensPoint>> lens;
	/* Brings the module's colours to those of the one used for tuning */
	RGB<double> colourGains{ 1.0 };
	std::optional<Shading> shading;
	std::optional<Slopes> phaseSlopes;
};

} /* namespace ipa::mt6833 */

} /* namespace libcamera */
