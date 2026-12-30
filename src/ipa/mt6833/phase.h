/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * MediaTek MT6833 phase detection
 */

#pragma once

#include <array>
#include <span>
#include <stdint.h>

namespace libcamera {

namespace ipa::mt6833 {

/* How far the pictures of the two halves of the lens are apart */
struct PhaseRegion {
	/* Place in the picture, from 0 to 1 */
	double x;
	double y;
	/* In pixels, positive if the lens focuses too far away */
	double shift;
	/* From 0 (no match) to 100 */
	double confidence;
};

constexpr unsigned int kPhaseRegionsH = 3;
constexpr unsigned int kPhaseRegionsV = 3;

using PhaseRegions = std::array<PhaseRegion, kPhaseRegionsH * kPhaseRegionsV>;

bool measurePhase(std::span<const uint8_t> data, PhaseRegions &regions);

} /* namespace ipa::mt6833 */

} /* namespace libcamera */
