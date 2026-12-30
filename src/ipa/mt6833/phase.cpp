/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * MediaTek MT6833 phase detection
 */

#include "phase.h"

#include <algorithm>
#include <cmath>
#include <string.h>

/**
 * \file phase.h
 */

namespace libcamera {

namespace ipa::mt6833 {

namespace {

/*
 * The OV48B has one block of phase detection pixels in 16x16 pixels. A block has
 * four lines with two pairs, which are 8 pixels apart. Every other line is moved
 * by 4 pixels. In a pair the right pixel comes first.
 */
constexpr unsigned int kBlocksH = 248;
constexpr unsigned int kBlocksV = 187;
constexpr unsigned int kLinesPerBlock = 4;
constexpr unsigned int kPairsPerBlock = 2;
constexpr unsigned int kLineSamples = kBlocksH * kPairsPerBlock * 2;

/* Regions in blocks. They cover the middle of the picture. */
constexpr unsigned int kRegionWidth = 24;
constexpr unsigned int kRegionHeight = 16;
constexpr unsigned int kRegionsLeft = (kBlocksH - kPhaseRegionsH * kRegionWidth) / 2;
constexpr unsigned int kRegionsTop = (kBlocksV - kPhaseRegionsV * kRegionHeight) / 2;

/* Lines of so many blocks are added up against noise. */
constexpr unsigned int kStripHeight = 4;
constexpr unsigned int kStrips = kRegionHeight / kStripHeight;

/* With the moved lines in between there is a point every 4 pixels. */
constexpr unsigned int kPixelsPerPoint = 4;
constexpr unsigned int kPoints = kRegionWidth * kPairsPerBlock * 2;

/* The edge filter's length, and the largest shift to look for, in points */
constexpr unsigned int kFilter = 4;
constexpr int kMaxShift = 6;
constexpr unsigned int kEdges = kPoints - 2 * kFilter;

using Line = std::array<double, kPoints>;
using Edges = std::array<double, kEdges>;

/* Differences between neighbouring means, in relation to the brightness */
Edges findEdges(const Line &line)
{
	double mean = 0.0;
	for (double value : line)
		mean += value / kPoints;

	Edges edges;
	for (unsigned int i = 0; i < kEdges; i++) {
		double difference = 0.0;
		for (unsigned int j = 0; j < kFilter; j++)
			difference += line[i + kFilter + j] - line[i + j];
		edges[i] = difference / std::max(mean, 1.0);
	}

	return edges;
}

void measureRegion(const uint16_t *samples, unsigned int left, unsigned int top,
		   PhaseRegion &region)
{
	std::array<double, 2 * kMaxShift + 1> cost{};

	for (unsigned int strip = 0; strip < kStrips; strip++) {
		Line leftLine{}, rightLine{};

		for (unsigned int i = 0; i < kStripHeight * kLinesPerBlock; i++) {
			unsigned int line = (top + strip * kStripHeight) * kLinesPerBlock + i;
			std::array<uint16_t, kPoints> pairs;

			/* The buffer is slow to read. */
			memcpy(pairs.data(),
			       samples + line * kLineSamples + left * kPairsPerBlock * 2,
			       sizeof(pairs));

			unsigned int offset = line % 2 ? 0 : 1;
			for (unsigned int j = 0; j < kPoints; j += 2) {
				rightLine[j + offset] += pairs[j];
				leftLine[j + offset] += pairs[j + 1];
			}
		}

		const Edges leftEdges = findEdges(leftLine);
		const Edges rightEdges = findEdges(rightLine);

		for (int shift = -kMaxShift; shift <= kMaxShift; shift++) {
			for (unsigned int i = kMaxShift; i < kEdges - kMaxShift; i++)
				cost[shift + kMaxShift] +=
					std::abs(leftEdges[i] - rightEdges[i + shift]);
		}
	}

	const auto best = std::min_element(cost.begin(), cost.end());
	double sum = 0.0;
	for (double value : cost)
		sum += value;

	region.shift = 0.0;
	region.confidence = 0.0;
	/* A shift at the limit is a guess. */
	if (best == cost.begin() || best == cost.end() - 1 || sum <= 0.0)
		return;

	/* The lowest point of the parabola through the best three */
	double bend = best[-1] - 2.0 * best[0] + best[1];
	double fraction = bend > 0.0 ? 0.5 * (best[-1] - best[1]) / bend : 0.0;

	region.shift = (best - cost.begin() - kMaxShift + fraction) * kPixelsPerPoint;
	region.confidence = 100.0 * (1.0 - *best * cost.size() / sum);
}

} /* namespace */

/**
 * \brief Measure the shift between the two halves' pictures
 * \param[in] data The sensor's phase detection pixels
 * \param[out] regions The result for the regions of the picture
 * \return False if there are not enough data
 */
bool measurePhase(std::span<const uint8_t> data, PhaseRegions &regions)
{
	if (data.size() < kLineSamples * kLinesPerBlock * kBlocksV * sizeof(uint16_t))
		return false;

	const uint16_t *samples = reinterpret_cast<const uint16_t *>(data.data());

	for (unsigned int i = 0; i < regions.size(); i++) {
		unsigned int left = kRegionsLeft + i % kPhaseRegionsH * kRegionWidth;
		unsigned int top = kRegionsTop + i / kPhaseRegionsH * kRegionHeight;

		regions[i].x = (left + kRegionWidth / 2.0) / kBlocksH;
		regions[i].y = (top + kRegionHeight / 2.0) / kBlocksV;
		measureRegion(samples, left, top, regions[i]);
	}

	return true;
}

} /* namespace ipa::mt6833 */

} /* namespace libcamera */
