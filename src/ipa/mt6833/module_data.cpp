/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * MediaTek MT6833 calibration of the camera module
 */

#include "module_data.h"

#include <algorithm>
#include <numeric>

#include <libcamera/base/log.h>

/**
 * \file module_data.h
 */

namespace libcamera {

LOG_DEFINE_CATEGORY(MT6833Module)

namespace ipa::mt6833 {

namespace {

/*
 * The layout of the OV48B and OV8856 modules. A block starts with a flag that is
 * 1 if the block is valid and ends with a checksum over all bytes before.
 */
struct Block {
	const char *name;
	size_t start;
	size_t checksum;
};

constexpr Block kLensBlock{ "lens", 0x0027, 0x0043 };
constexpr size_t kLensNear = 0x002b;
constexpr size_t kLensFar = 0x002f;

constexpr Block kColourBlock{ "colour", 0x0757, 0x076b };
constexpr size_t kColourModule = 0x075b;
constexpr size_t kColourReference = 0x0763;

constexpr Block kShadingBlock{ "shading", 0x0777, 0x0ec8 };
constexpr size_t kShadingTable = 0x07c0;

constexpr Block kPhaseBlock{ "phase", 0x16ab, 0x1c8f };
constexpr size_t kPhaseSlopes = 0x18a3;
/* With the version, others count in other units */
constexpr std::array<uint8_t, 8> kPhaseSlopesMagic{ 'P', 'D', '0', '2', 0x0f, 0x5c, 0xe5, 0x00 };
/* Magic, version, size, rows, columns, number of measurements */
constexpr size_t kPhaseSlopesHeader = 16;
constexpr double kPhaseSlopesOne = 512.0;

unsigned int be16(std::span<const uint8_t> data, size_t offset)
{
	return data[offset] << 8 | data[offset + 1];
}

unsigned int le16(std::span<const uint8_t> data, size_t offset)
{
	return data[offset + 1] << 8 | data[offset];
}

bool isValid(std::span<const uint8_t> data, const Block &block)
{
	if (data.size() > block.checksum && data[block.start] == 1) {
		auto bytes = data.subspan(block.start, block.checksum - block.start);
		unsigned int sum = std::accumulate(bytes.begin(), bytes.end(), 0U);
		if (sum % 255 == data[block.checksum])
			return true;
	}

	LOG(MT6833Module, Warning)
		<< "The module has no valid " << block.name << " calibration";
	return false;
}

/* The distance in cm and the lens position */
ModuleData::LensPoint lensPoint(std::span<const uint8_t> data, size_t offset)
{
	return { 100.0 / std::max(be16(data, offset), 1U), be16(data, offset + 2) };
}

} /* namespace */

/**
 * \struct ModuleData
 * \brief The calibration that the maker of the camera module measured
 *
 * Every module differs a little from the one that the tuning file was made with.
 * What is missing or damaged here comes from the tuning file.
 */

/**
 * \brief Read the content of the module's memory chip
 * \param[in] sensorModel The sensor's model
 * \param[in] data The content, empty if there is no chip
 */
void ModuleData::parse(const std::string &sensorModel, std::span<const uint8_t> data)
{
	/* Only this one can focus */
	const bool focus = sensorModel == "ov48b";

	if ((!focus && sensorModel != "ov8856") || data.empty()) {
		LOG(MT6833Module, Info) << "No calibration of the module";
		return;
	}

	if (focus && isValid(data, kLensBlock)) {
		LensPoint close = lensPoint(data, kLensNear);
		LensPoint distant = lensPoint(data, kLensFar);
		if (close.first > distant.first && close.second > distant.second)
			lens = { distant, close };
	}

	if (isValid(data, kColourBlock)) {
		/* Red, two greens and blue of a grey surface */
		auto relativeToGreen = [&](size_t offset, unsigned int colour) {
			double green = be16(data, offset + 2) + be16(data, offset + 4);
			return 2.0 * be16(data, offset + 2 * colour) / std::max(green, 1.0);
		};
		double red = relativeToGreen(kColourModule, 0);
		double blue = relativeToGreen(kColourModule, 3);
		if (red > 0.0 && blue > 0.0)
			colourGains = RGB<double>{ {
				relativeToGreen(kColourReference, 0) / red,
				1.0,
				relativeToGreen(kColourReference, 3) / blue,
			} };
	}

	if (isValid(data, kShadingBlock)) {
		shading.emplace();
		size_t offset = kShadingTable;
		for (auto &point : *shading) {
			for (uint16_t &gain : point) {
				gain = le16(data, offset);
				offset += 2;
			}
		}
	}

	if (focus && isValid(data, kPhaseBlock) &&
	    std::equal(kPhaseSlopesMagic.begin(), kPhaseSlopesMagic.end(),
		       data.begin() + kPhaseSlopes)) {
		phaseSlopes.emplace();
		size_t offset = kPhaseSlopes + kPhaseSlopesHeader;
		for (double &slope : *phaseSlopes) {
			slope = le16(data, offset) / kPhaseSlopesOne;
			offset += 2;
		}
	}

	LOG(MT6833Module, Info)
		<< "Calibration of the module:" << (lens ? " lens" : "")
		<< (colourGains != RGB<double>{ 1.0 } ? " colour" : "")
		<< (shading ? " shading" : "") << (phaseSlopes ? " phase" : "");
}

} /* namespace ipa::mt6833 */

} /* namespace libcamera */
