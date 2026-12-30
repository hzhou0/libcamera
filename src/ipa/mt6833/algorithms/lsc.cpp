/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * MediaTek MT6833 lens shading correction
 */

#include "lsc.h"

#include <cstdlib>
#include <vector>

#include <libcamera/property_ids.h>

/**
 * \file lsc.h
 */

namespace libcamera {

namespace ipa::mt6833::algorithms {

/**
 * \class LensShadingCorrection
 * \brief Lens shading correction
 *
 * The tuning file has the gains at the corners of the hardware's cells, for a few
 * colour temperatures. The sensor always sends its full picture, so they need not
 * be adapted to a crop.
 */

namespace {

constexpr unsigned int kNumPoints = MT6833_RAW_LSC_CELLS + 1;

/* A change of the colour temperature that is worth a new table */
constexpr unsigned int kMinColourTemperatureChange = 100;

/* Terms of the polynomial that describes a cell */
enum Term {
	XY = 7,
	X = 9,
	Y = 10,
	One = 11,
};

uint16_t signMagnitude(int value)
{
	return (value < 0 ? 0x8000 : 0) | std::abs(value);
}

/* Turns the gains at the corners of the cells into the hardware's polynomials */
void fillCells(const std::vector<uint16_t> &gains, unsigned int colour,
	       mt6833_raw_lsc_color (*cells)[MT6833_RAW_LSC_CELLS][4])
{
	for (unsigned int row = 0; row < MT6833_RAW_LSC_CELLS; row++) {
		for (unsigned int col = 0; col < MT6833_RAW_LSC_CELLS; col++) {
			const uint16_t *top = &gains[row * kNumPoints + col];
			const uint16_t *bottom = top + kNumPoints;
			uint16_t *coef = cells[row][col][colour].coef;

			/* The hardware doubles all terms but the last. */
			coef[X] = signMagnitude((top[1] - top[0]) / 2);
			coef[Y] = signMagnitude((bottom[0] - top[0]) / 2);
			coef[XY] = signMagnitude((bottom[1] - bottom[0] -
						  top[1] + top[0]) / 2);
			coef[One] = top[0];
		}
	}
}

} /* namespace */

/**
 * \copydoc libcamera::ipa::Algorithm::init
 */
int LensShadingCorrection::init(IPAContext &context, const ValueNode &tuningData)
{
	return lsc_.init(tuningData, context.ctrlMap,
			 { .keys = { "r", "gr", "gb", "b" },
			   .numHSamples = kNumPoints,
			   .numVSamples = kNumPoints,
			   .sensorSize = {} });
}

/**
 * \copydoc libcamera::ipa::Algorithm::configure
 */
int LensShadingCorrection::configure(IPAContext &context,
				     const IPACameraSensorInfo &configInfo)
{
	switch (configInfo.cfaPattern) {
	case properties::draft::ColorFilterArrangementRGGB:
		colours_ = { "r", "gr", "gb", "b" };
		break;
	case properties::draft::ColorFilterArrangementGRBG:
		colours_ = { "gr", "r", "b", "gb" };
		break;
	case properties::draft::ColorFilterArrangementGBRG:
		colours_ = { "gb", "b", "r", "gr" };
		break;
	case properties::draft::ColorFilterArrangementBGGR:
		colours_ = { "b", "gb", "gr", "r" };
		break;
	default:
		return -EINVAL;
	}

	colourTemperature_ = 0;

	return lsc_.configure(context.activeState.lsc, configInfo.analogCrop, {}, {});
}

/**
 * \copydoc libcamera::ipa::Algorithm::queueRequest
 */
void LensShadingCorrection::queueRequest(IPAContext &context,
					 [[maybe_unused]] const uint32_t frame,
					 IPAFrameContext &frameContext,
					 const ControlList &controls)
{
	lsc_.queueRequest(context.activeState.lsc, frameContext.lsc, controls);
}

/**
 * \copydoc libcamera::ipa::Algorithm::prepare
 */
void LensShadingCorrection::prepare([[maybe_unused]] IPAContext &context,
				    const uint32_t frame,
				    IPAFrameContext &frameContext, Params *params)
{
	unsigned int ct = frameContext.awb.colourTemperature;
	bool moved = std::abs(static_cast<int>(ct - colourTemperature_)) >=
		     static_cast<int>(kMinColourTemperatureChange);

	auto fill = [&](auto config) {
		config.setEnabled(frameContext.lsc.enabled);
		if (!frameContext.lsc.enabled)
			return;

		const auto &components = lsc_.interpolateComponents(ct);
		for (unsigned int c = 0; c < colours_.size(); c++)
			fillCells(components.at(colours_[c]), c, config->cells);
	};

	/* A photo starts from the uncorrected raw picture. */
	if (params->photo)
		fill(params->photo->block<DipBlock::Lsc>());

	if (frame > 0 && !frameContext.lsc.update && !moved)
		return;

	colourTemperature_ = ct;
	fill(params->raw.block<RawBlock::Lsc>());
}

/**
 * \copydoc libcamera::ipa::Algorithm::process
 */
void LensShadingCorrection::process([[maybe_unused]] IPAContext &context,
				    [[maybe_unused]] const uint32_t frame,
				    IPAFrameContext &frameContext,
				    [[maybe_unused]] const mt6833_raw_stats *stats,
				    ControlList &metadata)
{
	lsc_.process(frameContext.lsc, metadata);
}

REGISTER_IPA_ALGORITHM(LensShadingCorrection, "LensShadingCorrection")

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
