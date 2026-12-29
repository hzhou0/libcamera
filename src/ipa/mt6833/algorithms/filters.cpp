/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Ideas On Board
 *
 * MediaTek MT6833 noise reduction and sharpening
 */

#include "filters.h"

#include <algorithm>
#include <cmath>
#include <iterator>

#include <libcamera/base/log.h>

/**
 * \file filters.h
 */

namespace libcamera {

namespace ipa::mt6833::algorithms {

/**
 * \class Filters
 * \brief The DIP's demosaic, noise reduction and sharpening
 *
 * The tuning data has the registers of each block. Fields that depend on the
 * gain have one value for each of the listed gains, and are interpolated in
 * between, except the ones listed as steps.
 */

LOG_DEFINE_CATEGORY(MT6833Filters)

/* Each entry has a register's index, shift and width, followed by the values. */
int Filters::parseFields(const ValueNode &node, unsigned int words,
			 std::vector<Field> *fields) const
{
	for (const auto &entry : node.asList()) {
		auto data = entry.get<std::vector<int32_t>>();
		if (!data || data->size() != gains_.size() + 3)
			return -EINVAL;

		const unsigned int word = (*data)[0];
		const int shift = (*data)[1];
		const int width = (*data)[2];
		if (word >= words || shift < 0 || width < 1 || shift + width > 32)
			return -EINVAL;

		fields->push_back({
			.word = word,
			.shift = static_cast<unsigned int>(shift),
			.mask = ~0U >> (32 - width),
			.values = { data->begin() + 3, data->end() },
		});
	}

	return 0;
}

int Filters::parseBlock(const ValueNode &tuningData, const char *name,
			unsigned int words, Block *block) const
{
	const ValueNode &node = tuningData[name];

	/* Pairs of a register's index and its value */
	auto registers = node["registers"].get<std::vector<uint32_t>>();
	if (!registers || registers->size() % 2) {
		LOG(MT6833Filters, Error) << "Invalid registers of " << name;
		return -EINVAL;
	}

	for (unsigned int i = 0; i < registers->size(); i += 2) {
		if ((*registers)[i] >= words) {
			LOG(MT6833Filters, Error) << "Invalid register of " << name;
			return -EINVAL;
		}

		block->registers.emplace_back((*registers)[i], (*registers)[i + 1]);
	}

	if (parseFields(node["fields"], words, &block->fields) ||
	    parseFields(node["steps"], words, &block->steps)) {
		LOG(MT6833Filters, Error) << "Invalid field of " << name;
		return -EINVAL;
	}

	return 0;
}

/**
 * \copydoc libcamera::ipa::Algorithm::init
 */
int Filters::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	gains_ = tuningData["gains"].get<std::vector<double>>().value_or(std::vector<double>{});
	if (gains_.empty() ||
	    std::adjacent_find(gains_.begin(), gains_.end(),
			       std::greater_equal<>()) != gains_.end()) {
		LOG(MT6833Filters, Error) << "The gains must be a rising list";
		return -EINVAL;
	}

	const struct {
		const char *name;
		unsigned int words;
		Block *block;
	} blocks[] = {
		{ "demosaic", MT6833_DIP_DM_WORDS, &demosaic_ },
		{ "luma", MT6833_DIP_YNR_WORDS, &luma_ },
		{ "sharpness", MT6833_DIP_EE_WORDS, &sharpness_ },
		{ "chroma", MT6833_DIP_CNR_WORDS, &chroma_ },
		{ "temporal", MT6833_DIP_NR3D_WORDS, &temporal_ },
	};

	for (const auto &[name, words, block] : blocks) {
		int ret = parseBlock(tuningData, name, words, block);
		if (ret)
			return ret;
	}

	return 0;
}

template<auto Id>
void Filters::fill(const Block &block, double gain, DipParams &dip) const
{
	auto config = dip.block<Id>();
	config.setEnabled(true);

	std::fill(std::begin(config->regs), std::end(config->regs), 0);
	for (const auto &[word, value] : block.registers)
		config->regs[word] = value;

	gain = std::clamp(gain, gains_.front(), gains_.back());
	unsigned int high = std::distance(gains_.begin(),
					  std::upper_bound(gains_.begin(), gains_.end(), gain));
	high = std::min<unsigned int>(high, gains_.size() - 1);
	unsigned int low = high ? high - 1 : 0;
	double weight = high ? (gain - gains_[low]) / (gains_[high] - gains_[low]) : 0.0;

	for (const Field &field : block.fields) {
		int32_t value = std::lround(std::lerp(static_cast<double>(field.values[low]),
						      static_cast<double>(field.values[high]),
						      weight));
		config->regs[field.word] |= (value & field.mask) << field.shift;
	}

	for (const Field &step : block.steps)
		config->regs[step.word] |= (step.values[high] & step.mask) << step.shift;
}

/**
 * \copydoc libcamera::ipa::Algorithm::prepare
 */
void Filters::prepare([[maybe_unused]] IPAContext &context,
		      [[maybe_unused]] const uint32_t frame,
		      IPAFrameContext &frameContext, Params *params)
{
	double gain = frameContext.agc.gain;

	params->forEachDip([&](DipParams &dip) {
		fill<DipBlock::Dm>(demosaic_, gain, dip);
		fill<DipBlock::Ynr>(luma_, gain, dip);
		fill<DipBlock::Ee>(sharpness_, gain, dip);
		fill<DipBlock::Cnr>(chroma_, gain, dip);
	});

	frameContext.dip.usesPrevious = frameContext.dip.havePrevious;
	if (frameContext.dip.usesPrevious)
		fill<DipBlock::Nr3d>(temporal_, gain, params->dip);
}

REGISTER_IPA_ALGORITHM(Filters, "Filters")

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
