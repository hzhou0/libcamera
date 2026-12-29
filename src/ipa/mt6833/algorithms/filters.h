/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Ideas On Board
 *
 * MediaTek MT6833 noise reduction and sharpening
 */

#pragma once

#include <stdint.h>
#include <utility>
#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::mt6833::algorithms {

class Filters : public Algorithm
{
public:
	Filters() = default;
	~Filters() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext, Params *params) override;

private:
	/* A part of a register that depends on the gain */
	struct Field {
		unsigned int word;
		unsigned int shift;
		uint32_t mask;
		/* One for each entry of gains_ */
		std::vector<int32_t> values;
	};

	struct Block {
		std::vector<std::pair<unsigned int, uint32_t>> registers;
		std::vector<Field> fields;
		/* Not interpolated */
		std::vector<Field> steps;
	};

	int parseFields(const ValueNode &node, unsigned int words,
			std::vector<Field> *fields) const;
	int parseBlock(const ValueNode &tuningData, const char *name,
		       unsigned int words, Block *block) const;

	template<auto Id>
	void fill(const Block &block, double gain, DipParams &dip) const;

	std::vector<double> gains_;
	Block demosaic_;
	Block luma_;
	Block sharpness_;
	Block chroma_;
	Block temporal_;
};

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
