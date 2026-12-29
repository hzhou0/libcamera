/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2021-2022, Ideas On Board
 *
 * MediaTek MT6833 focus
 */

#pragma once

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

private:
	uint32_t position_ = 0;
};

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
