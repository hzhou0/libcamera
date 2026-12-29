/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2021-2022, Ideas On Board
 *
 * MediaTek MT6833 focus
 */

#include "af.h"

#include <libcamera/base/log.h>

/**
 * \file af.h
 */

namespace libcamera {

namespace ipa::mt6833::algorithms {

/**
 * \class Af
 * \brief The lens position
 *
 * The lens goes to the tuning data's position and stays there.
 *
 * \todo Find the position from the sharpness statistics.
 */

LOG_DEFINE_CATEGORY(MT6833Af)

/**
 * \copydoc libcamera::ipa::Algorithm::init
 */
int Af::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	auto position = tuningData["position"].get<uint32_t>();
	if (!position) {
		LOG(MT6833Af, Error) << "No lens position in the tuning file";
		return -EINVAL;
	}

	position_ = *position;

	return 0;
}

/**
 * \copydoc libcamera::ipa::Algorithm::configure
 */
int Af::configure(IPAContext &context,
		  [[maybe_unused]] const IPACameraSensorInfo &configInfo)
{
	context.activeState.af.position = position_;

	return 0;
}

REGISTER_IPA_ALGORITHM(Af, "Af")

} /* namespace ipa::mt6833::algorithms */

} /* namespace libcamera */
