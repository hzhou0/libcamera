/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2022-2024, Ideas On Board
 *
 * MediaTek MT6833 IPA module
 */

#pragma once

#include <linux/media/mediatek/mt6833-isp.h>

#include <libcamera/ipa/mt6833_ipa_interface.h>

#include <libipa/module.h>

#include "ipa_context.h"
#include "params.h"

namespace libcamera {

namespace ipa::mt6833 {

using Module = ipa::Module<IPAContext, IPAFrameContext, IPACameraSensorInfo,
			   Params, mt6833_raw_stats>;

} /* namespace ipa::mt6833 */

} /* namespace libcamera */
