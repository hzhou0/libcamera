/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2021-2024, Ideas On Board
 *
 * MediaTek MT6833 control algorithm interface
 */

#pragma once

#include <libipa/algorithm.h>

#include "module.h"

namespace libcamera {

namespace ipa::mt6833 {

class Algorithm : public libcamera::ipa::Algorithm<Module>
{
};

} /* namespace ipa::mt6833 */

} /* namespace libcamera */
