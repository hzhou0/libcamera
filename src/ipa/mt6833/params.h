/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024-2025, Ideas On Board
 *
 * MediaTek MT6833 ISP parameters
 */

#pragma once

#include <stdint.h>

#include <linux/media/mediatek/mt6833-isp.h>

#include <libipa/v4l2_params.h>

namespace libcamera {

namespace ipa::mt6833 {

enum class RawBlock : uint16_t {
	Blc,
	Wb,
};

enum class DipBlock : uint16_t {
	Ccm,
	Ggm,
};

namespace details {

template<auto B>
struct block_type {
};

#define MT6833_DEFINE_BLOCK_TYPE(stage, id, cfgType, blkType)			\
template<>									\
struct block_type<stage::id> {							\
	using type = struct mt6833_##cfgType;					\
	static constexpr auto blockType = MT6833_##blkType;			\
}

MT6833_DEFINE_BLOCK_TYPE(RawBlock, Blc, raw_params_blc, RAW_PARAMS_BLC);
MT6833_DEFINE_BLOCK_TYPE(RawBlock, Wb, raw_params_wb, RAW_PARAMS_WB);
MT6833_DEFINE_BLOCK_TYPE(DipBlock, Ccm, dip_params_ccm, DIP_PARAMS_CCM);
MT6833_DEFINE_BLOCK_TYPE(DipBlock, Ggm, dip_params_ggm, DIP_PARAMS_GGM);

template<typename T>
struct param_traits {
	using id_type = T;

	template<id_type Id>
	using id_to_details = block_type<Id>;
};

} /* namespace details */

using RawParams = V4L2Params<details::param_traits<RawBlock>>;
using DipParams = V4L2Params<details::param_traits<DipBlock>>;

/* The settings of both stages for one frame */
struct Params {
	Params(std::span<uint8_t> rawData, std::span<uint8_t> dipData)
		: raw(rawData, V4L2_ISP_PARAMS_VERSION_V1),
		  dip(dipData, V4L2_ISP_PARAMS_VERSION_V1)
	{
	}

	RawParams raw;
	DipParams dip;
};

} /* namespace ipa::mt6833 */

} /* namespace libcamera */
