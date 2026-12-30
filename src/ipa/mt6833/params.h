/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024-2025, Ideas On Board
 *
 * MediaTek MT6833 ISP parameters
 */

#pragma once

#include <optional>
#include <stdint.h>

#include <linux/media/mediatek/mt6833-isp.h>

#include <libipa/v4l2_params.h>

namespace libcamera {

namespace ipa::mt6833 {

enum class RawBlock : uint16_t {
	Blc,
	Lsc,
	ToneMap,
	Wb,
};

enum class DipBlock : uint16_t {
	Dm,
	Ccm,
	Dce,
	Ggm,
	Ggm3,
	Iggm,
	Lce,
	Ynr,
	Ee,
	Cnr,
	Nr3d,
	Blc,
	Lsc,
	Wb,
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
MT6833_DEFINE_BLOCK_TYPE(RawBlock, Lsc, raw_params_lsc, RAW_PARAMS_LSC);
MT6833_DEFINE_BLOCK_TYPE(RawBlock, ToneMap, raw_params_tone_map, RAW_PARAMS_TONE_MAP);
MT6833_DEFINE_BLOCK_TYPE(RawBlock, Wb, raw_params_wb, RAW_PARAMS_WB);
MT6833_DEFINE_BLOCK_TYPE(DipBlock, Dm, dip_params_dm, DIP_PARAMS_DM);
MT6833_DEFINE_BLOCK_TYPE(DipBlock, Ccm, dip_params_ccm, DIP_PARAMS_CCM);
MT6833_DEFINE_BLOCK_TYPE(DipBlock, Ggm, dip_params_ggm, DIP_PARAMS_GGM);
MT6833_DEFINE_BLOCK_TYPE(DipBlock, Ggm3, dip_params_ggm, DIP_PARAMS_GGM3);
MT6833_DEFINE_BLOCK_TYPE(DipBlock, Iggm, dip_params_iggm, DIP_PARAMS_IGGM);
MT6833_DEFINE_BLOCK_TYPE(DipBlock, Lce, dip_params_lce, DIP_PARAMS_LCE);
MT6833_DEFINE_BLOCK_TYPE(DipBlock, Dce, dip_params_dce, DIP_PARAMS_DCE);
MT6833_DEFINE_BLOCK_TYPE(DipBlock, Ynr, dip_params_ynr, DIP_PARAMS_YNR);
MT6833_DEFINE_BLOCK_TYPE(DipBlock, Ee, dip_params_ee, DIP_PARAMS_EE);
MT6833_DEFINE_BLOCK_TYPE(DipBlock, Cnr, dip_params_cnr, DIP_PARAMS_CNR);
MT6833_DEFINE_BLOCK_TYPE(DipBlock, Nr3d, dip_params_nr3d, DIP_PARAMS_NR3D);
MT6833_DEFINE_BLOCK_TYPE(DipBlock, Blc, raw_params_blc, DIP_PARAMS_BLC);
MT6833_DEFINE_BLOCK_TYPE(DipBlock, Lsc, raw_params_lsc, DIP_PARAMS_LSC);
MT6833_DEFINE_BLOCK_TYPE(DipBlock, Wb, raw_params_wb, DIP_PARAMS_WB);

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

	/* The settings that the preview and the photo have in common */
	template<typename Func>
	void forEachDip(Func func)
	{
		func(dip);
		if (photo)
			func(*photo);
	}

	RawParams raw;
	DipParams dip;
	/* Only for frames with a photo. It starts from the uncorrected raw picture. */
	std::optional<DipParams> photo;
};

} /* namespace ipa::mt6833 */

} /* namespace libcamera */
