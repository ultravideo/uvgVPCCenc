/*****************************************************************************
 * This file is part of uvgVPCCenc V-PCC encoder.
 *
 * Copyright (c) 2024-present, Tampere University, ITU/ISO/IEC, project contributors
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that the following conditions are met:
 *
 * * Redistributions of source code must retain the above copyright notice, this
 *   list of conditions and the following disclaimer.
 *
 * * Redistributions in binary form must reproduce the above copyright notice, this
 *   list of conditions and the following disclaimer in the documentation and/or
 *   other materials provided with the distribution.
 *
 * * Neither the name of Tampere University, ITU/ISO/IEC nor the names of its
 *   contributors may be used to endorse or promote products derived from
 *   this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS LICENSE.
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR
 * ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION HOWEVER CAUSED AND ON
 * ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 * INCLUDING NEGLIGENCE OR OTHERWISE ARISING IN ANY WAY OUT OF THE USE OF THIS
 ****************************************************************************/

#include "vps.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>

#include "utils/constants.hpp"
#include "utils/gsMapPacking.hpp"

using namespace uvgv3cbitstream;

namespace uvgvpccgs_enc {

vps::vps(const std::shared_ptr<uvgvpccgs_enc::GOF>& gofUVG) {
    codec_group_ = 1;

    size_t vps_length_bits = 0;
    ptl_ = fill_ptl(vps_length_bits);
    gofId = gofUVG->gofId;
    vps_v3c_parameter_set_id = gofUVG->gofId % 16;
    vps_atlas_count_minus1 = 0;
    vps_length_bits += 18;

    // The SphericalHarmonics attribute's dimension/partition counts describe how many SH
    // "levels" (DC + AC bands) are actually meaningful for this content -- derived from the
    // real per-frame adaptation result (uvgformat::AdaptMeta::shAcBandCount), which already
    // reflects the SH degree of the input.
    // Shared with mapGeneration.cpp/mapEncodingStrategy.cpp (gsMapPacking.hpp) so the VPS's
    // declared layout always matches where the packed video actually places its data.
    const int numShLevels = shLevelCount(gofUVG);

    for (uint8_t k = 0; k < (vps_atlas_count_minus1 + 1); k++) {
        vps_atlas_id.push_back(0);
        vps_frame_width.push_back(uvgvpccgs_enc::p_->mapWidth);
        vps_frame_height.push_back(gofUVG->mapHeightGOF);
        vps_length_bits += 6 + uvg_calculate_ue_len(vps_frame_width.back()) + uvg_calculate_ue_len(vps_frame_height.back());

        bool mapCountMinus1 = 0;
        vps_map_count_minus1.push_back(static_cast<uint8_t>(mapCountMinus1));
        if (vps_map_count_minus1.back() > 0) {
            vps_multiple_map_streams_present_flag.push_back(false);
        }
        vps_map_absolute_coding_enabled_flag.push_back({true});
        vps_map_predictor_index_diff.push_back({static_cast<uint16_t>(false)});
        vps_length_bits += 4 + (vps_map_count_minus1.back() > 0 ? 1 : 0);

        for (uint8_t i = 1; i <= vps_map_count_minus1.at(k); ++i) {
            vps_map_absolute_coding_enabled_flag.at(k).push_back(true);
            vps_map_predictor_index_diff.at(k).push_back(0);  // one entry per map, written only when the map is not absolutely coded
            if (!vps_map_absolute_coding_enabled_flag.at(k).at(i)) {
                vps_length_bits += uvg_calculate_ue_len(0);
            }
        }

        vps_auxiliary_video_present_flag.push_back(false);
        vps_occupancy_video_present_flag.push_back(false);
        vps_geometry_video_present_flag.push_back(uvgvpccgs_enc::p_->packingMode != "all");
        vps_attribute_video_present_flag.push_back(uvgvpccgs_enc::p_->packingMode == "none");
        vps_length_bits += 4;

        geometry_information gi;
        gi.gi_geometry_codec_id = codec_group_;
        gi.gi_geometry_2d_bit_depth_minus1 = static_cast<uint8_t>(uvgvpccgs_enc::p_->encoder2Dbitdepth - 1);
        gi.gi_geometry_msb_align_flag = false;
        gi.gi_geometry_3d_coordinates_bit_depth_minus1 = static_cast<uint8_t>(uvgvpccgs_enc::p_->geoPrecisionInput - 1);
        gi.gi_auxiliary_geometry_codec_id = codec_group_;
        geometry_info_.push_back(gi);
        vps_length_bits += 19 + (vps_auxiliary_video_present_flag.at(k) ? 8 : 0);

        attribute_information ai;
        ai.ai_attribute_count = 4;

        std::array<uvgv3cbitstream::ATI, 4> attributeTypeIds{uvgv3cbitstream::ATI::ATTR_TRANSPARENCY, uvgv3cbitstream::ATI::ATTR_SPHERICAL_HARMONICS, uvgv3cbitstream::ATI::ATTR_SCALE, uvgv3cbitstream::ATI::ATTR_ROTATION};
        std::array<uint8_t, 4> ai_attribute_dimension_minus1Ids{0, static_cast<uint8_t>(3 * numShLevels - 1), 2, 2};
        std::array<uint8_t, 4> ai_attribute_dimension_partitions_minus1Ids{0, static_cast<uint8_t>(numShLevels - 1), 0, 0};
        std::array<std::vector<uint16_t>, 4> ai_attribute_partition_channels_minus1Ids{
            std::vector<uint16_t>{0},
            std::vector<uint16_t>(numShLevels, 2),
            std::vector<uint16_t>{2},
            std::vector<uint16_t>{2},
        };
        vps_length_bits += 7;
        for (uint8_t i = 0; i < ai.ai_attribute_count; i++) {
            ai.ai_attribute_type_id.push_back(attributeTypeIds.at(i));
            ai.ai_attribute_codec_id.push_back(codec_group_);
            ai.ai_auxiliary_attribute_codec_id.push_back(codec_group_);
            vps_length_bits += 12 + (vps_auxiliary_video_present_flag.at(k) ? 8 : 0);
            ai.ai_attribute_map_absolute_coding_persistence_flag.push_back(false);
            ai.ai_attribute_dimension_minus1.push_back(ai_attribute_dimension_minus1Ids.at(i));
            const uint8_t d = ai.ai_attribute_dimension_minus1.at(i);
            vps_length_bits += (vps_map_count_minus1.at(k) > 0 ? 1 : 0) + 6;
            if (d != 0) {
                vps_length_bits += 6;
            }
            ai.ai_attribute_dimension_partitions_minus1.push_back(ai_attribute_dimension_partitions_minus1Ids.at(i));
            ai.ai_attribute_partition_channels_minus1.push_back(ai_attribute_partition_channels_minus1Ids.at(i));
            ai.ai_attribute_2d_bit_depth_minus1.push_back(static_cast<uint8_t>(uvgvpccgs_enc::p_->encoder2Dbitdepth - 1));
            ai.ai_attribute_msb_align_flag.push_back(false);
            vps_length_bits += 6;
        }
        attribute_info_.push_back(ai);
    }

    vps_length_bits += 1;

    vps_extension_present_flag = (uvgvpccgs_enc::p_->packingMode != "none");
    vps_extension_count = vps_extension_present_flag ? 1 : 0;

    if (vps_extension_present_flag) {

        const auto W = static_cast<uint16_t>(uvgvpccgs_enc::p_->mapWidth);
        const auto H = static_cast<uint16_t>(gofUVG->mapHeightGOF);

        packing_information pin;
        if (uvgvpccgs_enc::p_->implicitPacking) {
            vps_temporal_packing_enabled_flag = false;
            vps_implicit_packing_mode = uvgvpccgs_enc::p_->implicitPacking;
            pin.pin_packed_map_grid_columns_minus1.clear();
            pin.pin_packed_map_grid_rows_minus1.clear();
        }
        pin.pin_packed_maps_count_minus1 = uvgvpccgs_enc::p_->packingMode == "all" ? 0 : 1;
        vps_multiple_packed_maps_enabled_flag = pin.pin_packed_maps_count_minus1 > 0;
        pin.pin_constituent_frame_count_minus1 = std::vector<uint8_t>(pin.pin_packed_maps_count_minus1 + 1, 0);
        
        pin.pin_codec_id = codec_group_;
        // "all": geometry is inside the packed video; "grouped": geometry goes as GVD.
        const bool geo_in_pin = (uvgvpccgs_enc::p_->packingMode == "all");
        pin.pin_geometry_present_flag = geo_in_pin;
        pin.pin_attribute_present_flag = true;
        // pin_regions_count_minus1 is set below, once the actual number of regions added is
        // known (fewer than the full 20/19 whenever numShLevels < 16 -- see numShLevels above).

        // Geometry info — only written in bitstream when pin_geometry_present_flag is true.
        const auto& gi = geometry_info_.back();
        pin.pin_geometry_2d_bit_depth_minus1             = gi.gi_geometry_2d_bit_depth_minus1;
        pin.pin_geometry_msb_align_flag                  = gi.gi_geometry_msb_align_flag;
        pin.pin_geometry_3d_coordinates_bit_depth_minus1 = gi.gi_geometry_3d_coordinates_bit_depth_minus1;

        // Attribute info — mirror attribute_info_ for this atlas.
        const auto& ai = attribute_info_.back();
        pin.pin_attribute_count = ai.ai_attribute_count;
        for (uint8_t i = 0; i < ai.ai_attribute_count; ++i) {
            pin.pin_attribute_type_id.push_back(static_cast<uint8_t>(ai.ai_attribute_type_id.at(i)));
            pin.pin_attribute_2d_bit_depth_minus1.push_back(ai.ai_attribute_2d_bit_depth_minus1.at(i));
            pin.pin_attribute_msb_align_flag.push_back(ai.ai_attribute_msb_align_flag.at(i));
            pin.pin_attribute_map_absolute_coding_persistence_flag.push_back(ai.ai_attribute_map_absolute_coding_persistence_flag.at(i));
            pin.pin_attribute_dimension_minus1.push_back(ai.ai_attribute_dimension_minus1.at(i));
            pin.pin_attribute_dimension_partitions_minus1.push_back(ai.ai_attribute_dimension_partitions_minus1.at(i));
            pin.pin_attribute_partition_channels_minus1.push_back(ai.ai_attribute_partition_channels_minus1.at(i));
        }

        // Adds one region entry to all per-region vectors.
        auto addRegion = [&](uint8_t packedMapIdx, uint8_t typeIdMinus2,
                             uint16_t topLeftX, uint16_t topLeftY,
                             uint8_t attrIdx, uint8_t partIdx) {
            pin.pin_region_packed_map_index.push_back(packedMapIdx);
            pin.pin_region_tile_id.push_back(0);
            pin.pin_region_type_id_minus2.push_back(typeIdMinus2);
            pin.pin_region_top_left_x.push_back(topLeftX);
            pin.pin_region_top_left_y.push_back(topLeftY);
            pin.pin_region_width_minus1.push_back(static_cast<uint16_t>(W - 1));
            pin.pin_region_height_minus1.push_back(static_cast<uint16_t>(H - 1));
            pin.pin_region_unpack_top_left_x.push_back(0);
            pin.pin_region_unpack_top_left_y.push_back(0);
            pin.pin_region_rotation_flag.push_back(false);
            pin.pin_region_map_index.push_back(0);
            pin.pin_region_auxiliary_data_flag.push_back(false);
            pin.pin_region_attr_index.push_back(attrIdx);
            pin.pin_region_attr_partition_index.push_back(partIdx);
        };

        // Declares a region for logical map `mapId`, at whatever slot/position gsMapPacking.cpp
        // says it actually lands in -- this is the same function mapGeneration.cpp/
        // mapEncodingStrategy.cpp use to place and gather the real pixel data, so the two can
        // never drift out of sync. Silently omits the region if this mapId has no content for
        // the current numShLevels (a truncated SH band).
        //
        // NOTE: mp.slot is the frameMapSlot/bitstreamMaps ARRAY index (0=geometry always,
        // matching mapGeneration.cpp/mapEncodingStrategy.cpp's convention), whereas this
        // function's packedMapIdx is scoped to packing_information's own packed-map list --
        // for "grouped" mode that list excludes geometry entirely (it's separate GVD), so
        // slot 1/2 there must map to packedMapIdx 0/1, not 1/2.
        auto place = [&](size_t mapId, uint8_t typeIdMinus2, uint8_t attrIdx, uint8_t partIdx) {
            MapPlacement mp;
            if (!mapPlacement(mapId, numShLevels, W, H, mp)) {
                return;
            }
            const size_t packedMapIdx = (uvgvpccgs_enc::p_->packingMode == "grouped") ? mp.slot - 1 : mp.slot;
            addRegion(static_cast<uint8_t>(packedMapIdx), typeIdMinus2,
                      static_cast<uint16_t>(mp.pixelColOffset), static_cast<uint16_t>(mp.pixelRowOffset),
                      attrIdx, partIdx);
        };

        if (uvgvpccgs_enc::p_->packingMode == "all") {
            // 1 packed video stream (slot 0): geo, opacity, SH levels present, scale, rotation.
            place(kMapGeo, 1, 0, 0);
            place(kMapOpacity, 2, 0, 0);
            for (int i = 0; i < numShLevels; ++i) {
                place(kMapShBase + static_cast<size_t>(i), 2, 1, static_cast<uint8_t>(i));
            }
            place(kMapScale, 2, 2, 0);
            place(kMapRotation, 2, 3, 0);

            const SlotDimensions dims = slotDimensions(0, numShLevels, W, H);
            pin.pin_packed_map_grid_columns_minus1.push_back(static_cast<uint8_t>(dims.width / W - 1));
            pin.pin_packed_map_grid_rows_minus1.push_back(static_cast<uint8_t>(dims.height / H - 1));
        } else {
            // "grouped": geometry as GVD; 2 packed video streams: slot 1 (opacity/scale/
            // rotation, fixed 3×1) and slot 2 (SH levels actually present).
            place(kMapOpacity, 2, 0, 0);
            place(kMapScale, 2, 2, 0);
            place(kMapRotation, 2, 3, 0);
            for (int i = 0; i < numShLevels; ++i) {
                place(kMapShBase + static_cast<size_t>(i), 2, 1, static_cast<uint8_t>(i));
            }

            const SlotDimensions attrDims = slotDimensions(1, numShLevels, W, H);
            const SlotDimensions shDims = slotDimensions(2, numShLevels, W, H);
            pin.pin_packed_map_grid_columns_minus1.push_back(static_cast<uint8_t>(attrDims.width / W - 1));
            pin.pin_packed_map_grid_rows_minus1.push_back(static_cast<uint8_t>(attrDims.height / H - 1));
            pin.pin_packed_map_grid_columns_minus1.push_back(static_cast<uint8_t>(shDims.width / W - 1));
            pin.pin_packed_map_grid_rows_minus1.push_back(static_cast<uint8_t>(shDims.height / H - 1));
        }

        pin.pin_regions_count_minus1 = static_cast<uint8_t>(pin.pin_region_packed_map_index.size() - 1);

        packing_info_.push_back(pin);
    }

    vps_length_bytes_ = std::ceil(static_cast<float>(vps_length_bits) / 8.F);
}

void vps::setPtlFromContent(const std::shared_ptr<uvgvpccgs_enc::GOF>& gofUVG, const uvgv3cbitstream::AtlasContext& atlas) {
    // ptl_max_decodes_idc: smallest MaxDecodes value (1, 2, 3, 4, 6, 12, 16, 24, 32) that covers the video sub-bitstreams.
    static constexpr std::array<uint64_t, 9> kMaxDecodesByIdc = {1, 2, 3, 4, 6, 12, 16, 24, 32};
    uint64_t numDecodes = 0;
    uint64_t videoBytes = 0;
    for (const auto& map : gofUVG->bitstreamMaps) {
        if (map.empty()) continue;
        ++numDecodes;
        videoBytes += map.size();
    }
    ptl_.ptl_max_decodes_idc = 15;
    for (size_t idc = 0; idc < kMaxDecodesByIdc.size(); ++idc) {
        if (numDecodes <= kMaxDecodesByIdc[idc]) {
            ptl_.ptl_max_decodes_idc = static_cast<uint8_t>(idc);
            break;
        }
    }

    // GS level limits, columns: MaxGSSize, MaxGSPerSec, MaxGSRawPatchesPerSec, MaxGSPictureSize, MaxGSAggregateLumaSr,
    // MaxGSAggregateBitRate tier 0 and tier 1 (kbit/s), LevelMapCountGS, MaxGSNumAttributeCount, MaxGSNumAttributeDims.
    static constexpr std::array<std::array<uint64_t, 10>, 7> kGsLevelTable = {{
        {262144, 983040, 61440, 2097152, 62914560, 20000, 50000, 1, 5, 48},
        {278528, 2088960, 130560, 2228224, 133693440, 20000, 50000, 1, 5, 48},
        {1114112, 3932160, 245760, 8912896, 251658240, 25000, 100000, 1, 5, 48},
        {1114112, 8355840, 522240, 8912896, 534773760, 40000, 160000, 1, 5, 48},
        {1114112, 16711680, 1044480, 8912896, 1069547520, 60000, 240000, 1, 5, 48},
        {4456448, 16711680, 1044480, 35651584, 1069547520, 60000, 240000, 1, 5, 48},
        {4456448, 33423360, 2088960, 35651584, 2139095040, 120000, 480000, 1, 5, 48},
    }};
    static constexpr std::array<uint8_t, 7> kGsLevelIdc = {30, 33, 60, 63, 66, 90, 93};
    constexpr uint64_t kFrameRate = 30;

    uint64_t maxGsSize = 0, gsPerWindow = 0, rawPatchesPerWindow = 0;
    for (const auto& tile : atlas.atlas_data_) {
        uint64_t gsInFrame = 0;
        for (const auto& pid : tile.atdu_.patch_information_data_) {
            if (pid.atdu_patch_mode != APM::I_RAW) continue;
            gsInFrame += static_cast<uint64_t>(pid.raw_patch_data_unit_.rpdu_points_minus1) + 1;
            ++rawPatchesPerWindow;
        }
        maxGsSize = std::max(maxGsSize, gsInFrame);
        gsPerWindow += gsInFrame;
    }

    // Picture sizes of the video sub-bitstreams, as the map generation allocates them (mapGeneration.cpp).
    const size_t W = uvgvpccgs_enc::p_->mapWidth;
    const size_t H = gofUVG->mapHeightGOF;
    const int numShLevels = shLevelCount(gofUVG);
    uint64_t maxPictureSize = 0, lumaPerFrame = 0;
    for (size_t slot = 0; slot < gofUVG->bitstreamMaps.size(); ++slot) {
        if (gofUVG->bitstreamMaps[slot].empty()) continue;
        const SlotDimensions dims = (uvgvpccgs_enc::p_->packingMode == "none") ? SlotDimensions{W, H}
                                                                                : slotDimensions(slot, numShLevels, W, H);
        const uint64_t pictureSize = static_cast<uint64_t>(dims.width) * dims.height;
        maxPictureSize = std::max(maxPictureSize, pictureSize);
        lumaPerFrame += pictureSize;
    }
    const uint64_t nbFrames = std::max<uint64_t>(gofUVG->nbFrames, 1);
    uint64_t lumaPerWindow = lumaPerFrame * nbFrames;
    uint64_t kbitPerWindow = (videoBytes * 8 + 999) / 1000;
    if (nbFrames > kFrameRate) {  // a GOF longer than one second: per-second averages
        gsPerWindow = (gsPerWindow * kFrameRate + nbFrames - 1) / nbFrames;
        rawPatchesPerWindow = (rawPatchesPerWindow * kFrameRate + nbFrames - 1) / nbFrames;
        lumaPerWindow = lumaPerFrame * kFrameRate;
        kbitPerWindow = (kbitPerWindow * kFrameRate + nbFrames - 1) / nbFrames;
    }

    const uint64_t mapCount = static_cast<uint64_t>(vps_map_count_minus1.empty() ? 0 : vps_map_count_minus1[0]) + 1;
    uint64_t attributeCount = 0, maxAttributeDims = 0;
    if (!attribute_info_.empty()) {
        const auto& ai = attribute_info_[0];
        attributeCount = ai.ai_attribute_count;
        for (size_t i = 0; i < ai.ai_attribute_dimension_minus1.size(); ++i) {
            maxAttributeDims = std::max<uint64_t>(maxAttributeDims, static_cast<uint64_t>(ai.ai_attribute_dimension_minus1[i]) + 1);
        }
    }

    ptl_.ptl_tier_flag = false;
    ptl_.ptl_level_idc = 255;  // level 8.5: no GS level fits (TMC2 release-28.1 does the same)
    for (size_t l = 0; l < kGsLevelTable.size(); ++l) {
        const auto& lim = kGsLevelTable[l];
        if (maxGsSize <= lim[0] && gsPerWindow <= lim[1] && rawPatchesPerWindow <= lim[2] && maxPictureSize <= lim[3] &&
            lumaPerWindow <= lim[4] && kbitPerWindow <= lim[5] && mapCount <= lim[7] && attributeCount <= lim[8] &&
            maxAttributeDims <= lim[9]) {
            ptl_.ptl_level_idc = kGsLevelIdc[l];
            break;
        }
    }
}

profile_tier_level vps::fill_ptl(size_t& len) const {
    profile_tier_level ptl;
    ptl.ptl_tier_flag = false;
    ptl.ptl_profile_codec_group_idc = codec_group_;
    ptl.ptl_profile_toolset_idc = 2;
    ptl.ptl_profile_reconstruction_idc = 3;
    ptl.ptl_max_decodes_idc = 8;
    ptl.ptl_level_idc = 90;
    ptl.ptl_num_sub_profiles = 0;
    ptl.ptl_extended_sub_profile_flag = false;
    ptl.ptl_toolset_constraints_present_flag = false;
    ptl.ptc = profile_toolset_constraints_information();
    ptl.ptc.ptc_one_v3c_frame_only_flag = true;
    ptl.ptc.ptc_eom_constraint_flag = false;
    ptl.ptc.ptc_plr_constraint_flag = false;
    ptl.ptc.ptc_no_eight_orientations_constraint_flag = false;
    ptl.ptc.ptc_no_45degree_projection_patch_constraint_flag = false;

    len += 72 + ptl.ptl_num_sub_profiles * (ptl.ptl_extended_sub_profile_flag ? 64 : 32);
    const size_t ptc_len = 40 + (ptl.ptc.ptc_num_reserved_constraint_bytes * 8);
    len += (ptl.ptl_toolset_constraints_present_flag ? ptc_len : 0);
    return ptl;
}

}  // namespace uvgvpccgs_enc
