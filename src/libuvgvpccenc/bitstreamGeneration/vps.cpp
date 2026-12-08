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
#include <string>

#include "mapEncoding/mapEncoding.hpp"
#include "uvgutils/log.hpp"

using namespace uvgv3cbitstream;

namespace {

// Lowest level of ISO/IEC 23090-5 Tables A-5 and A-6 whose atlas limits hold for every frame of the GOF: atlas size, projected patches
// per atlas and projected points per atlas. The projected points are bounded by the occupied patch packing blocks of every map. The
// per-second limits are not checked, the encoder not knowing the frame rate. The other limits (one atlas tile, one attribute of three
// dimensions, at most two maps) hold at every level.
// Unlike TMC2, where the level is a user parameter (levelIdc, level 1.0 by default whatever the content), uvgVPCCenc derives it from the
// content of each GOF, so the signalled level can change from one GOF to the next.
uint8_t computeLevelIdc(const uvgvpcc_enc::GOF& gof) {
    struct LevelLimits {
        uint8_t levelIdc;
        size_t maxAtlasSize;
        size_t maxNumProjPatches;
        size_t maxNumProjPoints;
    };
    static constexpr std::array<LevelLimits, 6> levels = {{{30, 2228224, 2048, 1000000},
                                                           {45, 2228224, 4096, 2000000},
                                                           {60, 8912896, 16384, 4000000},
                                                           {75, 8912896, 32384, 8000000},
                                                           {90, 35651584, 65536, 16000000},
                                                           {105, 35651584, 65536, 32000000}}};

    const size_t atlasSize = uvgvpcc_enc::p_->mapWidth * gof.mapHeightGOF;
    const size_t mapCount = uvgvpcc_enc::p_->doubleLayer ? 2 : 1;
    const size_t ppBlockArea = uvgvpcc_enc::p_->patchPackingBlockSize * uvgvpcc_enc::p_->patchPackingBlockSize;
    size_t maxNumPatches = 0;
    size_t maxNumPoints = 0;
    for (const auto& frame : gof.frames) {
        size_t nbOccupiedBlocks = 0;
        for (const auto& patch : *frame->patchList) {
            nbOccupiedBlocks += static_cast<size_t>(std::count_if(patch.ppBlockOccupancyMap_.begin(), patch.ppBlockOccupancyMap_.end(),
                                                                  [](uint8_t occupied) { return occupied != 0; }));
        }
        maxNumPatches = std::max(maxNumPatches, frame->patchList->size());
        maxNumPoints = std::max(maxNumPoints, nbOccupiedBlocks * ppBlockArea * mapCount);
    }

    for (const auto& level : levels) {
        if (atlasSize <= level.maxAtlasSize && maxNumPatches <= level.maxNumProjPatches && maxNumPoints <= level.maxNumProjPoints) {
            return level.levelIdc;
        }
    }
    uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
        "BITSTREAM GENERATION", "GOF " + std::to_string(gof.gofId) + " exceeds the atlas limits of the highest level, level 3.5 is signalled.\n");
    return levels.back().levelIdc;
}

}  // namespace

vps::vps(const std::shared_ptr<uvgvpcc_enc::GOF>& gofUVG) {
    // The codec group of the 2D encoders, the same for the three videos (MapEncoding::initializeEncoderPointers).
    codec_group_ = MapEncoding::codecGroupIdc();

    size_t vps_length_bits = 0;
    ptl_ = fill_ptl(vps_length_bits, computeLevelIdc(*gofUVG));
    gofId = gofUVG->gofId;
    vps_v3c_parameter_set_id_ = gofUVG->gofId % 16;
    vps_atlas_count_minus1_ = 0;
    vps_length_bits += 18;

    for (uint8_t k = 0; k < (vps_atlas_count_minus1_ + 1); k++) {
        vps_atlas_id_.push_back(0);
        vps_frame_width_.push_back(uvgvpcc_enc::p_->mapWidth);
        vps_frame_height_.push_back(gofUVG->mapHeightGOF);
        vps_length_bits += 6 + uvg_calculate_ue_len(vps_frame_width_.back()) + uvg_calculate_ue_len(vps_frame_height_.back());

        bool vps_map_count_minus1 = uvgvpcc_enc::p_->doubleLayer;
        vps_map_count_minus1_.push_back(static_cast<uint8_t>(vps_map_count_minus1));
        if (vps_map_count_minus1_.back() > 0) {
            vps_multiple_map_streams_present_flag_.push_back(false);
        }
        vps_map_absolute_coding_enabled_flag_.push_back({true});
        vps_map_predictor_index_diff_.push_back({static_cast<uint16_t>(false)});
        vps_length_bits += 4 + (vps_map_count_minus1_.back() > 0 ? 1 : 0);

        for (uint8_t i = 1; i <= vps_map_count_minus1_.at(k); ++i) {
            vps_map_absolute_coding_enabled_flag_.at(k).push_back(true);
            if (!vps_map_absolute_coding_enabled_flag_.at(k).at(i)) {
                vps_map_predictor_index_diff_.at(k).push_back(static_cast<uint16_t>(false));
                vps_length_bits += uvg_calculate_ue_len(0);
            }
        }

        vps_auxiliary_video_present_flag_.push_back(false);
        vps_occupancy_video_present_flag_.push_back(true);
        vps_geometry_video_present_flag_.push_back(true);
        vps_attribute_video_present_flag_.push_back(true);
        vps_length_bits += 4;

        occupancy_information oi;
        oi.oi_occupancy_codec_id = codec_group_;
        oi.oi_lossy_occupancy_compression_threshold = 0;
        // The occupancy video is always coded at 8 bits, its nominal bit depth: no conversion, the MSB alignment does not matter.
        oi.oi_occupancy_2d_bit_depth_minus1 = 7;
        oi.oi_occupancy_MSB_align_flag = false;
        occupancy_info_.push_back(oi);
        vps_length_bits += 22;

        geometry_information gi;
        gi.gi_geometry_codec_id = codec_group_;
        // The geometry maps are 8-bit: nominal 2D bit depth 8. The HEVC video may be coded at a higher bit depth (geometryEncodingBitDepth,
        // signalled in the SPS); the 8-bit samples are then shifted left at the Kvazaar input (encoderKvazaar.cpp), so the decoded samples
        // are aligned on their most significant bits, and gi_geometry_MSB_align_flag is 1.
        // ISO/IEC 23090-5:2020 Annex B.3.2 (informative) converts the decoded samples to the nominal bit depth: with the flag equal to 1 it
        // shifts them right by the bit depth difference; with the flag equal to 0 it clips them to the nominal range, which would
        // saturate shifted samples. Annex B allows other conversions of similar visual quality.
        // TMC2 signals 0 even with an HM InternalBitDepth above the nominal bit depth: its decoder does not apply this conversion to the
        // decoded bit depth, it asks the HEVC decoder for pictures at the nominal bit depth (HM OutputBitDepth, rounded), then converts
        // them from 8 to 8 bits. The TMC2 decoder and uvgVPCCdec reconstruct the same points with either value of the flag.
        const size_t geometry_nominal_2d_bitdepth = 8;
        gi.gi_geometry_2d_bit_depth_minus1 = static_cast<uint8_t>(geometry_nominal_2d_bitdepth - 1);
        gi.gi_geometry_MSB_align_flag = uvgvpcc_enc::p_->geometryEncodingBitDepth > geometry_nominal_2d_bitdepth;
        gi.gi_geometry_3d_coordinates_bit_depth_minus1 = static_cast<uint8_t>(uvgvpcc_enc::p_->geoBitDepthInput);
        gi.gi_auxiliary_geometry_codec_id = codec_group_;
        geometry_info_.push_back(gi);
        vps_length_bits += 19 + (vps_auxiliary_video_present_flag_.at(k) ? 8 : 0);

        attribute_information ai;
        ai.ai_attribute_count = 1;
        vps_length_bits += 7;
        for (uint8_t i = 0; i < ai.ai_attribute_count; i++) {
            ai.ai_attribute_type_id.push_back(0);
            ai.ai_attribute_codec_id.push_back(codec_group_);
            ai.ai_auxiliary_attribute_codec_id.push_back(codec_group_);
            vps_length_bits += 12 + (vps_auxiliary_video_present_flag_.at(k) ? 8 : 0);
            ai.ai_attribute_map_absolute_coding_persistence_flag.push_back(false);
            ai.ai_attribute_dimension_minus1.push_back(2);
            const uint8_t d = ai.ai_attribute_dimension_minus1.at(i);
            vps_length_bits += (vps_map_count_minus1_.at(k) > 0 ? 1 : 0) + 6;
            if (d != 0) {
                vps_length_bits += 6;
            }
            ai.ai_attribute_dimension_partitions_minus1.push_back(0);
            ai.ai_attribute_partition_channels_minus1.push_back({0});
            // 8-bit attribute maps, coded at attributeEncodingBitDepth: MSB alignment as for the geometry above.
            const size_t attribute_nominal_2d_bitdepth = 8;
            ai.ai_attribute_2d_bit_depth_minus1.push_back(static_cast<uint8_t>(attribute_nominal_2d_bitdepth - 1));
            ai.ai_attribute_MSB_align_flag.push_back(uvgvpcc_enc::p_->attributeEncodingBitDepth > attribute_nominal_2d_bitdepth);
            vps_length_bits += 6;
        }
        attribute_info_.push_back(ai);
    }

    vps_length_bits += 1;
    vps_extension_present_flag_ = false;
    vps_packing_information_present_flag_ = false;
    vps_miv_extension_present_flag_ = false;
    vps_extension_6bits_ = 0;
    vps_length_bytes_ = std::ceil(static_cast<float>(vps_length_bits) / 8.F);
    vps_extension_length_minus1_ = 0;
    vps_extension_data_byte_ = 0;
}

profile_tier_level vps::fill_ptl(size_t& len, uint8_t levelIdc) const {
    profile_tier_level ptl;
    ptl.ptl_tier_flag = false;
    ptl.ptl_profile_codec_group_idc = codec_group_;
    ptl.ptl_profile_toolset_idc = 1;
    ptl.ptl_profile_reconstruction_idc = 1;
    ptl.ptl_max_decodes_idc = 15;
    ptl.ptl_level_idc = levelIdc;
    ptl.ptl_num_sub_profiles = 0;
    ptl.ptl_extended_sub_profile_flag = false;
    ptl.ptl_toolset_constraints_present_flag = false;
    ptl.ptc = profile_toolset_constraints_information();
    ptl.ptc.ptc_one_v3c_frame_only_flag = false;
    ptl.ptc.ptc_eom_constraint_flag = false;
    ptl.ptc.ptc_plr_constraint_flag = false;
    ptl.ptc.ptc_no_eight_orientations_constraint_flag = false;
    ptl.ptc.ptc_no_45degree_projection_patch_constraint_flag = false;

    len += 72 + ptl.ptl_num_sub_profiles * (ptl.ptl_extended_sub_profile_flag ? 64 : 32);
    const size_t ptc_len = 40 + (ptl.ptc.ptc_num_reserved_constraint_bytes * 8);
    len += (ptl.ptl_toolset_constraints_present_flag ? ptc_len : 0);
    return ptl;
}
