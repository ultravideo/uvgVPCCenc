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

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "const_defs.h"

namespace uvgv3cbitstream {



struct profile_toolset_constraints_information {
    bool ptc_one_v3c_frame_only_flag = false;
    bool ptc_eom_constraint_flag = false;
    uint8_t ptc_max_map_count_minus1 = 1;
    uint8_t ptc_max_atlas_count_minus1 = 0;
    bool ptc_multiple_map_streams_constraint_flag = false;
    bool ptc_plr_constraint_flag = false;
    uint8_t ptc_attribute_max_dimension_minus1 = 2;
    uint8_t ptc_attribute_max_dimension_partitions_minus1 = 0;
    bool ptc_no_eight_orientations_constraint_flag = true;
    bool ptc_no_45degree_projection_patch_constraint_flag = true;
    bool ptc_restricted_geometry_flag = false;
    uint8_t ptc_num_reserved_constraint_bytes = 0;
    std::vector<uint8_t> ptc_reserved_constraint_byte = {};
};

struct profile_tier_level {
    bool ptl_tier_flag = false;
    uint8_t ptl_profile_codec_group_idc = 0;
    uint8_t ptl_profile_toolset_idc = 0;
    uint8_t ptl_profile_reconstruction_idc = 0;
    uint8_t ptl_max_decodes_idc = 0;
    uint8_t ptl_level_idc = 0;
    uint8_t ptl_num_sub_profiles = 0;
    bool ptl_extended_sub_profile_flag = false;
    std::vector<uint32_t> ptl_sub_profile_idc_32 = {};
    std::vector<uint64_t> ptl_sub_profile_idc_64 = {};
    bool ptl_toolset_constraints_present_flag = false;
    profile_toolset_constraints_information ptc;
};

struct occupancy_information {
    uint8_t oi_lossy_occupancy_compression_threshold = 0;
    uint8_t oi_occupancy_2d_bit_depth_minus1 = 10;
    bool oi_occupancy_msb_align_flag = false;
    uint8_t oi_occupancy_codec_id = 0;
};

struct geometry_information {
    uint8_t gi_geometry_codec_id = 0;
    uint8_t gi_geometry_2d_bit_depth_minus1 = 10;
    bool gi_geometry_msb_align_flag = false;
    uint8_t gi_geometry_3d_coordinates_bit_depth_minus1 = 9;
    uint8_t gi_auxiliary_geometry_codec_id = 0;
};

struct attribute_information {
    uint8_t ai_attribute_count = 0;
    std::vector<uint8_t> ai_attribute_type_id = {};
    std::vector<uint8_t> ai_attribute_codec_id = {};
    std::vector<uint8_t> ai_auxiliary_attribute_codec_id = {};
    std::vector<bool> ai_attribute_map_absolute_coding_persistence_flag = {};
    std::vector<uint8_t> ai_attribute_dimension_minus1 = {};
    std::vector<uint8_t> ai_attribute_dimension_partitions_minus1 = {};
    std::vector<std::vector<uint16_t>> ai_attribute_partition_channels_minus1{};
    std::vector<uint8_t> ai_attribute_2d_bit_depth_minus1 = {};
    std::vector<bool> ai_attribute_msb_align_flag = {};
};

struct packing_information {
    uint8_t pin_codec_id = 0;
    bool pin_occupancy_present_flag = false;
    bool pin_geometry_present_flag = false;
    bool pin_attribute_present_flag = false;
    // occupancy info
    uint8_t pin_occupancy_2d_bit_depth_minus1 = 7;
    bool pin_occupancy_msb_align_flag = false;
    uint8_t pin_lossy_occupancy_compression_threshold = 0;
    // geometry info
    uint8_t pin_geometry_2d_bit_depth_minus1 = 10;
    bool pin_geometry_msb_align_flag = false;
    uint8_t pin_geometry_3d_coordinates_bit_depth_minus1 = 9;
    // attribute info
    uint8_t pin_attribute_count = 0;
    std::vector<uint8_t> pin_attribute_type_id = {};
    std::vector<uint8_t> pin_attribute_2d_bit_depth_minus1 = {};
    std::vector<bool> pin_attribute_msb_align_flag = {};
    std::vector<bool> pin_attribute_map_absolute_coding_persistence_flag = {};
    std::vector<uint8_t> pin_attribute_dimension_minus1 = {};
    std::vector<uint8_t> pin_attribute_dimension_partitions_minus1 = {};
    std::vector<std::vector<uint16_t>> pin_attribute_partition_channels_minus1{};
    //
    uint8_t pin_regions_count_minus1 = 0;
    uint8_t pin_packed_maps_count_minus1 = 0;
    std::vector<uint8_t> pin_constituent_frame_count_minus1 = {};
    std::vector<uint8_t> pin_region_constituent_frame_index = {};
    std::vector<uint8_t> pin_packed_map_grid_columns_minus1 = {};
    std::vector<uint8_t> pin_packed_map_grid_rows_minus1 = {};
    bool pin_lod_enabled_flag = false;
    uint8_t pin_lod_level_count_minus2 = 0;
    std::vector<uint8_t> pin_region_lod_mask = {};
    std::vector<uint8_t> pin_region_packed_map_index = {};
    std::vector<uint8_t> pin_region_tile_id = {};
    std::vector<uint8_t> pin_region_type_id_minus2 = {};
    std::vector<uint16_t> pin_region_top_left_x = {};
    std::vector<uint16_t> pin_region_top_left_y = {};
    std::vector<uint16_t> pin_region_width_minus1 = {};
    std::vector<uint16_t> pin_region_height_minus1 = {};
    std::vector<uint16_t> pin_region_unpack_top_left_x = {};
    std::vector<uint16_t> pin_region_unpack_top_left_y = {};
    std::vector<bool> pin_region_rotation_flag = {};
    std::vector<uint8_t> pin_region_map_index = {};
    std::vector<bool> pin_region_auxiliary_data_flag = {};
    std::vector<uint8_t> pin_region_attr_index = {};
    std::vector<uint8_t> pin_region_attr_partition_index = {};
};

struct Vps {
    // Virtual destructor: the encoder derives from this structure and deletes the derived object through a pointer to this base.
    Vps() = default;
    Vps(const Vps&) = default;
    Vps(Vps&&) = default;
    Vps& operator=(const Vps&) = default;
    Vps& operator=(Vps&&) = default;
    virtual ~Vps() = default;

    size_t gofId = 0;
    size_t vps_length_bytes_ = 0;
    uint8_t codec_group_ = 0;
    profile_tier_level ptl_;
    uint8_t vps_v3c_parameter_set_id = 0;
    uint8_t vps_atlas_count_minus1 = 0;
    std::vector<uint8_t> vps_atlas_id;
    std::vector<size_t> vps_frame_width;
    std::vector<size_t> vps_frame_height;
    std::vector<uint8_t> vps_map_count_minus1;
    std::vector<bool> vps_multiple_map_streams_present_flag;
    std::vector<std::vector<bool>> vps_map_absolute_coding_enabled_flag;
    std::vector<std::vector<uint16_t>> vps_map_predictor_index_diff;
    std::vector<bool> vps_auxiliary_video_present_flag;
    std::vector<bool> vps_occupancy_video_present_flag;
    std::vector<bool> vps_geometry_video_present_flag;
    std::vector<bool> vps_attribute_video_present_flag;
    std::vector<occupancy_information> occupancy_info_;
    std::vector<geometry_information> geometry_info_;
    std::vector<attribute_information> attribute_info_;
    std::vector<packing_information> packing_info_;
    bool vps_extension_present_flag = false;
    uint8_t vps_extension_count = 0;
    bool vps_temporal_packing_enabled_flag = false;
    uint8_t vps_temporal_packing_mode = 0;
    bool vps_multiple_packed_maps_enabled_flag = false;
    uint32_t vps_implicit_packing_mode = 0;
    // TODO: support other extension types
    const VPS_EXT vps_extension_type = VPS_EXT_PACKED_2;
    const uint8_t vps_packed_ext_version_ = 2; // TODO: set based on vps_extension_type
};

}  // namespace uvgv3cbitstream
