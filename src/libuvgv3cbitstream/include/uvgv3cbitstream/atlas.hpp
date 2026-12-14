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

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>
#include <array>

#include "const_defs.h"

namespace uvgv3cbitstream {

struct ref_list_struct {
    uint8_t num_ref_entries = 0;
    std::vector<bool> st_ref_atlas_frame_flag = {};
    std::vector<uint8_t> abs_delta_afoc_st = {};
    std::vector<bool> straf_entry_sign_flag = {};
    std::vector<uint8_t> afoc_lsb_lt = {};
};
struct atlas_tile_header {
    bool ath_no_output_of_prior_atlas_frames_flag = false;
    uint16_t ath_atlas_frame_parameter_set_id = 0;
    uint16_t ath_atlas_adaptation_parameter_set_id = 0;
    uint16_t ath_id = 0;
    ATH ath_type = ATH::I_TILE;
    bool ath_atlas_output_flag = false;
    size_t ath_atlas_frm_order_cnt_lsb = 0;
    bool ath_ref_atlas_frame_list_asps_flag = false;
    ref_list_struct refs;
    uint8_t ath_ref_atlas_frame_list_idx = 0;
    std::vector<bool> ath_additional_afoc_lsb_present_flag = {0};
    std::vector<uint8_t> ath_additional_afoc_lsb_val = {0};
    uint8_t ath_pos_min_d_quantizer = 0;
    uint8_t ath_pos_delta_max_d_quantizer = 0;
    uint8_t ath_patch_size_x_info_quantizer = 0;
    uint8_t ath_patch_size_y_info_quantizer = 0;
    uint8_t ath_raw_3d_offset_axis_bit_count_minus1 = 0;
    bool ath_num_ref_idx_active_override_flag = false;
    uint8_t ath_num_ref_idx_active_minus1 = 0;
};
struct plr_data {};
struct patch_data_unit {
    size_t pdu_2d_pos_x = 0;
    size_t pdu_2d_pos_y = 0;
    uint64_t pdu_2d_size_x_minus1 = 0;
    uint64_t pdu_2d_size_y_minus1 = 0;
    size_t pdu_3d_offset_u = 0;
    size_t pdu_3d_offset_v = 0;
    size_t pdu_3d_offset_d = 0;
    size_t pdu_3d_range_d = 0;
    size_t pdu_projection_id = 0;
    size_t pdu_orientation_index = 0;
    bool pdu_lod_enabled_flag = false;
    uint8_t pdu_lod_scale_x_minus1 = 0;
    uint8_t pdu_lod_scale_y_idc = 1;
    plr_data plr_data_;
};
struct inter_patch_data_unit {
    size_t ipdu_ref_index = 0;
    int64_t ipdu_patch_index = 0;
    int64_t ipdu_2d_pos_x = 0;
    int64_t ipdu_2d_pos_y = 0;
    int64_t ipdu_2d_delta_size_x = 0;
    int64_t ipdu_2d_delta_size_y = 0;
    int64_t ipdu_3d_offset_u = 0;
    int64_t ipdu_3d_offset_v = 0;
    int64_t ipdu_3d_offset_d = 0;
    int64_t ipdu_3d_range_d = 0;
};
struct merge_patch_data_unit {};
struct skip_patch_data_unit {};
struct raw_patch_data_unit {
    bool rpdu_patch_in_auxiliary_video_flag = false;
    size_t rpdu_2d_pos_x = 0;
    size_t rpdu_2d_pos_y = 0;
    size_t rpdu_2d_size_x_minus1 = 0;
    size_t rpdu_2d_size_y_minus1 = 0;

    size_t rpdu_3d_offset_u = 0;
    size_t rpdu_3d_offset_v = 0;
    size_t rpdu_3d_offset_d = 0;

    size_t rpdu_points_minus1 = 0;
    // rdpu_vpcc_gs_extension
    uint8_t rpdu_sh_bitdepth_delta = 0;
};
struct eom_patch_data_unit {};
struct patch_information_data {
    APM atdu_patch_mode = APM::I_END;
    patch_data_unit patch_data_unit_;
    inter_patch_data_unit inter_patch_data_unit_;
    merge_patch_data_unit merge_patch_data_unit_;
    skip_patch_data_unit skip_patch_data_unit_;
    raw_patch_data_unit raw_patch_data_unit_;
    eom_patch_data_unit eom_patch_data_unit_;
};
struct atlas_tile_data_unit {
    std::vector<patch_information_data> patch_information_data_;
};
struct atlas_tile_layer_rbsp {
    atlas_tile_header ath_;
    atlas_tile_data_unit atdu_;
    NAL nal_unit_type_ = NAL_IDR_N_LP;  // NAL unit type of the atlas tile layer
};
struct atlas_frame_tile_information {
    bool afti_single_tile_in_atlas_frame_flag = false;
    bool afti_uniform_partition_spacing_flag = false;
    uint32_t afti_partition_cols_width_minus1 = 0;
    uint32_t afti_partition_rows_height_minus1 = 0;
    uint32_t afti_num_partition_columns_minus1 = 0;
    uint32_t afti_num_partition_rows_minus1 = 0;
    std::vector<uint32_t> afti_partition_column_width_minus1 = {};
    std::vector<uint32_t> afti_partition_row_height_minus1 = {};
    bool afti_single_partition_per_tile_flag = false;
    uint32_t afti_num_tiles_in_atlas_frame_minus1 = 0;
    std::vector<uint32_t> afti_top_left_partition_idx;
    std::vector<uint32_t> afti_bottom_right_partition_column_offset;
    std::vector<uint32_t> afti_bottom_right_partition_row_offset;
    uint32_t afti_auxiliary_video_tile_row_width_minus1 = 0;
    std::vector<uint32_t> afti_auxiliary_video_tile_row_height;
    bool afti_signalled_tile_id_flag = false;
    uint32_t afti_signalled_tile_id_length_minus1 = 0;
    std::vector<uint32_t> afti_tile_id;
};
struct atlas_frame_parameter_set {
    uint8_t afps_atlas_frame_parameter_set_id = 0;
    uint8_t afps_atlas_sequence_parameter_set_id = 0;
    atlas_frame_tile_information afti;
    bool afps_output_flag_present_flag = false;
    uint8_t afps_num_ref_idx_default_active_minus1 = 0;
    uint8_t afps_additional_lt_afoc_lsb_len = 0;
    bool afps_lod_mode_enabled_flag = false;
    bool afps_raw_3d_offset_bit_count_explicit_mode_flag = false;
    bool afps_extension_present_flag = false;
    bool afps_miv_extension_present_flag = false;
    bool afps_vdmc_extension_present_flag = false;
    uint8_t afps_extension_6bits = 0;
    bool afps_extension_data_flag = false;
};
struct atlas_sequence_parameter_set {
    uint8_t asps_atlas_sequence_parameter_set_id = 0;
    uint16_t asps_frame_width = 0;
    uint16_t asps_frame_height = 0;
    uint8_t asps_geometry_3d_bit_depth_minus1 = 0;
    uint8_t asps_geometry_2d_bit_depth_minus1 = 0;
    uint8_t asps_log2_max_atlas_frame_order_cnt_lsb_minus4 = 4;
    uint8_t asps_max_dec_atlas_frame_buffering_minus1 = 0;
    bool asps_long_term_ref_atlas_frames_flag = false;
    uint8_t asps_num_ref_atlas_frame_lists_in_asps = 0;

    std::vector<ref_list_struct> ref_lists;

    bool asps_use_eight_orientations_flag = false;
    bool asps_extended_projection_enabled_flag = false;
    size_t asps_max_number_projections_minus1 = 5;
    bool asps_normal_axis_limits_quantization_enabled_flag = true;
    bool asps_normal_axis_max_delta_value_enabled_flag = false;
    bool asps_patch_precedence_order_flag = false;
    uint8_t asps_log2_patch_packing_block_size = 0;
    bool asps_patch_size_quantizer_present_flag = false;
    uint8_t asps_map_count_minus1 = 0;
    bool asps_pixel_deinterleaving_enabled_flag = false;
    std::vector<bool> asps_map_pixel_deinterleaving_flag = {};
    bool asps_raw_patch_enabled_flag = false;
    bool asps_eom_patch_enabled_flag = false;
    uint8_t asps_eom_fix_bit_count_minus1 = 0;
    bool asps_auxiliary_video_enabled_flag = false;
    bool asps_plr_enabled_flag = false;
    bool asps_vui_parameters_present_flag = false;
    bool asps_extension_present_flag = false;
    bool asps_vpcc_extension_present_flag = false;
    bool asps_miv_extension_present_flag = false;
    bool asps_miv_2_extension_present_flag = false;
    bool asps_vdmc_extension_present_flag = false;
    uint8_t asps_extension_4bits = 0;

    bool asps_vpcc_remove_duplicate_point_enabled_flag;
    uint16_t asps_vpcc_surface_thickness_minus1;
};

struct atlas_adaptation_parameter_set {
    uint8_t aaps_atlas_adaptation_parameter_set_id = 0;
    bool aaps_extension_present_flag = false;
    bool aaps_vpcc_extension_present_flag = false;
    bool aaps_vpcc_gs_extension_present_flag = false;
    uint8_t aaps_extension_6bits = 0;
    bool aaps_extension_data_flag = false;
    // aaps_vpcc_extension
    // aaps_vpcc_gs_extension
    bool aaps_vpcc_gs_dequantization_present_flag = false;
    bool aaps_vpcc_gs_adaptive_quantization_enable_flag = false;
    bool aaps_vpcc_gs_sh_mapping_present_flag = false;
    bool aaps_vpcc_gs_sh_prediction_enable_flag = false;
    bool aaps_vpcc_gs_sh_transform_present_flag = false;
    bool aaps_vpcc_gs_scale_transform_present_flag = false;
    bool aaps_vpcc_gs_geometry_prediction_present_flag = false;
    uint8_t aaps_vpcc_gs_data_arrangement_method = 0;
    bool aaps_vpcc_gs_linear_opacity_flag = false;
    uint8_t aaps_vpcc_gs_reserved_zero_8bits = 0;
    uint8_t aaps_vpcc_gs_sh_bands_count = 0;
    std::vector<uint8_t> aaps_vpcc_gs_sh_num_chan = {};
    // gs_dequantization
    uint8_t gsd_dequantization_method_type = 0;
    std::array<float, 3> gsd_geo_min_position = {0.0f, 0.0f, 0.0f};
    std::array<float, 3> gsd_geo_max_position = {0.0f, 0.0f, 0.0f};
    bool gsd_rotation_present_flag = false;
    bool gsd_rotation_same_min_max_flag = false;
    bool gsd_rot_quaternion_representation_type_flag = false;
    std::array<float, 4> gsd_min_rotation = {0.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, 4> gsd_max_rotation = {0.0f, 0.0f, 0.0f, 0.0f};
    bool gsd_scale_present_flag = false;
    bool gsd_scale_multiple_regions_enable_flag = false;
    bool gsd_scale_same_num_quant_regions_flag = false;
    bool gsd_scale_same_quant_region_transition_point_flag = false;
    bool gsd_scale_same_region_step_size_flag = false;
    bool gsd_scale_same_min_max_flag = false;
    std::array<uint8_t, 3> gsd_scale_num_quant_regions_minus1 = {0, 0, 0};
    std::vector<std::vector<uint32_t>> gsd_scale_quant_region_transition_point_delta = {};
    std::vector<std::vector<float>> gsd_scale_region_step_size = {};
    std::array<float, 3> gsd_min_scale = {0.0f, 0.0f, 0.0f};
    std::array<float, 3> gsd_max_scale = {0.0f, 0.0f, 0.0f};
    bool gsd_opacity_present_flag = false;
    bool gsd_opacity_multiple_regions_enable_flag = false;
    uint8_t gsd_opacity_num_quant_regions_minus1 = 0;
    std::vector<uint32_t> gsd_opacity_quant_region_transition_point_delta = {};
    std::vector<float> gsd_opacity_region_step_size = {};
    float gsd_min_opacity = 0.0f;
    float gsd_max_opacity = 0.0f;
    bool gsd_sh_present_flag = false;
    bool gsd_sh_multiple_regions_enable_flag = false;
    bool gsd_sh_same_num_quant_regions_flag = false;
    bool gsd_sh_same_quant_region_transition_point_flag = false;
    bool gsd_sh_same_region_step_size_flag = false;
    bool gsd_sh_same_min_max_flag = false;
    std::vector<std::vector<float>> gsd_min_sh = {};
    std::vector<std::vector<float>> gsd_max_sh = {};
    std::vector<std::vector<uint8_t>> gsd_sh_num_quant_regions_minus1 = {};
    std::vector<std::vector<std::vector<uint32_t>>> gsd_sh_quant_region_transition_point_delta = {};
    std::vector<std::vector<std::vector<float>>> gsd_sh_region_step_size = {};
    // gs_sh_mapping
    bool gshm_sh_explicit_mapping_flag = false;  // 0: interleaved order (3 components of coefficient 0, then of coefficient 1, ...)
    uint8_t gshm_total_coded_components_minus1 = 0;
    std::vector<uint8_t> gshm_sh_mapping_table = {};
    // gs_sh_transform
    uint8_t gsht_tr_row_num_groups = 0;
    bool gsht_dimension_reduction_enable_flag = false;
    std::vector<uint8_t> gsht_num_retained_components_minus1 = {};  // per group, used when gsht_dimension_reduction_enable_flag
    std::vector<uint8_t> gsht_tr_row_size_minus1 = {};
    std::vector<std::vector<uint8_t>> gsht_tr_row_group_idx = {};
    std::vector<bool> gsht_klt_flag = {};
    std::vector<std::vector<std::vector<float>>> gsht_klt = {};
    std::vector<std::vector<float>> gsht_klt_std_dev = {};
    std::vector<std::vector<float>> gsht_klt_mean = {};
    std::vector<uint8_t> gsht_tr_row_type = {};
    std::vector<uint8_t> gsht_tr_col_type = {};
    // gs_scale_transform
    bool gsst_scale_same_scaling_flag = true;
    bool gsst_scale_same_power_transform_flag = true;
    std::array<float, 3> gsst_scale_scaling = {1.0f, 1.0f, 1.0f};
    std::array<float, 3> gsst_scale_power = {5.0f, 5.0f, 5.0f};
    // gs_geometry_prediction
    bool gsgp_enable_flag = false;
    uint32_t gsgp_segment_size_minus1 = 0;
};

struct AtlasContext {
    // Virtual destructor: the encoder derives from this structure and deletes the derived object through a pointer to this base.
    AtlasContext() = default;
    AtlasContext(const AtlasContext&) = default;
    AtlasContext(AtlasContext&&) = default;
    AtlasContext& operator=(const AtlasContext&) = default;
    AtlasContext& operator=(AtlasContext&&) = default;
    virtual ~AtlasContext() = default;

    atlas_sequence_parameter_set asps_;
    atlas_frame_parameter_set afps_;
    std::vector<atlas_adaptation_parameter_set> aaps_;
    bool aaps_present_flag_ = false;
    std::vector<atlas_tile_layer_rbsp> atlas_data_;
    size_t gof_id_ = 0;
    size_t atlas_sub_size_ = 0;
    std::vector<size_t> ad_nal_sizes_ = {};
    size_t ad_nal_precision_ = 0;
};

}  // namespace uvgv3cbitstream
