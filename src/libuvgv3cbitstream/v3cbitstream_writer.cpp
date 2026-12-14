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

#include "atlas.hpp"
#include "const_defs.h"
#include "v3cbitstream.hpp"

#include <algorithm>
#include <atomic>
#include <cassert>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <new>
#include <sstream>
#include <stdexcept>
#include <string>
namespace uvgv3cbitstream {

namespace {

std::atomic<AtlasInformationLogger> g_atlas_information_logger{nullptr};

inline void export_atlas_information(size_t gofId, const std::string& logLine) {
    if (const auto logger = g_atlas_information_logger.load()) {
        logger(gofId, logLine);
    }
}

void writeU(bitstream_t* const stream, const uint32_t data, uint8_t bits, const std::string& name, size_t gofId) {
    uvg_bitstream_put(stream, data, bits);
    std::ostringstream oss;
    oss << std::left << std::setw(50) << name << " u(" << static_cast<uint32_t>(bits) << ") : " << data;
    export_atlas_information(gofId, oss.str());
}

void writeUE(bitstream_t* const stream, const uint32_t data, const std::string& name, size_t gofId) {
    uvg_bitstream_put_ue(stream, data);
    std::ostringstream oss;
    oss << std::left << std::setw(50) << name << " ue(v): " << data;
    export_atlas_information(gofId, oss.str());
}

void writeSE(bitstream_t* const stream, const int64_t data, const std::string& name, size_t gofId) {
    uvg_bitstream_put_se(stream, data);
    std::ostringstream oss;
    oss << std::left << std::setw(50) << name << " se(v): " << data;
    export_atlas_information(gofId, oss.str());
}

void writeFL(bitstream_t* const stream, const float data, uint8_t bits, const std::string& name, size_t gofId) {
    uint32_t code = 0;
    float temp = data;
    memcpy( &code, &temp, sizeof( float ) );
    uvg_bitstream_put(stream, code, bits);
    std::ostringstream oss;
    oss << std::left << std::setw(50) << name << " fl(" << static_cast<uint32_t>(bits) << ") : " << temp;
    export_atlas_information(gofId, oss.str());
}




inline void put_u(bitstream_t* stream, uint32_t data, uint8_t bits) { uvg_bitstream_put(stream, data, bits); }
inline void put_ue(bitstream_t* stream, uint32_t data) { uvg_bitstream_put_ue(stream, data); }
inline void put_u(bitstream_t* stream, uint32_t data, uint8_t bits, const std::string& name, size_t gofId) { writeU(stream, data, bits, name, gofId); }
inline void put_ue(bitstream_t* stream, uint32_t data, const std::string& name, size_t gofId) { writeUE(stream, data, name, gofId); }
inline void put_fl(bitstream_t* stream, float data, uint8_t bits, const std::string& name, size_t gofId) { writeFL(stream, data, bits, name, gofId); }
inline void put_se(bitstream_t* stream, int64_t data, const std::string& name, size_t gofId) { writeSE(stream, data, name, gofId); }


// rbsp_trailing_bits( ): rbsp_stop_one_bit, then rbsp_alignment_zero_bit until byte aligned.
void rbsp_trailing_bits(bitstream_t* const stream, size_t gofId) {
    put_u(stream, 1, 1, "rbsp_stop_one_bit", gofId);
    if ((stream->cur_bit & 7U) != 0) {
        put_u(stream, 0, 8 - (stream->cur_bit & 7U), "rbsp_alignment_zero_bit", gofId);
    }
}

// byte_alignment( ): same bits as rbsp_trailing_bits( ), always at least the one bit.
void byte_alignment(bitstream_t* const stream, size_t gofId) {
    put_u(stream, 1, 1, "alignment_bit_equal_to_one", gofId);
    if ((stream->cur_bit & 7U) != 0) {
        put_u(stream, 0, 8 - (stream->cur_bit & 7U), "alignment_bit_equal_to_zero", gofId);
    }
}
}  // namespace

void write_nal_hdr(bitstream_t* stream, uint8_t nal_unit_type, uint8_t nal_layer_id, uint8_t nal_temporal_id_plus1) {
    put_u(stream, 0, 1, "nal_forbidden_zero_bit", 0);
    put_u(stream, nal_unit_type, 6, "nal_unit_type", 0);
    put_u(stream, nal_layer_id, 6, "nal_layer_id", 0);
    put_u(stream, nal_temporal_id_plus1, 3, "nal_temporal_id_plus1", 0);
}

void write_atlas_seq_parameter_set(bitstream_t* stream, const AtlasContext& atlas) {
    const auto& asps = atlas.asps_;
    const size_t gofId = atlas.gof_id_;
    put_ue(stream, asps.asps_atlas_sequence_parameter_set_id, "asps_atlas_sequence_parameter_set_id", gofId);
    put_ue(stream, asps.asps_frame_width, "asps_frame_width", gofId);
    put_ue(stream, asps.asps_frame_height, "asps_frame_height", gofId);
    put_u(stream, static_cast<uint8_t>(asps.asps_geometry_3d_bit_depth_minus1), 5, "asps_geometry_3d_bit_depth_minus1", gofId);
    put_u(stream, static_cast<uint8_t>(asps.asps_geometry_2d_bit_depth_minus1), 5, "asps_geometry_2d_bit_depth_minus1", gofId);
    put_ue(stream, static_cast<uint8_t>(asps.asps_log2_max_atlas_frame_order_cnt_lsb_minus4), "asps_log2_max_atlas_frame_order_cnt_lsb_minus4", gofId);
    put_ue(stream, asps.asps_max_dec_atlas_frame_buffering_minus1, "asps_max_dec_atlas_frame_buffering_minus1", gofId);
    put_u(stream, asps.asps_long_term_ref_atlas_frames_flag, 1, "asps_long_term_ref_atlas_frames_flag", gofId);
    put_ue(stream, asps.asps_num_ref_atlas_frame_lists_in_asps, "asps_num_ref_atlas_frame_lists_in_asps", gofId);
    for (size_t i = 0; i < asps.asps_num_ref_atlas_frame_lists_in_asps; i++) {
        const ref_list_struct& ref = asps.ref_lists.at(i);
        put_ue(stream, ref.num_ref_entries, "num_ref_entries", gofId);
        for (size_t j = 0; j < ref.num_ref_entries; ++j) {
            if (asps.asps_long_term_ref_atlas_frames_flag) {
                put_u(stream, ref.st_ref_atlas_frame_flag.at(j), 1, "st_ref_atlas_frame_flag", gofId);
            }
            if (ref.st_ref_atlas_frame_flag.at(j)) {
                put_ue(stream, ref.abs_delta_afoc_st.at(j), "abs_delta_afoc_st", gofId);
                if (ref.abs_delta_afoc_st.at(j) > 0) {
                    put_u(stream, static_cast<uint32_t>(ref.straf_entry_sign_flag.at(j)), 1, "straf_entry_sign_flag", gofId);
                }
            }
        }
    }
    put_u(stream, asps.asps_use_eight_orientations_flag, 1, "asps_use_eight_orientations_flag", gofId);
    put_u(stream, asps.asps_extended_projection_enabled_flag, 1, "asps_extended_projection_enabled_flag", gofId);
    if (asps.asps_extended_projection_enabled_flag) {
        put_ue(stream, static_cast<uint32_t>(asps.asps_max_number_projections_minus1), "asps_max_number_projections_minus1", gofId);
    }
    put_u(stream, asps.asps_normal_axis_limits_quantization_enabled_flag, 1, "asps_normal_axis_limits_quantization_enabled_flag", gofId);
    put_u(stream, asps.asps_normal_axis_max_delta_value_enabled_flag, 1, "asps_normal_axis_max_delta_value_enabled_flag", gofId);
    put_u(stream, asps.asps_patch_precedence_order_flag, 1, "asps_patch_precedence_order_flag", gofId);
    put_u(stream, asps.asps_log2_patch_packing_block_size, 3, "asps_log2_patch_packing_block_size", gofId);
    put_u(stream, asps.asps_patch_size_quantizer_present_flag, 1, "asps_patch_size_quantizer_present_flag", gofId);
    put_u(stream, asps.asps_map_count_minus1, 4, "asps_map_count_minus1", gofId);
    put_u(stream, asps.asps_pixel_deinterleaving_enabled_flag, 1, "asps_pixel_deinterleaving_enabled_flag", gofId);
    if (asps.asps_pixel_deinterleaving_enabled_flag) {
        for (size_t j = 0; j <= asps.asps_map_count_minus1; ++j) {
            put_u(stream, static_cast<uint32_t>(asps.asps_map_pixel_deinterleaving_flag.at(j)), 1, "asps_map_pixel_deinterleaving_flag", gofId);
        }
    }
    put_u(stream, asps.asps_raw_patch_enabled_flag, 1, "asps_raw_patch_enabled_flag", gofId);
    put_u(stream, asps.asps_eom_patch_enabled_flag, 1, "asps_eom_patch_enabled_flag", gofId);
    if (asps.asps_eom_patch_enabled_flag && asps.asps_map_count_minus1 == 0) {
        put_u(stream, asps.asps_eom_fix_bit_count_minus1, 4, "asps_eom_fix_bit_count_minus1", gofId);
    }
    if (asps.asps_raw_patch_enabled_flag || asps.asps_eom_patch_enabled_flag) {
        put_u(stream, asps.asps_auxiliary_video_enabled_flag, 1, "asps_auxiliary_video_enabled_flag", gofId);
    }
    put_u(stream, asps.asps_plr_enabled_flag, 1, "asps_plr_enabled_flag", gofId);
    put_u(stream, asps.asps_vui_parameters_present_flag, 1, "asps_vui_parameters_present_flag", gofId);
    put_u(stream, asps.asps_extension_present_flag, 1, "asps_extension_present_flag", gofId);
    if (asps.asps_extension_present_flag) {
        put_u(stream, asps.asps_vpcc_extension_present_flag, 1, "asps_vpcc_extension_present_flag", gofId);
        put_u(stream, asps.asps_miv_extension_present_flag, 1, "asps_miv_extension_present_flag", gofId);
        put_u(stream, asps.asps_miv_2_extension_present_flag, 1, "asps_miv_2_extension_present_flag", gofId);
        put_u(stream, asps.asps_vdmc_extension_present_flag, 1, "asps_vdmc_extension_present_flag", gofId);
        put_u(stream, asps.asps_extension_4bits, 4, "asps_extension_4bits", gofId);
    }
    if (asps.asps_vpcc_extension_present_flag) {
        put_u(stream, asps.asps_vpcc_remove_duplicate_point_enabled_flag, 1, "asps_vpcc_remove_duplicate_point_enabled_flag", gofId);
        if (asps.asps_pixel_deinterleaving_enabled_flag || asps.asps_plr_enabled_flag) {
            put_ue(stream, asps.asps_vpcc_surface_thickness_minus1, "asps_vpcc_surface_thickness_minus1", gofId);
        }
    }
    rbsp_trailing_bits(stream, gofId);
}

void write_atlas_frame_parameter_set(bitstream_t* stream, const AtlasContext& atlas) {
    const auto& afps = atlas.afps_;
    const size_t gofId = atlas.gof_id_;
    put_ue(stream, afps.afps_atlas_frame_parameter_set_id, "afps_atlas_frame_parameter_set_id", gofId);
    put_ue(stream, afps.afps_atlas_sequence_parameter_set_id, "afps_atlas_sequence_parameter_set_id", gofId);
    put_u(stream, afps.afti.afti_single_tile_in_atlas_frame_flag, 1, "afti_single_tile_in_atlas_frame_flag", gofId);
    put_u(stream, afps.afti.afti_signalled_tile_id_flag, 1, "afti_signalled_tile_id_flag", gofId);
    put_u(stream, afps.afps_output_flag_present_flag, 1, "afps_output_flag_present_flag", gofId);
    put_ue(stream, afps.afps_num_ref_idx_default_active_minus1, "afps_num_ref_idx_default_active_minus1", gofId);
    put_ue(stream, afps.afps_additional_lt_afoc_lsb_len, "afps_additional_lt_afoc_lsb_len", gofId);
    put_u(stream, afps.afps_lod_mode_enabled_flag, 1, "afps_lod_mode_enabled_flag", gofId);
    put_u(stream, afps.afps_raw_3d_offset_bit_count_explicit_mode_flag, 1, "afps_raw_3d_offset_bit_count_explicit_mode_flag", gofId);
    put_u(stream, afps.afps_extension_present_flag, 1, "afps_extension_present_flag", gofId);
    put_u(stream, afps.afps_miv_extension_present_flag, 1, "afps_miv_extension_present_flag", gofId);
    put_u(stream, afps.afps_vdmc_extension_present_flag, 1, "afps_vdmc_extension_present_flag", gofId);
    put_u(stream, afps.afps_extension_6bits, 6, "afps_extension_6bits", gofId);
    rbsp_trailing_bits(stream, gofId);
}

void write_atlas_adaptation_parameter_set(bitstream_t* stream, const atlas_adaptation_parameter_set& aaps, size_t gofId) {
    put_ue(stream, aaps.aaps_atlas_adaptation_parameter_set_id, "aaps_atlas_adaptation_parameter_set_id", gofId);
    put_u(stream, aaps.aaps_extension_present_flag, 1, "aaps_extension_present_flag", gofId);
    if (aaps.aaps_extension_present_flag) {
        put_u(stream, aaps.aaps_vpcc_extension_present_flag, 1, "aaps_vpcc_extension_present_flag", gofId);
        put_u(stream, aaps.aaps_vpcc_gs_extension_present_flag, 1, "aaps_vpcc_gs_extension_present_flag", gofId);
        put_u(stream, aaps.aaps_extension_6bits, 6, "aaps_extension_6bits", gofId);
    }
    if (aaps.aaps_vpcc_extension_present_flag) {
        throw std::runtime_error("Atlas adaptation parameter set VPCC extension is not supported in atlas serialization");
    }
    if (aaps.aaps_vpcc_gs_extension_present_flag) {
        put_ue(stream, aaps.aaps_vpcc_gs_sh_bands_count, "aaps_vpcc_gs_sh_bands_count", gofId);
        for (size_t i = 0; i < aaps.aaps_vpcc_gs_sh_bands_count; ++i) {
            put_ue(stream, aaps.aaps_vpcc_gs_sh_num_chan.at(i), "aaps_vpcc_gs_sh_num_chan", gofId);
        }
        size_t num_sh_comps = 0;
        for (size_t i = 0; i < aaps.aaps_vpcc_gs_sh_bands_count; ++i) {
            num_sh_comps += aaps.aaps_vpcc_gs_sh_num_chan.at(i);
        }
        size_t num_sh_coeffs = (num_sh_comps / 3);
        put_u(stream, aaps.aaps_vpcc_gs_dequantization_present_flag, 1, "aaps_vpcc_gs_dequantization_present_flag", gofId);
        put_u(stream, aaps.aaps_vpcc_gs_adaptive_quantization_enable_flag, 1, "aaps_vpcc_gs_adaptive_quantization_enable_flag", gofId);
        put_u(stream, aaps.aaps_vpcc_gs_sh_mapping_present_flag, 1, "aaps_vpcc_gs_sh_mapping_present_flag", gofId);
        put_u(stream, aaps.aaps_vpcc_gs_sh_prediction_enable_flag, 1, "aaps_vpcc_gs_sh_prediction_enable_flag", gofId);
        put_u(stream, aaps.aaps_vpcc_gs_sh_transform_present_flag, 1, "aaps_vpcc_gs_sh_transform_present_flag", gofId);
        put_u(stream, aaps.aaps_vpcc_gs_scale_transform_present_flag, 1, "aaps_vpcc_gs_scale_transform_present_flag", gofId);
        put_u(stream, aaps.aaps_vpcc_gs_geometry_prediction_present_flag, 1, "aaps_vpcc_gs_geometry_prediction_present_flag", gofId);
        put_ue(stream, aaps.aaps_vpcc_gs_data_arrangement_method, "aaps_vpcc_gs_data_arrangement_method", gofId);
        put_u(stream, aaps.aaps_vpcc_gs_linear_opacity_flag, 1, "aaps_vpcc_gs_linear_opacity_flag", gofId);
        put_u(stream, aaps.aaps_vpcc_gs_reserved_zero_8bits, 8, "aaps_vpcc_gs_reserved_zero_8bits", gofId);

        if (aaps.aaps_vpcc_gs_dequantization_present_flag) {
        // gs_dequantization() {
            put_ue(stream, aaps.gsd_dequantization_method_type, "gsd_dequantization_method_type", gofId);
            if (aaps.gsd_dequantization_method_type == 0) {
                for (size_t i = 0; i < 3; ++i) {
                    put_fl(stream, aaps.gsd_geo_min_position.at(i), 32, "gsd_geo_min_position", gofId);
                    put_fl(stream, aaps.gsd_geo_max_position.at(i), 32, "gsd_geo_max_position", gofId);
                }
                put_u(stream, aaps.gsd_rotation_present_flag, 1, "gsd_rotation_present_flag", gofId);
                if (aaps.gsd_rotation_present_flag) {
                    put_u(stream, aaps.gsd_rotation_same_min_max_flag, 1, "gsd_rotation_same_min_max_flag", gofId);
                    put_u(stream, aaps.gsd_rot_quaternion_representation_type_flag, 1, "gsd_rot_quaternion_representation_type_flag", gofId);
                    const size_t gsd_rotation_dim = aaps.gsd_rot_quaternion_representation_type_flag ? 4 : 3;
                    for (size_t i = 0; i < gsd_rotation_dim; ++i) {
                        if(!aaps.gsd_rotation_same_min_max_flag || i==0) {
                            put_fl(stream, aaps.gsd_min_rotation.at(i), 32, "gsd_min_rotation", gofId);
                            put_fl(stream, aaps.gsd_max_rotation.at(i), 32, "gsd_max_rotation", gofId);
                        }
                        else {
                            //aaps.gsd_min_rotation.at(i) = aaps.gsd_min_rotation.at(0);
                            //aaps.gsd_max_rotation.at(i) = aaps.gsd_max_rotation.at(0);
                        }
                    }
                }
                put_u(stream, aaps.gsd_scale_present_flag, 1, "gsd_scale_present_flag", gofId);
                if (aaps.gsd_scale_present_flag) {
                    put_u(stream, aaps.gsd_scale_multiple_regions_enable_flag, 1, "gsd_scale_multiple_regions_enable_flag", gofId);
                    if (aaps.gsd_scale_multiple_regions_enable_flag) {
                        put_u(stream, aaps.gsd_scale_same_num_quant_regions_flag, 1, "gsd_scale_same_num_quant_regions_flag", gofId);
                        if (aaps.gsd_scale_same_num_quant_regions_flag) {
                            put_u(stream, aaps.gsd_scale_same_quant_region_transition_point_flag, 1, "gsd_scale_same_quant_region_transition_point_flag", gofId);
                            put_u(stream, aaps.gsd_scale_same_region_step_size_flag, 1, "gsd_scale_same_region_step_size_flag", gofId);
                        }
                    }
                    put_u(stream, aaps.gsd_scale_same_min_max_flag, 1, "gsd_scale_same_min_max_flag", gofId);
                    for (size_t i = 0; i < 3; ++i) {
                        if (!aaps.gsd_scale_same_min_max_flag || i == 0) {
                            put_fl(stream, aaps.gsd_min_scale.at(i), 32, "gsd_min_scale", gofId);
                            put_fl(stream, aaps.gsd_max_scale.at(i), 32, "gsd_max_scale", gofId);
                        } else {
                            //aaps.gsd_min_scale.at(i) = aaps.gsd_min_scale.at(0);
                            //aaps.gsd_max_scale.at(i) = aaps.gsd_max_scale.at(0);
                        }
                        if (aaps.gsd_scale_multiple_regions_enable_flag) {
                            if (i == 0 || !aaps.gsd_scale_same_num_quant_regions_flag) {
                                put_ue(stream, static_cast<uint32_t>(aaps.gsd_scale_num_quant_regions_minus1.at(i)), "gsd_scale_num_quant_regions_minus1", gofId);
                            } else {
                                //aaps.gsd_scale_num_quant_regions_minus1.at(i) = aaps.gsd_scale_num_quant_regions_minus1.at(0);
                            }
                            if (aaps.gsd_scale_num_quant_regions_minus1.at(i)) {
                                if (i == 0 || !aaps.gsd_scale_same_quant_region_transition_point_flag) {
                                    for (size_t j = 0; j < aaps.gsd_scale_num_quant_regions_minus1.at(i); ++j) {
                                        put_ue(stream, static_cast<uint32_t>(aaps.gsd_scale_quant_region_transition_point_delta.at(i).at(j)), "gsd_scale_quant_region_transition_point_delta", gofId);
                                    }
                                } else {
                                    for (size_t j = 0; j < aaps.gsd_scale_num_quant_regions_minus1.at(i); ++j) {
                                        //aaps.gsd_scale_quant_region_transition_point_delta.at(i).at(j) = aaps.gsd_scale_quant_region_transition_point_delta.at(0).at(j);
                                    }
                                }
                                // The step size of the last region is not signalled: the decoder derives it from gsd_max_scale.
                                if (i == 0 || !aaps.gsd_scale_same_region_step_size_flag) {
                                    for (size_t j = 0; j < aaps.gsd_scale_num_quant_regions_minus1.at(i); ++j) {
                                        put_fl(stream, aaps.gsd_scale_region_step_size.at(i).at(j), 32, "gsd_scale_region_step_size", gofId);
                                    }
                                } else {
                                    for (size_t j = 0; j < aaps.gsd_scale_num_quant_regions_minus1.at(i); ++j) {
                                        //aaps.gsd_scale_region_step_size.at(i).at(j) = aaps.gsd_scale_region_step_size.at(0).at(j);
                                    }
                                }
                            }
                        }
                    }
                }
                put_u(stream, aaps.gsd_opacity_present_flag, 1, "gsd_opacity_present_flag", gofId);
                if (aaps.gsd_opacity_present_flag) {
                    put_fl(stream, aaps.gsd_min_opacity, 32, "gsd_min_opacity", gofId);
                    put_fl(stream, aaps.gsd_max_opacity, 32, "gsd_max_opacity", gofId);
                    put_u(stream, aaps.gsd_opacity_multiple_regions_enable_flag, 1, "gsd_opacity_multiple_regions_enable_flag", gofId);
                    if (aaps.gsd_opacity_multiple_regions_enable_flag) {
                        put_ue(stream, aaps.gsd_opacity_num_quant_regions_minus1, "gsd_opacity_num_quant_regions_minus1", gofId);
                        if (aaps.gsd_opacity_num_quant_regions_minus1 > 0) {
                            for (size_t m = 0; m < aaps.gsd_opacity_num_quant_regions_minus1; ++m) {
                                put_ue(stream, static_cast<uint32_t>(aaps.gsd_opacity_quant_region_transition_point_delta.at(m)), "gsd_opacity_quant_region_transition_point_delta", gofId);
                            }
                            // The step size of the last region is not signalled: the decoder derives it from gsd_max_opacity.
                            for (size_t m = 0; m < aaps.gsd_opacity_num_quant_regions_minus1; ++m) {
                                put_fl(stream, aaps.gsd_opacity_region_step_size.at(m), 32, "gsd_opacity_region_step_size", gofId);
                            }
                        }
                    }
                }
                put_u(stream, aaps.gsd_sh_present_flag, 1, "gsd_sh_present_flag", gofId);
                if (aaps.gsd_sh_present_flag) {
                    put_u(stream, aaps.gsd_sh_multiple_regions_enable_flag, 1, "gsd_sh_multiple_regions_enable_flag", gofId);
                    if (aaps.gsd_sh_multiple_regions_enable_flag) {
                        put_u(stream, aaps.gsd_sh_same_num_quant_regions_flag, 1, "gsd_sh_same_num_quant_regions_flag", gofId);
                        if (aaps.gsd_sh_same_num_quant_regions_flag) {
                            put_u(stream, aaps.gsd_sh_same_quant_region_transition_point_flag, 1, "gsd_sh_same_quant_region_transition_point_flag", gofId);
                            put_u(stream, aaps.gsd_sh_same_region_step_size_flag, 1, "gsd_sh_same_region_step_size_flag", gofId);
                        }
                    }
                    put_u(stream, aaps.gsd_sh_same_min_max_flag, 1, "gsd_sh_same_min_max_flag", gofId);
                    for (size_t i = 0; i < aaps.aaps_vpcc_gs_sh_bands_count; ++i) {
                        for (size_t chan = 0; chan < aaps.aaps_vpcc_gs_sh_num_chan.at(i); ++chan) {
                            if (!aaps.gsd_sh_same_min_max_flag || (i == 0 && chan == 0)) {
                                put_fl(stream, aaps.gsd_min_sh.at(i).at(chan), 32, "gsd_min_sh", gofId);
                                put_fl(stream, aaps.gsd_max_sh.at(i).at(chan), 32, "gsd_max_sh", gofId);
                            } else {
                                //aaps.gsd_min_sh.at(i).at(chan) = aaps.gsd_min_sh.at(0).at(0);
                                //aaps.gsd_max_sh.at(i).at(chan) = aaps.gsd_max_sh.at(0).at(0);
                            }
                            if (aaps.gsd_sh_multiple_regions_enable_flag) {
                                if (!aaps.gsd_sh_same_num_quant_regions_flag || (i == 0 && chan == 0)) {
                                    put_ue(stream, static_cast<uint32_t>(aaps.gsd_sh_num_quant_regions_minus1.at(i).at(chan)), "gsd_sh_num_quant_regions_minus1", gofId);
                                } else {
                                    // aaps.gsd_sh_num_quant_regions_minus1.at(i).at(chan) = aaps.gsd_sh_num_quant_regions_minus1.at(0).at(0));
                                }
                                if (aaps.gsd_sh_num_quant_regions_minus1.at(i).at(chan)) {
                                    if (!aaps.gsd_sh_same_quant_region_transition_point_flag || (i == 0 && chan == 0)) {
                                        for (size_t m = 0; m < aaps.gsd_sh_num_quant_regions_minus1.at(i).at(chan); ++m) {
                                            put_ue(stream, static_cast<uint32_t>(aaps.gsd_sh_quant_region_transition_point_delta.at(i).at(chan).at(m)), "gsd_sh_quant_region_transition_point_delta", gofId);
                                        }
                                    } else {
                                        for (size_t m = 0; m < aaps.gsd_sh_num_quant_regions_minus1.at(i).at(chan); ++m) {
                                            // aaps.gsd_sh_quant_region_transition_point_delta.at(i).at(chan).at(m) = aaps.gsd_sh_quant_region_transition_point_delta.at(0).at(0).at(m));
                                        }
                                    }
                                    // The step size of the last region is not signalled: the decoder derives it from gsd_max_sh.
                                    if (!aaps.gsd_sh_same_region_step_size_flag || (i == 0 && chan == 0)) {
                                        for (size_t m = 0; m < aaps.gsd_sh_num_quant_regions_minus1.at(i).at(chan); ++m) {
                                            put_fl(stream, aaps.gsd_sh_region_step_size.at(i).at(chan).at(m), 32, "gsd_sh_region_step_size", gofId);
                                        }
                                    } else {
                                        for (size_t m = 0; m < aaps.gsd_sh_num_quant_regions_minus1.at(i).at(chan); ++m) {
                                            //aaps.gsd_sh_region_step_size.at(i).at(chan).at(m) = aaps.gsd_sh_region_step_size.at(0).at(0).at(m);
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        // }
        }
        if (aaps.aaps_vpcc_gs_sh_mapping_present_flag) {
        // gs_sh_mapping() {
            put_u(stream, aaps.gshm_sh_explicit_mapping_flag, 1, "gshm_sh_explicit_mapping_flag", gofId);
            if (aaps.gshm_sh_explicit_mapping_flag) {
                const auto sh_comp_bits = static_cast<uint8_t>(ceilLog2(static_cast<uint32_t>(num_sh_comps)));
                put_u(stream, aaps.gshm_total_coded_components_minus1, sh_comp_bits, "gshm_total_coded_components_minus1", gofId);
                for (size_t m = 0; m < static_cast<size_t>(aaps.gshm_total_coded_components_minus1) + 1; ++m) {
                    put_u(stream, aaps.gshm_sh_mapping_table.at(m), sh_comp_bits, "gshm_sh_mapping_table", gofId);
                }
            }
        // }
        }
        if (aaps.aaps_vpcc_gs_sh_prediction_enable_flag) {
            throw std::runtime_error("gs_sh_prediction() not implemented in atlas serialization");
        }
        if (aaps.aaps_vpcc_gs_sh_transform_present_flag) {
        // gs_sh_transform() {
            put_u(stream, aaps.gsht_tr_row_num_groups, static_cast<uint8_t>(ceilLog2(num_sh_coeffs + 1)),"gsht_tr_row_num_groups", gofId);
            put_u(stream, aaps.gsht_dimension_reduction_enable_flag, 1,"gsht_dimension_reduction_enable_flag", gofId);
            std::vector<uint8_t> colTr(num_sh_coeffs, 1);
            for (size_t i = 0; i < aaps.gsht_tr_row_num_groups; ++i) {
                put_u(stream, aaps.gsht_tr_row_size_minus1.at(i), 4, "gsht_tr_row_size_minus1", gofId);
                for (size_t j = 0; j <= aaps.gsht_tr_row_size_minus1.at(i); ++j) {
                    put_u(stream, aaps.gsht_tr_row_group_idx.at(i).at(j), 4, "gsht_tr_row_group_idx", gofId);
                }
                put_u(stream, aaps.gsht_klt_flag.at(i), 1, "gsht_klt_flag", gofId);
                if (aaps.gsht_klt_flag.at(i) == 1) {
                    const size_t fullSize = 3 * (static_cast<size_t>(aaps.gsht_tr_row_size_minus1.at(i)) + 1);
                    size_t kltSize = fullSize;
                    if (aaps.gsht_dimension_reduction_enable_flag) {
                        put_u(stream, aaps.gsht_num_retained_components_minus1.at(i), static_cast<uint8_t>(ceilLog2(static_cast<uint32_t>(fullSize))),
                              "gsht_num_retained_components_minus1", gofId);
                        kltSize = static_cast<size_t>(aaps.gsht_num_retained_components_minus1.at(i)) + 1;
                    }
                    for (size_t m = 0; m < fullSize; ++m) {
                        for (size_t n = 0; n < kltSize; ++n) {
                            put_fl(stream, aaps.gsht_klt.at(i).at(m).at(n), 32, "gsht_klt", gofId);
                        }
                    }
                    const bool isDcGroup = (aaps.gsht_tr_row_size_minus1.at(i) == 0 &&
                                            aaps.gsht_tr_row_group_idx.at(i).at(0) == 0);
                    for (size_t m = 0; m < fullSize; ++m) {
                        if (!isDcGroup) {
                            put_fl(stream, aaps.gsht_klt_std_dev.at(i).at(m), 32, "gsht_klt_std_dev", gofId);
                        }
                        put_fl(stream, aaps.gsht_klt_mean.at(i).at(m), 32, "gsht_klt_mean", gofId);
                    }
                    for (size_t j = 0; j <= aaps.gsht_tr_row_size_minus1.at(i); ++j) {
                        colTr.at(aaps.gsht_tr_row_group_idx.at(i).at(j)) = 0;
                    }
                } else {
                    put_u(stream, aaps.gsht_tr_row_type.at(i), 3, "gsht_tr_row_type", gofId);
                }
            }
            for (size_t k = 0; k < num_sh_coeffs; ++k) {
                if (colTr.at(k) == 1) {
                    put_u(stream, aaps.gsht_tr_col_type.at(k), 3, "gsht_tr_col_type", gofId);
                }
            }
        // }
        }

        if (aaps.aaps_vpcc_gs_scale_transform_present_flag) {
        // gs_scale_transform() {
            put_u(stream, aaps.gsst_scale_same_scaling_flag, 1, "gsst_scale_same_scaling_flag", gofId);
            put_u(stream, aaps.gsst_scale_same_power_transform_flag, 1, "gsst_scale_same_power_transform_flag", gofId);
            for (size_t i = 0; i < 3; ++i) {
                if (i == 0 || !aaps.gsst_scale_same_scaling_flag) {
                    put_fl(stream, aaps.gsst_scale_scaling.at(i), 32, "gsst_scale_scaling", gofId);
                }
                if (i == 0 || !aaps.gsst_scale_same_power_transform_flag) {
                    put_fl(stream, aaps.gsst_scale_power.at(i), 32, "gsst_scale_power", gofId);
                }
            }
        // }
        }
        if (aaps.aaps_vpcc_gs_geometry_prediction_present_flag) {
        // gs_geometry_prediction() {
            put_u(stream, aaps.gsgp_enable_flag, 1, "gsgp_enable_flag", gofId);
            if (aaps.gsgp_enable_flag) {
                put_ue(stream, aaps.gsgp_segment_size_minus1, "gsgp_segment_size_minus1", gofId);
            }
        // }
        }
        // N01601 d20: no byte_alignment( ) at the end of the extension (TMC2 release-28.0 wrote one; 28.1 does not).
        if (aaps.aaps_vpcc_gs_reserved_zero_8bits) {
            throw std::runtime_error("Non-zero aaps_vpcc_gs_reserved_zero_8bits is not supported in atlas serialization");
        }
    }

    if (aaps.aaps_extension_6bits) {
         throw std::runtime_error("Non-zero aaps_extension_6bits is not supported in atlas serialization");
    }
    rbsp_trailing_bits(stream, gofId);
}
void write_atlas_tile_header(bitstream_t* stream, const AtlasContext& atlas, NAL nalu_t, const atlas_tile_header& ath) {
    const auto& asps = atlas.asps_;
    const auto& afps = atlas.afps_;
    const size_t gofId = atlas.gof_id_;

    if (nalu_t >= NAL_BLA_W_LP && nalu_t <= NAL_RSV_IRAP_ACL_29) {  // IRAP atlas frame
        put_u(stream, ath.ath_no_output_of_prior_atlas_frames_flag, 1, "ath_no_output_of_prior_atlas_frames_flag", gofId);
    }
    put_ue(stream, ath.ath_atlas_frame_parameter_set_id, "ath_atlas_frame_parameter_set_id", gofId);
    put_ue(stream, ath.ath_atlas_adaptation_parameter_set_id, "ath_atlas_adaptation_parameter_set_id", gofId);
    put_u(stream, ath.ath_id, 0, "ath_id", gofId);
    put_ue(stream, ath.ath_type, "ath_type", gofId);
    if (afps.afps_output_flag_present_flag) {
        put_u(stream, ath.ath_atlas_output_flag, 1, "ath_atlas_output_flag", gofId);
    }
    const size_t log2_max_atlas_frm_order_cnt_lsb = asps.asps_log2_max_atlas_frame_order_cnt_lsb_minus4 + 4;
    put_u(stream, static_cast<uint32_t>(ath.ath_atlas_frm_order_cnt_lsb), static_cast<uint8_t>(log2_max_atlas_frm_order_cnt_lsb), "ath_atlas_frm_order_cnt_lsb", gofId);
    if (asps.asps_num_ref_atlas_frame_lists_in_asps > 0) {
        put_u(stream, ath.ath_ref_atlas_frame_list_asps_flag, 1, "ath_ref_atlas_frame_list_asps_flag", gofId);
    }
    if (!ath.ath_ref_atlas_frame_list_asps_flag) {
        throw std::runtime_error("Atlas serialization requires ASPS reference lists");
    }
    if (asps.asps_num_ref_atlas_frame_lists_in_asps > 1) {
        const size_t bit_len = std::ceil(std::log2(asps.asps_num_ref_atlas_frame_lists_in_asps));
        put_u(stream, ath.ath_ref_atlas_frame_list_idx, static_cast<uint8_t>(bit_len), "ath_ref_atlas_frame_list_idx", gofId);
    }
    const size_t num_ltr_atlas_frm_entries = 0;
    for (size_t j = 0; j < num_ltr_atlas_frm_entries; j++) {
        put_u(stream, ath.ath_additional_afoc_lsb_present_flag.at(j), 1, "ath_additional_afoc_lsb_present_flag", gofId);
        if (ath.ath_additional_afoc_lsb_present_flag.at(j)) {
            put_u(stream, ath.ath_additional_afoc_lsb_val.at(j), afps.afps_additional_lt_afoc_lsb_len, "ath_additional_afoc_lsb_val", gofId);
        }
    }
    if (ath.ath_type != SKIP_TILE) {
        if (asps.asps_normal_axis_limits_quantization_enabled_flag) {
            put_u(stream, ath.ath_pos_min_d_quantizer, 5, "ath_pos_min_d_quantizer", gofId);
            if (asps.asps_normal_axis_max_delta_value_enabled_flag) {
                put_u(stream, ath.ath_pos_delta_max_d_quantizer, 5, "ath_pos_delta_max_d_quantizer", gofId);
            }
        }
        if (asps.asps_patch_size_quantizer_present_flag) {
            put_u(stream, ath.ath_patch_size_x_info_quantizer, 3, "ath_patch_size_x_info_quantizer", gofId);
            put_u(stream, ath.ath_patch_size_y_info_quantizer, 3, "ath_patch_size_y_info_quantizer", gofId);
        }
        if (afps.afps_raw_3d_offset_bit_count_explicit_mode_flag) {
            const size_t bit_len = std::floor(std::log2(asps.asps_geometry_3d_bit_depth_minus1 + 1));
            put_u(stream, ath.ath_raw_3d_offset_axis_bit_count_minus1, static_cast<uint8_t>(bit_len), "ath_raw_3d_offset_axis_bit_count_minus1", gofId);
        }
        if (ath.ath_type == ATH::P_TILE && asps.ref_lists.at(ath.ath_ref_atlas_frame_list_idx).num_ref_entries > 1) {
            put_u(stream, ath.ath_num_ref_idx_active_override_flag, 1, "ath_num_ref_idx_active_override_flag", gofId);
            if (ath.ath_num_ref_idx_active_override_flag) {
                put_ue(stream, ath.ath_num_ref_idx_active_minus1, "ath_num_ref_idx_active_minus1", gofId);
            }
        }
    }
    byte_alignment(stream, gofId);
}

void write_patch_data_unit(bitstream_t* stream, const AtlasContext& atlas, const patch_data_unit& pdu, const atlas_tile_header& ath) {
    const auto& asps = atlas.asps_;
    const auto& afps = atlas.afps_;
    const size_t gofId = atlas.gof_id_;
    put_ue(stream, static_cast<uint32_t>(pdu.pdu_2d_pos_x), "pdu_2d_pos_x", gofId);
    put_ue(stream, static_cast<uint32_t>(pdu.pdu_2d_pos_y), "pdu_2d_pos_y", gofId);
    put_ue(stream, static_cast<uint32_t>(pdu.pdu_2d_size_x_minus1), "pdu_2d_size_x_minus1", gofId);
    put_ue(stream, static_cast<uint32_t>(pdu.pdu_2d_size_y_minus1), "pdu_2d_size_y_minus1", gofId);
    put_u(stream, static_cast<uint32_t>(pdu.pdu_3d_offset_u), asps.asps_geometry_3d_bit_depth_minus1 + 1, "pdu_3d_offset_u", gofId);
    put_u(stream, static_cast<uint32_t>(pdu.pdu_3d_offset_v), asps.asps_geometry_3d_bit_depth_minus1 + 1, "pdu_3d_offset_v", gofId);
    put_u(stream, static_cast<uint32_t>(pdu.pdu_3d_offset_d), asps.asps_geometry_3d_bit_depth_minus1 - ath.ath_pos_min_d_quantizer + 1, "pdu_3d_offset_d", gofId);
    if (asps.asps_normal_axis_max_delta_value_enabled_flag) {
        const uint32_t range_d_bit_depth = std::min(asps.asps_geometry_2d_bit_depth_minus1, asps.asps_geometry_3d_bit_depth_minus1) + 1;
        put_u(stream, static_cast<uint32_t>(pdu.pdu_3d_range_d), range_d_bit_depth - ath.ath_pos_delta_max_d_quantizer, "pdu_3d_range_d", gofId);
    }
    put_u(stream, static_cast<uint32_t>(pdu.pdu_projection_id), static_cast<uint8_t>(std::ceil(std::log2(6))), "pdu_projection_id", gofId);
    put_u(stream, static_cast<uint32_t>(pdu.pdu_orientation_index), 1, "pdu_orientation_index", gofId);
    if (afps.afps_lod_mode_enabled_flag) {
        put_u(stream, static_cast<uint32_t>(pdu.pdu_lod_enabled_flag), 1, "pdu_lod_enabled_flag", gofId);
        if (pdu.pdu_lod_enabled_flag) {
            put_ue(stream, pdu.pdu_lod_scale_x_minus1, "pdu_lod_scale_x_minus1", gofId);
            put_ue(stream, pdu.pdu_lod_scale_y_idc, "pdu_lod_scale_y_idc", gofId);
        }
    }
}

void write_inter_patch_data_unit(bitstream_t* stream, const AtlasContext& atlas, const inter_patch_data_unit& ipdu, const atlas_tile_header& ath) {
    const auto& asps = atlas.asps_;
    const auto& afps = atlas.afps_;
    const size_t gofId = atlas.gof_id_;
    // Calculate active reference indices[cite: 1]
    // NumRefIdxActive (ISO/IEC 23090-5, Equation 27), with the reference list of the atlas tile header.
    uint8_t num_ref_idx_active = 0;
    if (ath.ath_type == uvgv3cbitstream::ATH::P_TILE) {
        if (ath.ath_num_ref_idx_active_override_flag) {
            num_ref_idx_active = ath.ath_num_ref_idx_active_minus1 + 1;
        } else {
            const uint8_t num_ref_entries = asps.ref_lists.at(ath.ath_ref_atlas_frame_list_idx).num_ref_entries;
            num_ref_idx_active = std::min<uint8_t>(num_ref_entries, afps.afps_num_ref_idx_default_active_minus1 + 1);
        }
    }

    if (num_ref_idx_active > 1) {
        put_ue(stream, static_cast<uint32_t>(ipdu.ipdu_ref_index), "ipdu_ref_index", gofId);
    }

    put_se(stream, ipdu.ipdu_patch_index, "ipdu_patch_index", gofId);
    put_se(stream, ipdu.ipdu_2d_pos_x, "ipdu_2d_pos_x", gofId);
    put_se(stream, ipdu.ipdu_2d_pos_y, "ipdu_2d_pos_y", gofId);
    put_se(stream, ipdu.ipdu_2d_delta_size_x, "ipdu_2d_delta_size_x", gofId);
    put_se(stream, ipdu.ipdu_2d_delta_size_y, "ipdu_2d_delta_size_y", gofId);
    put_se(stream, ipdu.ipdu_3d_offset_u, "ipdu_3d_offset_u", gofId);
    put_se(stream, ipdu.ipdu_3d_offset_v, "ipdu_3d_offset_v", gofId);
    put_se(stream, ipdu.ipdu_3d_offset_d, "ipdu_3d_offset_d", gofId);

    if (asps.asps_normal_axis_max_delta_value_enabled_flag) {
        put_se(stream, ipdu.ipdu_3d_range_d, "ipdu_3d_range_d", gofId);
    }
}

void write_raw_patch_data_unit(bitstream_t* stream, const AtlasContext& atlas, const raw_patch_data_unit& rpdu, const atlas_tile_header& ath) {
    const auto& asps = atlas.asps_;
    const auto& afps = atlas.afps_;
    const size_t gofId = atlas.gof_id_;
    put_ue(stream, static_cast<uint32_t>(rpdu.rpdu_2d_pos_x), "rpdu_2d_pos_x", gofId);
    put_ue(stream, static_cast<uint32_t>(rpdu.rpdu_2d_pos_y), "rpdu_2d_pos_y", gofId);
    put_ue(stream, static_cast<uint32_t>(rpdu.rpdu_2d_size_x_minus1), "rpdu_2d_size_x_minus1", gofId);
    put_ue(stream, static_cast<uint32_t>(rpdu.rpdu_2d_size_y_minus1), "rpdu_2d_size_y_minus1", gofId);

    size_t offsetBitLength = std::max(0, asps.asps_geometry_3d_bit_depth_minus1 - asps.asps_geometry_2d_bit_depth_minus1);
    if (afps.afps_raw_3d_offset_bit_count_explicit_mode_flag) {
        offsetBitLength = ath.ath_raw_3d_offset_axis_bit_count_minus1 + 1;
    }
    put_u(stream, static_cast<uint32_t>(rpdu.rpdu_3d_offset_u), offsetBitLength, "rpdu_3d_offset_u", gofId);
    put_u(stream, static_cast<uint32_t>(rpdu.rpdu_3d_offset_v), offsetBitLength, "rpdu_3d_offset_v", gofId);
    put_u(stream, static_cast<uint32_t>(rpdu.rpdu_3d_offset_d), offsetBitLength, "rpdu_3d_offset_d", gofId);
    put_ue(stream, static_cast<uint32_t>(rpdu.rpdu_points_minus1), "rpdu_points_minus1", gofId);

    // rpdu_vpcc_gs_extension(), with the AAPS referenced by the tile header
    if (atlas.aaps_present_flag_) {
        for (const auto& aaps : atlas.aaps_) {
            if (aaps.aaps_atlas_adaptation_parameter_set_id == ath.ath_atlas_adaptation_parameter_set_id) {
                if (aaps.aaps_vpcc_gs_extension_present_flag && aaps.aaps_vpcc_gs_adaptive_quantization_enable_flag) {
                    put_ue(stream, rpdu.rpdu_sh_bitdepth_delta, "rpdu_sh_bitdepth_delta", gofId);
                }
                break;
            }
        }
    }
}

void write_atlas_tile_data_unit(bitstream_t* stream, const AtlasContext& atlas, const atlas_tile_data_unit& atdu, const atlas_tile_header& ath) {
    if (ath.ath_type == SKIP_TILE) {
        return;
    }
    for (size_t pu_count = 0; pu_count < atdu.patch_information_data_.size(); pu_count++) {
        put_ue(stream, atdu.patch_information_data_.at(pu_count).atdu_patch_mode, "atdu_patch_mode", atlas.gof_id_);
        if (atdu.patch_information_data_.at(pu_count).atdu_patch_mode == APM::I_END) {
            break;
        }
        const patch_information_data& pid = atdu.patch_information_data_.at(pu_count);
        // The patch mode values depend on the tile type: in a P tile, 0 is P_SKIP and not I_INTRA.
        const bool isIntraPatch = ath.ath_type == ATH::I_TILE ? pid.atdu_patch_mode == I_INTRA : pid.atdu_patch_mode == P_INTRA;
        if (isIntraPatch) {
            write_patch_data_unit(stream, atlas, pid.patch_data_unit_, ath);
        } else if (ath.ath_type == ATH::P_TILE && pid.atdu_patch_mode == P_INTER) {
            write_inter_patch_data_unit(stream, atlas, pid.inter_patch_data_unit_, ath);
        } else if (ath.ath_type == I_TILE && pid.atdu_patch_mode == I_RAW) {
            write_raw_patch_data_unit(stream, atlas, pid.raw_patch_data_unit_, ath);
        } else {
            assert(false && "Patch mode not supported by the writer");
        }
    }
}

void write_atlas_tile_layer_rbsp(bitstream_t* stream, const AtlasContext& atlas, NAL nalu_t, const atlas_tile_layer_rbsp& rbsp) {
    write_atlas_tile_header(stream, atlas, nalu_t, rbsp.ath_);
    write_atlas_tile_data_unit(stream, atlas, rbsp.atdu_, rbsp.ath_);
    rbsp_trailing_bits(stream, atlas.gof_id_);
}

template <typename Writer>
SerializedUnit create_unit(VUT type, Writer&& writer) {
    auto* stream = new bitstream_t;
    uvg_bitstream_init(stream);
    writer(stream);

    SerializedUnit unit;
    unit.type = type;
    unit.len = uvg_bitstream_tell(stream) / 8;
    unit.data = std::make_unique<char[]>(unit.len);

    uvg_data_chunk* data_out = stream->first;
    uint64_t written = 0;
    if (data_out != nullptr) {
        for (uvg_data_chunk* chunk = data_out; chunk != nullptr; chunk = chunk->next) {
            memcpy(unit.data.get() + written, &chunk->data, chunk->len);
            written += chunk->len;
        }
    }
    uvg_bitstream_finalize(stream);
    if (unit.len != written) {
        throw std::runtime_error("Bitstream writing : Error: unit.len != written");
    }
    return unit;
}

// v3c_unit_header( ) up to vuh_atlas_id (0).
void write_common_v3c_header(bitstream_t* stream, VUT unit_type, size_t vps_id, size_t gofId) {
    put_u(stream, unit_type, 5, "vuh_unit_type", gofId);
    put_u(stream, static_cast<uint32_t>(vps_id), 4, "vuh_v3c_parameter_set_id", gofId);
    put_u(stream, 0, 6, "vuh_atlas_id", gofId);
}

void setAtlasInformationLogger(AtlasInformationLogger logger) { g_atlas_information_logger.store(logger); }

static void write_packed_region(bitstream_t* stream, const packing_information& pin, size_t i,
                                 size_t j, const Vps& vps, size_t gofId) {
    size_t k = 0;
    if (pin.pin_lod_enabled_flag) {
        const auto mask_bits = static_cast<uint8_t>(ceilLog2(pin.pin_lod_level_count_minus2 + 2));
        put_u(stream, pin.pin_region_lod_mask[i], mask_bits, "pin_region_lod_mask", gofId);
    }
    const uint8_t packed_map_count = pin.pin_packed_maps_count_minus1;
    if (packed_map_count > 0) {
        const auto idx_bits = static_cast<uint8_t>(ceilLog2(packed_map_count + 1));
        put_u(stream, pin.pin_region_packed_map_index[i], idx_bits, "pin_region_packed_map_index", gofId);
        k = pin.pin_region_packed_map_index[i];
    }
    if (pin.pin_constituent_frame_count_minus1[k] > 0) { 
        const auto idx_bits = static_cast<uint8_t>(ceilLog2(pin.pin_constituent_frame_count_minus1[k] + 1));
        put_u(stream, pin.pin_region_constituent_frame_index[i], idx_bits, "pin_region_constituent_frame_index", gofId);
    }
    
    put_u(stream, pin.pin_region_tile_id[i],         8,  "pin_region_tile_id",          gofId);
    put_u(stream, pin.pin_region_type_id_minus2[i],  2,  "pin_region_type_id_minus2",   gofId);
    
    if (vps.vps_implicit_packing_mode == 0 /*explicit*/) {
        put_u(stream, pin.pin_region_top_left_x[i],      16, "pin_region_top_left_x",       gofId);
        put_u(stream, pin.pin_region_top_left_y[i],      16, "pin_region_top_left_y",       gofId);
        put_u(stream, pin.pin_region_width_minus1[i],    16, "pin_region_width_minus1",     gofId);
        put_u(stream, pin.pin_region_height_minus1[i],   16, "pin_region_height_minus1",    gofId);
        put_u(stream, pin.pin_region_unpack_top_left_x[i], 16, "pin_region_unpack_top_left_x", gofId);
        put_u(stream, pin.pin_region_unpack_top_left_y[i], 16, "pin_region_unpack_top_left_y", gofId);
        put_u(stream, static_cast<uint32_t>(pin.pin_region_rotation_flag[i]), 1, "pin_region_rotation_flag", gofId);
    }

    const uint8_t type_id = pin.pin_region_type_id_minus2[i] + 2;  // V3C_GVD=3, V3C_AVD=4
    if (type_id == V3C_GVD || type_id == V3C_AVD) {
        put_u(stream, pin.pin_region_map_index[i],         4, "pin_region_map_index",        gofId);
        put_u(stream, static_cast<uint32_t>(pin.pin_region_auxiliary_data_flag[i]), 1, "pin_region_auxiliary_data_flag", gofId);
    }
    if (type_id == V3C_AVD) {
        put_u(stream, pin.pin_region_attr_index[i], 7, "pin_region_attr_index", gofId);
        k = pin.pin_region_attr_index[i];
        if (vps.attribute_info_[j].ai_attribute_dimension_minus1[k] > 0 && vps.vps_implicit_packing_mode == 0 /*explicit*/) {
            put_u(stream, pin.pin_region_attr_partition_index[i], 5, "pin_region_attr_partition_index", gofId);
        }
    }
}

static void write_packing_information(bitstream_t* stream, const packing_information& pin,
                                       size_t j, const Vps& vps, size_t gofId) {
    put_u(stream, pin.pin_codec_id,                          8, "pin_codec_id",                gofId);
    put_u(stream, static_cast<uint32_t>(pin.pin_occupancy_present_flag), 1, "pin_occupancy_present_flag", gofId);
    put_u(stream, static_cast<uint32_t>(pin.pin_geometry_present_flag),  1, "pin_geometry_present_flag",  gofId);
    put_u(stream, static_cast<uint32_t>(pin.pin_attribute_present_flag), 1, "pin_attribute_present_flag", gofId);

    if (pin.pin_occupancy_present_flag) {
        const auto& oi = vps.occupancy_info_[j];
        put_u(stream, oi.oi_occupancy_2d_bit_depth_minus1, 5, "pin_occupancy_2d_bit_depth_minus1", gofId);
        put_u(stream, static_cast<uint32_t>(oi.oi_occupancy_msb_align_flag), 1, "pin_occupancy_msb_align_flag", gofId);
        put_u(stream, oi.oi_lossy_occupancy_compression_threshold, 8, "pin_lossy_occupancy_compression_threshold", gofId);
    }
    if (pin.pin_geometry_present_flag) {
        const auto& gi = vps.geometry_info_[j];
        put_u(stream, gi.gi_geometry_2d_bit_depth_minus1,           5, "pin_geometry_2d_bit_depth_minus1",           gofId);
        put_u(stream, static_cast<uint32_t>(gi.gi_geometry_msb_align_flag), 1, "pin_geometry_msb_align_flag",         gofId);
        put_u(stream, gi.gi_geometry_3d_coordinates_bit_depth_minus1, 5, "pin_geometry_3d_coordinates_bit_depth_minus1", gofId);
    }
    if (pin.pin_attribute_present_flag) {
        const auto& ai = vps.attribute_info_[j];
        put_u(stream, ai.ai_attribute_count, 7, "pin_attribute_count", gofId);
        for (uint8_t i = 0; i < ai.ai_attribute_count; ++i) {
            put_u(stream, static_cast<uint32_t>(ai.ai_attribute_type_id[i]),     4, "pin_attribute_type_id",     gofId);
            put_u(stream, ai.ai_attribute_2d_bit_depth_minus1[i],                5, "pin_attribute_2d_bit_depth_minus1", gofId);
            put_u(stream, static_cast<uint32_t>(ai.ai_attribute_msb_align_flag[i]), 1, "pin_attribute_msb_align_flag", gofId);
            put_u(stream, static_cast<uint32_t>(ai.ai_attribute_map_absolute_coding_persistence_flag[i]), 1,
                  "pin_attribute_map_absolute_coding_persistence_flag", gofId);
            uint8_t d = ai.ai_attribute_dimension_minus1[i];
            put_u(stream, d, 6, "pin_attribute_dimension_minus1", gofId);
            uint8_t m = 0;
            if (d != 0) {
                m = ai.ai_attribute_dimension_partitions_minus1[i];
                put_u(stream, m, 6, "pin_attribute_dimension_partitions_minus1", gofId);
            }
            for (uint8_t k = 0; k < m; ++k) {
                uint16_t n = 0;  // inferred when the remaining partitions have one channel each
                if (k + d != m) {
                    n = ai.ai_attribute_partition_channels_minus1[i][k];
                    put_ue(stream, n, "pin_attribute_partition_channels_minus1", gofId);
                }
                d -= static_cast<uint8_t>(n + 1);
            }
        }
    }
    put_ue(stream, pin.pin_regions_count_minus1, "pin_regions_count_minus1", gofId);

    // version >= 2: various elements written in ceil(log2(regions_count+1)) bits
    const auto maps_bits = static_cast<uint8_t>(ceilLog2(pin.pin_regions_count_minus1 + 1));
    if (vps.vps_multiple_packed_maps_enabled_flag) {
        put_u(stream, pin.pin_packed_maps_count_minus1, maps_bits, "pin_packed_maps_count_minus1", gofId);
    }
    if (vps.vps_temporal_packing_enabled_flag) {
        for (size_t k = 0; k <= pin.pin_packed_maps_count_minus1; ++k) {
            put_u(stream, static_cast<uint32_t>(pin.pin_constituent_frame_count_minus1[k]), maps_bits, "pin_constituent_frame_count_minus1", gofId);
        }
    }
    if (vps.vps_implicit_packing_mode == 1 /*implicit*/) {
        for (size_t k = 0; k <= pin.pin_packed_maps_count_minus1; ++k) {
            put_ue(stream, static_cast<uint32_t>(pin.pin_packed_map_grid_columns_minus1[k]), "pin_packed_map_grid_columns_minus1", gofId);
            put_ue(stream, static_cast<uint32_t>(pin.pin_packed_map_grid_rows_minus1[k]), "pin_packed_map_grid_rows_minus1", gofId);
        }
    }
    if (vps.vps_packed_ext_version_ >= 2) {
        put_u(stream, static_cast<uint32_t>(pin.pin_lod_enabled_flag), 1, "pin_lod_enabled_flag", gofId);
        if (pin.pin_lod_enabled_flag) {
            put_u(stream, static_cast<uint32_t>(pin.pin_lod_level_count_minus2), 2, "pin_lod_level_count_minus2", gofId);
        }
    }

    for (size_t r = 0; r <= pin.pin_regions_count_minus1; ++r) {
        write_packed_region(stream, pin, r, j, vps, gofId);
    }
}

static void write_vps_packed_ext_data(bitstream_t* stream, const Vps& vps, size_t gofId) {
    if (vps.vps_packed_ext_version_ >= 2) {
        put_u(stream, static_cast<uint32_t>(vps.vps_temporal_packing_enabled_flag), 1, "vps_temporal_packing_enabled_flag", gofId);
        if (vps.vps_temporal_packing_enabled_flag) {
            put_ue(stream, vps.vps_temporal_packing_mode, "vps_temporal_packing_mode", gofId);
        }
        put_u(stream, static_cast<uint32_t>(vps.vps_multiple_packed_maps_enabled_flag), 1, "vps_multiple_packed_maps_enabled_flag", gofId);
        put_ue(stream, vps.vps_implicit_packing_mode, "vps_implicit_packing_mode", gofId);
    }
    for (size_t k = 0; k <= vps.vps_atlas_count_minus1; ++k) {
        const bool present = k < vps.packing_info_.size();
        put_u(stream, static_cast<uint32_t>(present), 1, "vps_packed_video_present_flag", gofId);
        if (present) {
            // Pass atlas index k (not atlas ID) since attribute_info_ is indexed by position.
            write_packing_information(stream, vps.packing_info_[k], k, vps, gofId);
        }
    }
    const uint32_t rem = stream->cur_bit & 7U;
    if (rem != 0) {
        put_u(stream, 0, static_cast<uint8_t>(8 - rem), "length_alignment_bit_equal_to_zero", gofId);
    }
}

bool writeVps(bitstream_t* stream, const Vps& vps) {
    const size_t gofId = vps.gofId;
    put_u(stream, vps.ptl_.ptl_tier_flag, 1, "ptl_tier_flag", gofId);
    put_u(stream, vps.ptl_.ptl_profile_codec_group_idc, 7, "ptl_profile_codec_group_idc", gofId);
    put_u(stream, vps.ptl_.ptl_profile_toolset_idc, 8, "ptl_profile_toolset_idc", gofId);
    put_u(stream, vps.ptl_.ptl_profile_reconstruction_idc, 8, "ptl_profile_reconstruction_idc", gofId);
    put_u(stream, 0, 15, "ptl_reserved_zero_15bits", gofId);
    put_u(stream, 0, 1, "ptl_priority_order_enable_flag", gofId);
    put_u(stream, vps.ptl_.ptl_max_decodes_idc, 4, "ptl_max_decodes_idc", gofId);
    put_u(stream, 0xfff, 12, "ptl_reserved_0xfff_12bits", gofId);
    put_u(stream, vps.ptl_.ptl_level_idc, 8, "ptl_level_idc", gofId);
    put_u(stream, vps.ptl_.ptl_num_sub_profiles, 6, "ptl_num_sub_profiles", gofId);
    put_u(stream, vps.ptl_.ptl_extended_sub_profile_flag, 1, "ptl_extended_sub_profile_flag", gofId);
    put_u(stream, vps.ptl_.ptl_toolset_constraints_present_flag, 1, "ptl_toolset_constraints_present_flag", gofId);
    put_u(stream, vps.vps_v3c_parameter_set_id, 4, "vps_v3c_parameter_set_id", gofId);
    put_u(stream, 0, 8, "vps_reserved_zero_8bits", gofId);
    put_u(stream, vps.vps_atlas_count_minus1, 6, "vps_atlas_count_minus1", gofId);

    for (uint8_t j = 0; j < (vps.vps_atlas_count_minus1 + 1); j++) {
        put_u(stream, j, 6, "vps_atlas_id", gofId);
        put_ue(stream, static_cast<uint32_t>(vps.vps_frame_width.at(j)), "vps_frame_width", gofId);
        put_ue(stream, static_cast<uint32_t>(vps.vps_frame_height.at(j)), "vps_frame_height", gofId);
        put_u(stream, vps.vps_map_count_minus1.at(j), 4, "vps_map_count_minus1", gofId);
        if (vps.vps_map_count_minus1.at(j) > 0) {
            put_u(stream, static_cast<uint32_t>(vps.vps_multiple_map_streams_present_flag.at(j)), 1, "vps_multiple_map_streams_present_flag", gofId);
        }
        for (uint8_t i = 1; i <= vps.vps_map_count_minus1.at(j); ++i) {
            const bool multipleMapStreams = vps.vps_multiple_map_streams_present_flag.at(j);
            const bool absoluteCoding = !multipleMapStreams || vps.vps_map_absolute_coding_enabled_flag.at(j).at(i);
            if (multipleMapStreams) {
                put_u(stream, static_cast<uint32_t>(absoluteCoding), 1, "vps_map_absolute_coding_enabled_flag", gofId);
            }
            if (!absoluteCoding) {
                put_ue(stream, vps.vps_map_predictor_index_diff.at(j).at(i), "vps_map_predictor_index_diff", gofId);
            }
        }
        put_u(stream, static_cast<uint32_t>(vps.vps_auxiliary_video_present_flag.at(j)), 1, "vps_auxiliary_video_present_flag", gofId);
        put_u(stream, static_cast<uint32_t>(vps.vps_occupancy_video_present_flag.at(j)), 1, "vps_occupancy_video_present_flag", gofId);
        put_u(stream, static_cast<uint32_t>(vps.vps_geometry_video_present_flag.at(j)), 1, "vps_geometry_video_present_flag", gofId);
        put_u(stream, static_cast<uint32_t>(vps.vps_attribute_video_present_flag.at(j)), 1, "vps_attribute_video_present_flag", gofId);
        if (vps.vps_occupancy_video_present_flag.at(j)) {
            put_u(stream, vps.occupancy_info_.at(j).oi_occupancy_codec_id, 8, "oi_occupancy_codec_id", gofId);
            put_u(stream, vps.occupancy_info_.at(j).oi_lossy_occupancy_compression_threshold, 8, "oi_lossy_occupancy_compression_threshold", gofId);
            put_u(stream, vps.occupancy_info_.at(j).oi_occupancy_2d_bit_depth_minus1, 5, "oi_occupancy_2d_bit_depth_minus1", gofId);
            put_u(stream, vps.occupancy_info_.at(j).oi_occupancy_msb_align_flag, 1, "oi_occupancy_msb_align_flag", gofId);
        }
        if (vps.vps_geometry_video_present_flag.at(j)) {
            put_u(stream, vps.geometry_info_.at(j).gi_geometry_codec_id, 8, "gi_geometry_codec_id", gofId);
            put_u(stream, vps.geometry_info_.at(j).gi_geometry_2d_bit_depth_minus1, 5, "gi_geometry_2d_bit_depth_minus1", gofId);
            put_u(stream, vps.geometry_info_.at(j).gi_geometry_msb_align_flag, 1, "gi_geometry_msb_align_flag", gofId);
            put_u(stream, vps.geometry_info_.at(j).gi_geometry_3d_coordinates_bit_depth_minus1, 5, "gi_geometry_3d_coordinates_bit_depth_minus1", gofId);
            if (vps.vps_auxiliary_video_present_flag.at(j)) {
                put_u(stream, vps.geometry_info_.at(j).gi_auxiliary_geometry_codec_id, 8, "gi_auxiliary_geometry_codec_id", gofId);
            }
        }
        if (vps.vps_attribute_video_present_flag.at(j)) {
            put_u(stream, vps.attribute_info_.at(j).ai_attribute_count, 7, "ai_attribute_count", gofId);
            for (uint8_t i = 0; i < vps.attribute_info_.at(j).ai_attribute_count; ++i) {
                put_u(stream, vps.attribute_info_.at(j).ai_attribute_type_id.at(i), 4, "ai_attribute_type_id", gofId);
                put_u(stream, vps.attribute_info_.at(j).ai_attribute_codec_id.at(i), 8, "ai_attribute_codec_id", gofId);
                if (vps.vps_auxiliary_video_present_flag.at(j)) {
                    put_u(stream, vps.attribute_info_.at(j).ai_auxiliary_attribute_codec_id.at(i), 8, "ai_auxiliary_attribute_codec_id", gofId);
                }
                if (vps.vps_map_count_minus1.at(j) > 0) {
                    put_u(stream, static_cast<uint32_t>(vps.attribute_info_.at(j).ai_attribute_map_absolute_coding_persistence_flag.at(i)), 1,
                          "ai_attribute_map_absolute_coding_persistence_flag", gofId);
                }
                uint8_t d = vps.attribute_info_.at(j).ai_attribute_dimension_minus1.at(i);
                put_u(stream, d, 6, "ai_attribute_dimension_minus1", gofId);
                uint8_t m = 0;
                if (d != 0) {
                    m = vps.attribute_info_.at(j).ai_attribute_dimension_partitions_minus1.at(i);
                    put_u(stream, m, 6, "ai_attribute_dimension_partitions_minus1", gofId);
                }
                // The channel count of a partition is not written when the remaining partitions have one channel each.
                for (uint8_t k = 0; k < m; k++) {
                    uint16_t n = 0;  // inferred when the remaining partitions have one channel each
                    if (k + d != m) {
                        n = vps.attribute_info_.at(j).ai_attribute_partition_channels_minus1.at(i).at(k);
                        put_ue(stream, n, "ai_attribute_partition_channels_minus1", gofId);
                    }
                    d -= n + 1;
                }
                put_u(stream, vps.attribute_info_.at(j).ai_attribute_2d_bit_depth_minus1.at(i), 5, "ai_attribute_2d_bit_depth_minus1", gofId);
                put_u(stream, static_cast<uint32_t>(vps.attribute_info_.at(j).ai_attribute_msb_align_flag.at(i)), 1, "ai_attribute_msb_align_flag", gofId);
            }
        }
    } 

    put_u(stream, static_cast<uint32_t>(vps.vps_extension_present_flag), 1, "vps_extension_present_flag", gofId);
    if (vps.vps_extension_present_flag) {
        put_u(stream, vps.vps_extension_count, 8, "vps_extension_count", gofId);
        if (vps.vps_extension_count > 0) {
            bitstream_t ext;
            uvg_bitstream_init(&ext);
            write_vps_packed_ext_data(&ext, vps, gofId);
            const auto ext_size = static_cast<uint32_t>(uvg_bitstream_tell(&ext) / 8);

            const uint32_t vps_extensions_length_minus1 = 2 + ext_size;
            put_ue(stream, vps_extensions_length_minus1, "vps_extensions_length_minus1", gofId);

            put_u(stream, vps.vps_extension_type, 8, "vps_extension_type", gofId);
            put_u(stream, ext_size, 16, "vps_extension_length", gofId);

            for (uvg_data_chunk* chunk = ext.first; chunk != nullptr; chunk = chunk->next) {
                for (uint32_t i = 0; i < chunk->len; ++i) {
                    put_u(stream, chunk->data[i], 8);
                }
            }
            uvg_bitstream_clear(&ext);
        }
    }
    byte_alignment(stream, gofId);
    return true;
}

void prepareAtlasContext(AtlasContext& atlas) {
    bitstream_t temp_bitstream;
    uvg_bitstream_init(&temp_bitstream);
    uint64_t nal_max_size = 0;
    atlas.atlas_sub_size_ = 1;
    uint64_t previous_bitstream_size = 0;
    uint64_t current_bitstream_size = 0;
    uint64_t current_nal_size = 0;
    atlas.ad_nal_sizes_.clear();
    atlas.ad_nal_precision_ = 0;

    write_nal_hdr(&temp_bitstream, NAL_ASPS, 0, 1);
    write_atlas_seq_parameter_set(&temp_bitstream, atlas);
    current_bitstream_size = uvg_bitstream_tell(&temp_bitstream) / 8;
    current_nal_size = current_bitstream_size - previous_bitstream_size;
    atlas.ad_nal_sizes_.push_back(current_nal_size);
    atlas.atlas_sub_size_ += current_nal_size;
    previous_bitstream_size = current_bitstream_size;
    nal_max_size = std::max(nal_max_size, current_nal_size);

    write_nal_hdr(&temp_bitstream, NAL_AFPS, 0, 1);
    write_atlas_frame_parameter_set(&temp_bitstream, atlas);
    current_bitstream_size = uvg_bitstream_tell(&temp_bitstream) / 8;
    current_nal_size = current_bitstream_size - previous_bitstream_size;
    atlas.ad_nal_sizes_.push_back(current_nal_size);
    atlas.atlas_sub_size_ += current_nal_size;
    previous_bitstream_size = current_bitstream_size;
    nal_max_size = std::max(nal_max_size, current_nal_size);


    if (atlas.aaps_present_flag_) {
        for (size_t i = 0; i < atlas.aaps_.size(); ++i) {
            write_nal_hdr(&temp_bitstream, NAL_AAPS, 0, 1);
            write_atlas_adaptation_parameter_set(&temp_bitstream, atlas.aaps_.at(i), atlas.gof_id_);
            current_bitstream_size = uvg_bitstream_tell(&temp_bitstream) / 8;
            current_nal_size = current_bitstream_size - previous_bitstream_size;
            atlas.ad_nal_sizes_.push_back(current_nal_size);
            atlas.atlas_sub_size_ += current_nal_size;
            previous_bitstream_size = current_bitstream_size;
            nal_max_size = std::max(nal_max_size, current_nal_size);
        }
    }

    for (size_t i = 0; i < atlas.atlas_data_.size(); ++i) {
        write_nal_hdr(&temp_bitstream, atlas.atlas_data_.at(i).nal_unit_type_, 0, 1);
        write_atlas_tile_layer_rbsp(&temp_bitstream, atlas, atlas.atlas_data_.at(i).nal_unit_type_, atlas.atlas_data_.at(i));
        current_bitstream_size = uvg_bitstream_tell(&temp_bitstream) / 8;
        current_nal_size = current_bitstream_size - previous_bitstream_size;
        atlas.ad_nal_sizes_.push_back(current_nal_size);
        atlas.atlas_sub_size_ += current_nal_size;
        nal_max_size = std::max(nal_max_size, current_nal_size);
        previous_bitstream_size = current_bitstream_size;
    }
    const uint32_t nal_precision_minus1 =
        static_cast<uint32_t>(std::min(std::max(static_cast<int>(std::ceil(static_cast<double>(ceilLog2(nal_max_size + 1)) / 8.0)), 1), 8) - 1);
        atlas.ad_nal_precision_ = nal_precision_minus1 + 1;
    atlas.atlas_sub_size_ += 2 * atlas.ad_nal_precision_ + atlas.atlas_data_.size() * atlas.ad_nal_precision_;
    uvg_bitstream_clear(&temp_bitstream);
}

void writeAtlasSubBitstream(bitstream_t* stream, const AtlasContext& atlas, bool include_param_sets) {
    const size_t gofId = atlas.gof_id_;
    const uint32_t nal_precision_in_bits = atlas.ad_nal_precision_ * 8;
    put_u(stream, atlas.ad_nal_precision_ - 1, 3, "ssnh_unit_size_precision_bytes_minus1", gofId);
    put_u(stream, 0, 5, "ssnh_reserved_zero_5bits", gofId);
    if (include_param_sets) {
        put_u(stream, static_cast<uint32_t>(atlas.ad_nal_sizes_.at(0)), nal_precision_in_bits, "ssnu_nal_unit_size", gofId);
        write_nal_hdr(stream, NAL_ASPS, 0, 1);
        write_atlas_seq_parameter_set(stream, atlas);
        put_u(stream, static_cast<uint32_t>(atlas.ad_nal_sizes_.at(1)), nal_precision_in_bits, "ssnu_nal_unit_size", gofId);
        write_nal_hdr(stream, NAL_AFPS, 0, 1);
        write_atlas_frame_parameter_set(stream, atlas);
        if (atlas.aaps_present_flag_) {
            for (size_t i = 0; i < atlas.aaps_.size(); ++i) {
                put_u(stream, static_cast<uint32_t>(atlas.ad_nal_sizes_.at(i + 2)), nal_precision_in_bits, "ssnu_nal_unit_size", gofId);
                write_nal_hdr(stream, NAL_AAPS, 0, 1);
                write_atlas_adaptation_parameter_set(stream, atlas.aaps_.at(i), gofId);
            }
        }
    }
    for (size_t i = 0; i < atlas.atlas_data_.size(); ++i) {
        put_u(stream, static_cast<uint32_t>(atlas.ad_nal_sizes_.at(i + 2 + (atlas.aaps_present_flag_ ? atlas.aaps_.size() : 0))), nal_precision_in_bits, "ssnu_nal_unit_size", gofId);
        write_nal_hdr(stream, atlas.atlas_data_.at(i).nal_unit_type_, 0, 1);
        write_atlas_tile_layer_rbsp(stream, atlas, atlas.atlas_data_.at(i).nal_unit_type_, atlas.atlas_data_.at(i));
    }
    // No end of bitstream NAL unit: no NAL unit may follow it in the atlas sub-bitstream (ISO/IEC 23090-5, 8.4.6.7), while the atlas
    // sub-bitstream continues with the next GOF. TMC2 does not write it either.
}

void writeAtlasParameterSetNals(bitstream_t* stream, const AtlasContext& atlas) {
    const size_t gofId = atlas.gof_id_;
    const uint32_t nal_precision_in_bits = atlas.ad_nal_precision_ * 8;
    put_u(stream, static_cast<uint32_t>(atlas.ad_nal_sizes_.at(0)), nal_precision_in_bits, "ssnu_nal_unit_size", gofId);
    write_nal_hdr(stream, NAL_ASPS, 0, 1);
    write_atlas_seq_parameter_set(stream, atlas);
    put_u(stream, static_cast<uint32_t>(atlas.ad_nal_sizes_.at(1)), nal_precision_in_bits, "ssnu_nal_unit_size", gofId);
    write_nal_hdr(stream, NAL_AFPS, 0, 1);
    write_atlas_frame_parameter_set(stream, atlas);
}

void writeAtlasNal(bitstream_t* stream, const AtlasContext& atlas, size_t index) {
    const size_t gofId = atlas.gof_id_;
    const uint32_t nal_precision_in_bits = atlas.ad_nal_precision_ * 8;
    put_u(stream, static_cast<uint32_t>(atlas.ad_nal_sizes_.at(index + 2 + (atlas.aaps_present_flag_ ? atlas.aaps_.size() : 0))), nal_precision_in_bits, "ssnu_nal_unit_size", gofId);
    write_nal_hdr(stream, atlas.atlas_data_.at(index).nal_unit_type_, 0, 1);
    write_atlas_tile_layer_rbsp(stream, atlas, atlas.atlas_data_.at(index).nal_unit_type_, atlas.atlas_data_.at(index));
}

// End of bitstream NAL unit (not written: see writeAtlasSubBitstream).
void writeAtlasEob(bitstream_t* stream, const AtlasContext& atlas) {
    const size_t gofId = atlas.gof_id_;
    const uint32_t nal_precision_in_bits = atlas.ad_nal_precision_ * 8;
    put_u(stream, 2, nal_precision_in_bits, "ssnu_nal_unit_size", gofId);
    write_nal_hdr(stream, NAL_EOB, 0, 1);
}

std::vector<SerializedUnit> writeV3cUnits(const V3cGof& gof, bool single_param_sets) {
    std::vector<SerializedUnit> units;
    const size_t gofId = gof.gof_id;
    const size_t vps_id = !single_param_sets ? gof.gof_id % 16 : 0;
    const bool emit_param_sets = !single_param_sets || gof.gof_id == 0;
    if (emit_param_sets) {
        units.push_back(create_unit(uvgv3cbitstream::V3C_VPS, [&](bitstream_t* stream) {
            put_u(stream, uvgv3cbitstream::V3C_VPS, 5, "vuh_unit_type", gofId);
            put_u(stream, 0, 27, "vuh_reserved_zero_27bits", gofId);
            writeVps(stream, *gof.vps);
        }));
    }
    units.push_back(create_unit(uvgv3cbitstream::V3C_AD, [&](bitstream_t* stream) {
        write_common_v3c_header(stream, VUT::V3C_AD, vps_id, gofId);
        put_u(stream, 0, 17, "vuh_reserved_zero_17bits", gofId);
        writeAtlasSubBitstream(stream, *gof.atlas, emit_param_sets);
    }));
    units.push_back(create_unit(uvgv3cbitstream::V3C_OVD, [&](bitstream_t* stream) {
        write_common_v3c_header(stream, VUT::V3C_OVD, vps_id, gofId);
        put_u(stream, 0, 17, "vuh_reserved_zero_17bits", gofId);
        uvg_bitstream_copy_bytes(stream, reinterpret_cast<const uint8_t*>(gof.ovd->data()), gof.ovd->size());
    }));
    units.push_back(create_unit(uvgv3cbitstream::V3C_GVD, [&](bitstream_t* stream) {
        write_common_v3c_header(stream, VUT::V3C_GVD, vps_id, gofId);
        put_u(stream, 0, 4, "vuh_map_index", gofId);
        put_u(stream, 0, 1, "vuh_auxiliary_video_flag", gofId);
        put_u(stream, 0, 12, "vuh_reserved_zero_12bits", gofId);
        uvg_bitstream_copy_bytes(stream, reinterpret_cast<const uint8_t*>(gof.gvd->data()), gof.gvd->size());
    }));
    units.push_back(create_unit(uvgv3cbitstream::V3C_AVD, [&](bitstream_t* stream) {
        write_common_v3c_header(stream, VUT::V3C_AVD, vps_id, gofId);
        put_u(stream, 0, 7, "vuh_attribute_index", gofId);
        put_u(stream, 0, 5, "vuh_attribute_partition_index", gofId);
        put_u(stream, 0, 4, "vuh_map_index", gofId);
        put_u(stream, 0, 1, "vuh_auxiliary_video_flag", gofId);
        uvg_bitstream_copy_bytes(stream, reinterpret_cast<const uint8_t*>(gof.avd->data()), gof.avd->size());
    }));
    return units;
}

std::vector<SerializedUnit> writeGSV3cUnits(const V3cGof& gof, bool single_param_sets) {
    std::vector<SerializedUnit> units;
    const size_t gofId = gof.gof_id;
    const size_t vps_id = !single_param_sets ? gof.gof_id % 16 : 0;
    const bool emit_param_sets = !single_param_sets || gof.gof_id == 0;
    if (emit_param_sets) {
        units.push_back(create_unit(uvgv3cbitstream::V3C_VPS, [&](bitstream_t* stream) {
            put_u(stream, uvgv3cbitstream::V3C_VPS, 5, "vuh_unit_type", gofId);
            put_u(stream, 0, 27, "vuh_reserved_zero_27bits", gofId);
            writeVps(stream, *gof.vps);
        }));
    }
    units.push_back(create_unit(uvgv3cbitstream::V3C_AD, [&](bitstream_t* stream) {
        write_common_v3c_header(stream, VUT::V3C_AD, vps_id, gofId);
        put_u(stream, 0, 17, "vuh_reserved_zero_17bits", gofId);
        writeAtlasSubBitstream(stream, *gof.atlas, emit_param_sets);
    }));
    if (!gof.vps->packing_info_.empty()) {
        // Packed mode. When geometry is present as GVD (grouped packing), emit vd[0] as GVD
        // and the remaining packed streams as PVD. Otherwise emit all streams as PVD.
        const bool geo_in_gvd = !gof.vps->vps_geometry_video_present_flag.empty() &&
                                 gof.vps->vps_geometry_video_present_flag.at(0);
        const size_t vd_start = geo_in_gvd ? 1 : 0;
        if (geo_in_gvd) {
            units.push_back(create_unit(uvgv3cbitstream::V3C_GVD, [&](bitstream_t* stream) {
                write_common_v3c_header(stream, VUT::V3C_GVD, vps_id, gofId);
                put_u(stream, 0, 4, "vuh_map_index", gofId);
                put_u(stream, 0, 1, "vuh_auxiliary_video_flag", gofId);
                put_u(stream, 0, 12, "vuh_reserved_zero_12bits", gofId);
                uvg_bitstream_copy_bytes(stream, reinterpret_cast<const uint8_t*>(gof.vd[0]->data()), gof.vd[0]->size());
            }));
        }
        // VUH for PVD: unit_type(5) + vps_id(4) + atlas_id(6) + packed_map_index(8) + reserved(9)
        for (size_t i = vd_start; i < gof.vd.size(); ++i) {
            const size_t pvd_idx = i - vd_start;
            units.push_back(create_unit(uvgv3cbitstream::V3C_PVD, [&, pvd_idx, i](bitstream_t* stream) {
                put_u(stream, static_cast<uint32_t>(V3C_PVD), 5, "vuh_unit_type", gofId);
                put_u(stream, static_cast<uint32_t>(vps_id),  4, "vuh_v3c_parameter_set_id", gofId);
                put_u(stream, 0,                               6, "vuh_atlas_id", gofId);
                put_u(stream, static_cast<uint32_t>(pvd_idx), 8, "vuh_packed_map_index", gofId);
                put_u(stream, 0,                               9, "vuh_reserved_zero_9bits", gofId);
                uvg_bitstream_copy_bytes(stream, reinterpret_cast<const uint8_t*>(gof.vd[i]->data()), gof.vd[i]->size());
            }));
        }
    } else {
        // Unpacked mode: GVD for geometry, individual AVD units for each attribute stream.
        units.push_back(create_unit(uvgv3cbitstream::V3C_GVD, [&](bitstream_t* stream) {
            write_common_v3c_header(stream, VUT::V3C_GVD, vps_id, gofId);
            put_u(stream, 0, 4, "vuh_map_index", gofId);
            put_u(stream, 0, 1, "vuh_auxiliary_video_flag", gofId);
            put_u(stream, 0, 12, "vuh_reserved_zero_12bits", gofId);
            uvg_bitstream_copy_bytes(stream, reinterpret_cast<const uint8_t*>(gof.vd[0]->data()), gof.vd[0]->size());
        }));
        // vuh_attribute_index and vuh_attribute_partition_index for maps 1..19:
        //   map 1           = opacity  (attrIdx=0, partIdx=0)
        //   maps 2..17      = SH partitions 0..15 (attrIdx=1, partIdx=0..15)
        //   map 18          = scale    (attrIdx=2, partIdx=0)
        //   map 19          = rotation (attrIdx=3, partIdx=0)
        constexpr std::array<uint32_t, 19> vuh_attr_idx   = {0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 3};
        constexpr std::array<uint32_t, 19> vuh_attr_part  = {0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 0, 0};
        for (size_t i = 1; i < gof.vd.size(); ++i) {
            units.push_back(create_unit(uvgv3cbitstream::V3C_AVD, [&](bitstream_t* stream) {
                write_common_v3c_header(stream, VUT::V3C_AVD, vps_id, gofId);
                put_u(stream, vuh_attr_idx[i - 1],  7, "vuh_attribute_index",           gofId);
                put_u(stream, vuh_attr_part[i - 1], 5, "vuh_attribute_partition_index", gofId);
                put_u(stream, 0,                    4, "vuh_map_index",                 gofId);
                put_u(stream, 0,                    1, "vuh_auxiliary_video_flag",       gofId);
                uvg_bitstream_copy_bytes(stream, reinterpret_cast<uint8_t*>(gof.vd[i]->data()), gof.vd[i]->size());
            }));
        }
    }

    return units;
}

std::vector<SerializedUnit> writeV3cLdUnits(const V3cGof& gof, const std::vector<nal_info>& ovd_nals, const std::vector<nal_info>& gvd_nals,
                                            const std::vector<nal_info>& avd_nals, bool double_layer, bool single_param_sets) {
    std::vector<SerializedUnit> units;
    const size_t gofId = gof.gof_id;
    const size_t vps_id = gof.gof_id % 16;
    const bool emit_param_sets = !single_param_sets || gof.gof_id == 0;
    if (emit_param_sets) {
        units.push_back(create_unit(uvgv3cbitstream::V3C_VPS, [&](bitstream_t* stream) {
            put_u(stream, uvgv3cbitstream::V3C_VPS, 5, "vuh_unit_type", gofId);
            put_u(stream, 0, 27, "vuh_reserved_zero_27bits", gofId);
            writeVps(stream, *gof.vps);
        }));
    }

    size_t ovd_idx = 4;
    size_t gvd_idx = 4;
    size_t avd_idx = 4;
    for (size_t k = 0; k < gof.n_frames; ++k) {
        units.push_back(create_unit(uvgv3cbitstream::V3C_AD, [&](bitstream_t* stream) {
            write_common_v3c_header(stream, VUT::V3C_AD, vps_id, gofId);
            put_u(stream, 0, 17, "vuh_reserved_zero_17bits", gofId);
            put_u(stream, gof.atlas->ad_nal_precision_ - 1, 3, "ssnh_unit_size_precision_bytes_minus1", gofId);
            put_u(stream, 0, 5, "ssnh_reserved_zero_5bits", gofId);
            if (k == 0 && emit_param_sets) {
                writeAtlasParameterSetNals(stream, *gof.atlas);
            }
            writeAtlasNal(stream, *gof.atlas, k);
        }));
        units.push_back(create_unit(uvgv3cbitstream::V3C_OVD, [&](bitstream_t* stream) {
            write_common_v3c_header(stream, VUT::V3C_OVD, vps_id, gofId);
            put_u(stream, 0, 17, "vuh_reserved_zero_17bits", gofId);
            if (k == 0) {
                for (size_t n = 0; n < 4; n++) {
                    put_u(stream, static_cast<uint32_t>(ovd_nals.at(n).size), 32, "ssnu_nal_unit_size", gofId);
                    uvg_bitstream_copy_bytes(stream, reinterpret_cast<const uint8_t*>(gof.ovd->data() + ovd_nals.at(n).location), ovd_nals.at(n).size);
                }
            }
            put_u(stream, static_cast<uint32_t>(ovd_nals.at(ovd_idx).size), 32, "ssnu_nal_unit_size", gofId);
            uvg_bitstream_copy_bytes(stream, reinterpret_cast<const uint8_t*>(gof.ovd->data() + ovd_nals.at(ovd_idx).location), ovd_nals.at(ovd_idx).size);
        }));
        ovd_idx++;
        units.push_back(create_unit(uvgv3cbitstream::V3C_GVD, [&](bitstream_t* stream) {
            write_common_v3c_header(stream, VUT::V3C_GVD, vps_id, gofId);
            put_u(stream, 0, 4, "vuh_map_index", gofId);
            put_u(stream, 0, 1, "vuh_auxiliary_video_flag", gofId);
            put_u(stream, 0, 12, "vuh_reserved_zero_12bits", gofId);
            if (k == 0) {
                for (size_t n = 0; n < 4; n++) {
                    put_u(stream, static_cast<uint32_t>(gvd_nals.at(n).size), 32, "ssnu_nal_unit_size", gofId);
                    uvg_bitstream_copy_bytes(stream, reinterpret_cast<const uint8_t*>(gof.gvd->data() + gvd_nals.at(n).location), gvd_nals.at(n).size);
                }
            }
            put_u(stream, static_cast<uint32_t>(gvd_nals.at(gvd_idx).size), 32, "ssnu_nal_unit_size", gofId);
            uvg_bitstream_copy_bytes(stream, reinterpret_cast<const uint8_t*>(gof.gvd->data() + gvd_nals.at(gvd_idx).location), gvd_nals.at(gvd_idx).size);
            if (double_layer) {
                put_u(stream, static_cast<uint32_t>(gvd_nals.at(gvd_idx + 1).size), 32, "ssnu_nal_unit_size", gofId);
                uvg_bitstream_copy_bytes(stream, reinterpret_cast<const uint8_t*>(gof.gvd->data() + gvd_nals.at(gvd_idx + 1).location),
                                         gvd_nals.at(gvd_idx + 1).size);
            }
        }));
        gvd_idx += double_layer ? 2 : 1;
        units.push_back(create_unit(uvgv3cbitstream::V3C_AVD, [&](bitstream_t* stream) {
            write_common_v3c_header(stream, VUT::V3C_AVD, vps_id, gofId);
            put_u(stream, 0, 7, "vuh_attribute_index", gofId);
            put_u(stream, 0, 5, "vuh_attribute_partition_index", gofId);
            put_u(stream, 0, 4, "vuh_map_index", gofId);
            put_u(stream, 0, 1, "vuh_auxiliary_video_flag", gofId);
            if (k == 0) {
                for (size_t n = 0; n < 4; n++) {
                    put_u(stream, static_cast<uint32_t>(avd_nals.at(n).size), 32, "ssnu_nal_unit_size", gofId);
                    uvg_bitstream_copy_bytes(stream, reinterpret_cast<const uint8_t*>(gof.avd->data() + avd_nals.at(n).location), avd_nals.at(n).size);
                }
            }
            put_u(stream, static_cast<uint32_t>(avd_nals.at(avd_idx).size), 32, "ssnu_nal_unit_size", gofId);
            uvg_bitstream_copy_bytes(stream, reinterpret_cast<const uint8_t*>(gof.avd->data() + avd_nals.at(avd_idx).location), avd_nals.at(avd_idx).size);
            if (double_layer) {
                put_u(stream, static_cast<uint32_t>(avd_nals.at(avd_idx + 1).size), 32, "ssnu_nal_unit_size", gofId);
                uvg_bitstream_copy_bytes(stream, reinterpret_cast<const uint8_t*>(gof.avd->data() + avd_nals.at(avd_idx + 1).location),
                                         avd_nals.at(avd_idx + 1).size);
            }
        }));
        avd_idx += double_layer ? 2 : 1;
    }
    return units;
}

}  // namespace uvgv3cbitstream
