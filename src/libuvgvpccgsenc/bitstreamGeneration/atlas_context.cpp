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

#include "atlas_context.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "uvgformat/uvgFrame.hpp"

using namespace uvgv3cbitstream;

namespace uvgvpccgs_enc {

atlas_tile_header atlas_context::create_atlas_tile_header(size_t frameIndex, size_t tileIndex) const {
    atlas_tile_header ath;
    ath.ath_no_output_of_prior_atlas_frames_flag = false;
    ath.ath_atlas_frame_parameter_set_id = 0;
    ath.ath_atlas_adaptation_parameter_set_id = static_cast<uint16_t>(frameIndex);
    ath.ath_id = tileIndex;
    ath.ath_type = ATH::I_TILE;
    if (afps_.afps_output_flag_present_flag) {
        ath.ath_atlas_output_flag = false;
    }
    const size_t log2_max_atlas_frm_order_cnt_lsb = asps_.asps_log2_max_atlas_frame_order_cnt_lsb_minus4 + 4;
    ath.ath_atlas_frm_order_cnt_lsb = frameIndex % (static_cast<size_t>(1) << log2_max_atlas_frm_order_cnt_lsb);
    ath.ath_ref_atlas_frame_list_asps_flag = asps_.asps_num_ref_atlas_frame_lists_in_asps > 0;
    if (asps_.asps_num_ref_atlas_frame_lists_in_asps > 1) {
        ath.ath_ref_atlas_frame_list_idx = 0;
    }
    const size_t num_ltr_atlas_frm_entries = 1;
    for (size_t j = 0; j < num_ltr_atlas_frm_entries; j++) {
        ath.ath_additional_afoc_lsb_present_flag.push_back(false);
        if (ath.ath_additional_afoc_lsb_present_flag.back()) {
            ath.ath_additional_afoc_lsb_val.push_back(0);
        }
    }
    if (ath.ath_type != ATH::SKIP_TILE) {
        if (afps_.afps_raw_3d_offset_bit_count_explicit_mode_flag) {
            ath.ath_raw_3d_offset_axis_bit_count_minus1 = uvgvpccgs_enc::p_->raw3dOffsetAxisBitCountMinus1;
        }
    }
    return ath;
}

atlas_tile_data_unit atlas_context::create_atlas_tile_data_unit(const std::shared_ptr<uvgvpccgs_enc::FrameContext>& frameUVG) const {
    atlas_tile_data_unit atdu;
    for (size_t patch_index = 0; patch_index < (frameUVG->sortedPatchListGS).size(); ++patch_index) {
        const uvgvpccgs_enc::Patch& patchUVG = (frameUVG->sortedPatchListGS)[patch_index];
        patch_information_data pid;
        pid.atdu_patch_mode = APM::I_RAW;
        raw_patch_data_unit& rpdu = pid.raw_patch_data_unit_;
        rpdu.rpdu_patch_in_auxiliary_video_flag = false;
        rpdu.rpdu_2d_pos_x = patchUVG.PosX_;
        rpdu.rpdu_2d_pos_y = patchUVG.PosY_;
        rpdu.rpdu_2d_size_x_minus1 = patchUVG.width_ - 1;
        rpdu.rpdu_2d_size_y_minus1 = patchUVG.height_ - 1;
        // Offset in units of 2^RawShift (V3C eq. 25/26): the 2D bit depth, or geo3D - 1 - bit count in explicit mode.
        const size_t rawShift = afps_.afps_raw_3d_offset_bit_count_explicit_mode_flag
                                    ? uvgvpccgs_enc::p_->geoPrecisionInput - 1 - uvgvpccgs_enc::p_->raw3dOffsetAxisBitCountMinus1
                                    : uvgvpccgs_enc::p_->encoder2Dbitdepth;
        rpdu.rpdu_3d_offset_u = patchUVG.origin_[0] >> rawShift;
        rpdu.rpdu_3d_offset_v = patchUVG.origin_[1] >> rawShift;
        rpdu.rpdu_3d_offset_d = patchUVG.origin_[2] >> rawShift;
        rpdu.rpdu_points_minus1 = patchUVG.point_indices_.size() - 1;
        // rdpu_vpcc_gs_extension
        rpdu.rpdu_sh_bitdepth_delta = patchUVG.shBitdepthDelta_;

        atdu.patch_information_data_.push_back(pid);
    }

    patch_information_data end_patch;
    end_patch.atdu_patch_mode = APM::I_END;
    atdu.patch_information_data_.push_back(end_patch);
    return atdu;
}

atlas_tile_layer_rbsp atlas_context::create_atlas_tile_layer_rbsp(size_t frameIndex, size_t tileIndex,
                                                                  const std::shared_ptr<uvgvpccgs_enc::FrameContext>& frameUVG) {
    atlas_tile_layer_rbsp rbsp;
    rbsp.ath_ = create_atlas_tile_header(frameIndex, tileIndex);
    rbsp.atdu_ = create_atlas_tile_data_unit(frameUVG);
    return rbsp;
}

atlas_frame_tile_information atlas_context::create_atlas_frame_tile_information() const {
    const size_t num_partitions_in_atlas_frame = 1;
    atlas_frame_tile_information afti;
    afti.afti_single_tile_in_atlas_frame_flag = true;
    if (!afti.afti_single_tile_in_atlas_frame_flag) {
        afti.afti_uniform_partition_spacing_flag = false;
        if (!afti.afti_uniform_partition_spacing_flag) {
            afti.afti_num_partition_columns_minus1 = 0;
            afti.afti_num_partition_rows_minus1 = 0;
        }
        afti.afti_single_partition_per_tile_flag = false;
        if (!afti.afti_single_partition_per_tile_flag) {
            afti.afti_num_tiles_in_atlas_frame_minus1 = 0;
        } else {
            afti.afti_num_tiles_in_atlas_frame_minus1 = num_partitions_in_atlas_frame - 1;
        }
    } else {
        afti.afti_num_tiles_in_atlas_frame_minus1 = 0;
        afti.afti_single_partition_per_tile_flag = false;
        afti.afti_uniform_partition_spacing_flag = false;
    }
    if (asps_.asps_auxiliary_video_enabled_flag) {
        afti.afti_auxiliary_video_tile_row_width_minus1 = 0;
        afti.afti_auxiliary_video_tile_row_height.resize(afti.afti_num_tiles_in_atlas_frame_minus1 + 1, 0);
    }
    afti.afti_signalled_tile_id_flag = false;
    if (afti.afti_signalled_tile_id_flag) {
        afti.afti_signalled_tile_id_length_minus1 = 0;
        afti.afti_tile_id.resize(afti.afti_num_tiles_in_atlas_frame_minus1 + 1, 0);
    }
    return afti;
}

atlas_frame_parameter_set atlas_context::create_atlas_frame_parameter_set() {
    atlas_frame_parameter_set afps;
    afps.afps_atlas_frame_parameter_set_id = 0;
    afps.afps_atlas_sequence_parameter_set_id = 0;
    afps.afti = create_atlas_frame_tile_information();
    afps.afps_output_flag_present_flag = false;
    afps.afps_num_ref_idx_default_active_minus1 = 0;
    afps.afps_additional_lt_afoc_lsb_len = 0;
    afps.afps_lod_mode_enabled_flag = false;
    afps.afps_raw_3d_offset_bit_count_explicit_mode_flag = uvgvpccgs_enc::p_->patchMerging;
    afps.afps_extension_present_flag = true;
    afps.afps_miv_extension_present_flag = false;
    afps.afps_vdmc_extension_present_flag = false;
    afps.afps_extension_6bits = 0;
    return afps;
}

atlas_sequence_parameter_set atlas_context::create_atlas_sequence_parameter_set(const std::shared_ptr<uvgvpccgs_enc::GOF>& gofUVG) {
    atlas_sequence_parameter_set asps;
    asps.asps_atlas_sequence_parameter_set_id = 0;
    asps.asps_frame_width = uvgvpccgs_enc::p_->mapWidth;
    asps.asps_frame_height = gofUVG->mapHeightGOF;
    asps.asps_geometry_3d_bit_depth_minus1 = uvgvpccgs_enc::p_->geoPrecisionInput - 1;
    asps.asps_geometry_2d_bit_depth_minus1 = uvgvpccgs_enc::p_->encoder2Dbitdepth - 1;
    asps.asps_log2_max_atlas_frame_order_cnt_lsb_minus4 = 0;
    asps.asps_max_dec_atlas_frame_buffering_minus1 = 0;
    asps.asps_long_term_ref_atlas_frames_flag = false;
    asps.asps_num_ref_atlas_frame_lists_in_asps = 1;

    ref_list_struct refs;
    refs.num_ref_entries = 1;
    for (size_t i = 0; i < refs.num_ref_entries; ++i) {
        refs.st_ref_atlas_frame_flag.push_back(!asps.asps_long_term_ref_atlas_frames_flag);
        if (refs.st_ref_atlas_frame_flag.at(i)) {
            refs.abs_delta_afoc_st.push_back(1);
            if (refs.abs_delta_afoc_st.at(i) > 0) {
                refs.straf_entry_sign_flag.push_back(true);
            }
        }
    }
    asps.ref_lists.push_back(refs);

    asps.asps_use_eight_orientations_flag = false;
    asps.asps_extended_projection_enabled_flag = false;
    asps.asps_normal_axis_limits_quantization_enabled_flag = false;
    asps.asps_normal_axis_max_delta_value_enabled_flag = false;
    asps.asps_patch_precedence_order_flag = false;
    asps.asps_log2_patch_packing_block_size = 0;
    asps.asps_patch_size_quantizer_present_flag = false;
    asps.asps_map_count_minus1 = 0;
    asps.asps_pixel_deinterleaving_enabled_flag = false;
    asps.asps_raw_patch_enabled_flag = true;
    asps.asps_eom_patch_enabled_flag = false;
    asps.asps_plr_enabled_flag = false;
    asps.asps_vui_parameters_present_flag = false;
    asps.asps_extension_present_flag = false;
    asps.asps_vpcc_extension_present_flag = false;
    asps.asps_miv_extension_present_flag = false;
    asps.asps_miv_2_extension_present_flag = false;
    asps.asps_vdmc_extension_present_flag = false;
    asps.asps_extension_4bits = 0;
    asps.asps_vpcc_remove_duplicate_point_enabled_flag = false;
    return asps;
}

atlas_adaptation_parameter_set atlas_context::create_atlas_adaptation_parameter_set(const std::shared_ptr<uvgvpccgs_enc::GOF>& gofUVG, const uint8_t frame_id) {
    atlas_adaptation_parameter_set aaps;
    uvgformat::AdaptMeta& adaptMeta = gofUVG->frames[frame_id]->uvgframe->adaptMeta;
    aaps.aaps_atlas_adaptation_parameter_set_id = frame_id;
    aaps.aaps_extension_present_flag = true;
    aaps.aaps_vpcc_extension_present_flag = false;
    aaps.aaps_vpcc_gs_extension_present_flag = true;
    aaps.aaps_extension_6bits = 0;
    aaps.aaps_extension_data_flag = false;
    // aaps_vpcc_extension
    // aaps_vpcc_gs_extension
    aaps.aaps_vpcc_gs_dequantization_present_flag = true;
    aaps.aaps_vpcc_gs_adaptive_quantization_enable_flag = !adaptMeta.shBitDepthDelta.empty();
    aaps.aaps_vpcc_gs_sh_mapping_present_flag = true;
    aaps.aaps_vpcc_gs_sh_prediction_enable_flag = false;
    aaps.aaps_vpcc_gs_sh_transform_present_flag = false;
    aaps.aaps_vpcc_gs_scale_transform_present_flag = false;
    aaps.aaps_vpcc_gs_data_arrangement_method = uvgvpccgs_enc::p_->rawPatchDataArrangementMethod;
    aaps.aaps_vpcc_gs_linear_opacity_flag = false;
    // gs_dequantization
    aaps.gsd_dequantization_method_type = 0;
    aaps.gsd_geo_min_position = {
        static_cast<float>(adaptMeta.geoBounds[0].first),
        static_cast<float>(adaptMeta.geoBounds[1].first),
        static_cast<float>(adaptMeta.geoBounds[2].first)};
    aaps.gsd_geo_max_position = {
        static_cast<float>(adaptMeta.geoBounds[0].second),
        static_cast<float>(adaptMeta.geoBounds[1].second),
        static_cast<float>(adaptMeta.geoBounds[2].second)};
    aaps.gsd_rotation_present_flag = true;
    aaps.gsd_rotation_same_min_max_flag = false;
    aaps.gsd_rot_quaternion_representation_type_flag = false;
    aaps.gsd_min_rotation = {
        static_cast<float>(adaptMeta.attrBounds["rotation_x"].first), 
        static_cast<float>(adaptMeta.attrBounds["rotation_y"].first), 
        static_cast<float>(adaptMeta.attrBounds["rotation_z"].first), 
        static_cast<float>(adaptMeta.attrBounds["rotation_w"].first)};
    aaps.gsd_max_rotation = {
        static_cast<float>(adaptMeta.attrBounds["rotation_x"].second), 
        static_cast<float>(adaptMeta.attrBounds["rotation_y"].second), 
        static_cast<float>(adaptMeta.attrBounds["rotation_z"].second),
        static_cast<float>(adaptMeta.attrBounds["rotation_w"].second)};
    aaps.gsd_scale_present_flag = true;
    aaps.gsd_scale_same_min_max_flag = false;
    aaps.gsd_min_scale = {
        static_cast<float>(adaptMeta.attrBounds["scale_0"].first),
        static_cast<float>(adaptMeta.attrBounds["scale_1"].first),
        static_cast<float>(adaptMeta.attrBounds["scale_2"].first)};
    aaps.gsd_max_scale = {
        static_cast<float>(adaptMeta.attrBounds["scale_0"].second),
        static_cast<float>(adaptMeta.attrBounds["scale_1"].second),
        static_cast<float>(adaptMeta.attrBounds["scale_2"].second)};
    aaps.gsd_scale_multiple_regions_enable_flag = !adaptMeta.scaleRegions.transitionPoints[0].empty();
    if (aaps.gsd_scale_multiple_regions_enable_flag) {
        aaps.gsd_scale_same_num_quant_regions_flag = false;
        for (size_t ch = 0; ch < 3; ++ch) {
            const auto& tp = adaptMeta.scaleRegions.transitionPoints[ch];
            const auto& steps = adaptMeta.scaleRegions.stepSizes[ch];
            aaps.gsd_scale_num_quant_regions_minus1[ch] = static_cast<uint8_t>(tp.size());
            std::vector<uint32_t> deltas;
            for (size_t m = 0; m < tp.size(); ++m) {
                deltas.push_back(static_cast<uint32_t>(m == 0 ? tp[m] : tp[m] - tp[m - 1]));
            }
            aaps.gsd_scale_quant_region_transition_point_delta.push_back(std::move(deltas));
            std::vector<float> stepsF(steps.begin(), steps.end());
            aaps.gsd_scale_region_step_size.push_back(std::move(stepsF));
        }
    }
    aaps.gsd_opacity_present_flag = true;
    aaps.gsd_min_opacity = static_cast<float>(adaptMeta.attrBounds["opacity"].first);
    aaps.gsd_max_opacity = static_cast<float>(adaptMeta.attrBounds["opacity"].second);
    aaps.gsd_opacity_multiple_regions_enable_flag = !adaptMeta.opacityRegions.transitionPoints.empty();
    if (aaps.gsd_opacity_multiple_regions_enable_flag) {
        const auto& tp = adaptMeta.opacityRegions.transitionPoints;
        const auto& steps = adaptMeta.opacityRegions.stepSizes;
        aaps.gsd_opacity_num_quant_regions_minus1 = static_cast<uint8_t>(tp.size());
        for (size_t m = 0; m < tp.size(); ++m) {
            aaps.gsd_opacity_quant_region_transition_point_delta.push_back(
                static_cast<uint32_t>(m == 0 ? tp[m] : tp[m] - tp[m - 1]));
        }
        for (double s : steps) {
            aaps.gsd_opacity_region_step_size.push_back(static_cast<float>(s));
        }
    }
    aaps.gsd_sh_present_flag = true;
    aaps.gsd_sh_multiple_regions_enable_flag = !adaptMeta.shRegions.empty();
    aaps.gsd_sh_same_min_max_flag = false;
    aaps.aaps_vpcc_gs_sh_bands_count = static_cast<uint8_t>(1 + adaptMeta.shAcBandCount);
    aaps.aaps_vpcc_gs_sh_num_chan = {};
    for (size_t i = 0; i < aaps.aaps_vpcc_gs_sh_bands_count; ++i) {
        aaps.aaps_vpcc_gs_sh_num_chan.push_back(3);
        std::vector<float> min_sh_chan = {};
        std::vector<float> max_sh_chan = {};
        std::vector<uint8_t> num_quant_regions_minus1_chan = {};
        std::vector<std::vector<uint32_t>> tp_delta_chan = {};
        std::vector<std::vector<float>> step_size_chan = {};
        for (size_t chan = 0; chan < aaps.aaps_vpcc_gs_sh_num_chan.back(); ++chan) {
            const std::string key = "SH" + std::to_string(i) + "_" + std::to_string(chan);
            min_sh_chan.push_back(static_cast<float>(adaptMeta.attrBounds.at(key).first));
            max_sh_chan.push_back(static_cast<float>(adaptMeta.attrBounds.at(key).second));
            // Transition points as deltas; the step size of the last region is derived by the decoder.
            std::vector<uint32_t> deltas;
            std::vector<float> steps;
            const auto regions = adaptMeta.shRegions.find(key);
            if (regions != adaptMeta.shRegions.end()) {
                const auto& tp = regions->second.transitionPoints;
                for (size_t m = 0; m < tp.size(); ++m) {
                    deltas.push_back(static_cast<uint32_t>(m == 0 ? tp[m] : tp[m] - tp[m - 1]));
                    steps.push_back(static_cast<float>(regions->second.stepSizes[m]));
                }
            }
            num_quant_regions_minus1_chan.push_back(static_cast<uint8_t>(deltas.size()));
            tp_delta_chan.push_back(std::move(deltas));
            step_size_chan.push_back(std::move(steps));
        }
        aaps.gsd_min_sh.push_back(min_sh_chan);
        aaps.gsd_max_sh.push_back(max_sh_chan);
        aaps.gsd_sh_num_quant_regions_minus1.push_back(num_quant_regions_minus1_chan);
        aaps.gsd_sh_quant_region_transition_point_delta.push_back(std::move(tp_delta_chan));
        aaps.gsd_sh_region_step_size.push_back(std::move(step_size_chan));
    }
    if (aaps.gsd_sh_multiple_regions_enable_flag) {
        // Values shared by all bands and channels are signalled once (first band and channel).
        const auto allSame = [&](const auto& table) {
            for (const auto& band : table) {
                for (const auto& chan : band) {
                    if (chan != table.front().front()) return false;
                }
            }
            return true;
        };
        aaps.gsd_sh_same_num_quant_regions_flag = allSame(aaps.gsd_sh_num_quant_regions_minus1);
        if (aaps.gsd_sh_same_num_quant_regions_flag) {
            aaps.gsd_sh_same_quant_region_transition_point_flag = allSame(aaps.gsd_sh_quant_region_transition_point_delta);
            aaps.gsd_sh_same_region_step_size_flag = allSame(aaps.gsd_sh_region_step_size);
        }
    }

    // uint8_t gsd_num_bits_for_transition_point = 0;
    // std::vector<std::vector<std::vector<uint8_t>>> gsd_sh_quant_region_transition_point_delta = {};
    // std::vector<std::vector<std::vector<float>>> gsd_sh_region_step_size = {};
    // // gs_sh_mapping
    // Coded SH components: interleaved order (SH<band>_<channel>), or the explicit mapping table of the adaptation
    // (AC sorted by std). interleaveSH only describes the order of the f_rest_* fields in the input PLY.
    aaps.gshm_sh_explicit_mapping_flag = !adaptMeta.shMappingTable.empty();
    if (aaps.gshm_sh_explicit_mapping_flag) {
        aaps.gshm_total_coded_components_minus1 = static_cast<uint8_t>(adaptMeta.shMappingTable.size() - 1);
        aaps.gshm_sh_mapping_table.assign(adaptMeta.shMappingTable.begin(), adaptMeta.shMappingTable.end());
    }
    aaps.aaps_vpcc_gs_sh_transform_present_flag = adaptMeta.shTransformSignalled;
    if (aaps.aaps_vpcc_gs_sh_transform_present_flag) {
        aaps.gsht_tr_row_num_groups = static_cast<uint8_t>(adaptMeta.shKltAcGroups.size());
        aaps.gsht_dimension_reduction_enable_flag = false;
        for (const auto& group : adaptMeta.shKltAcGroups) {
            aaps.gsht_tr_row_size_minus1.push_back(static_cast<uint8_t>(group.bandIndices.size() - 1));
            aaps.gsht_tr_row_group_idx.emplace_back(group.bandIndices.begin(), group.bandIndices.end());
            aaps.gsht_klt_flag.push_back(true);
            aaps.gsht_tr_row_type.push_back(0);
            // FDIS d20 (TMC2 release-28.1, issues 393 and 398): gsht_klt[m][n] is the transpose of the forward matrix
            // (eigvec[output][input]), and an AC group carries the 17.5 inverse scaling in its coefficients. The DC
            // PCA group {0} already has its scaling in eigvec.
            const size_t fullSize = group.bandIndices.size() * 3;
            const bool isDcGroup = (group.bandIndices.size() == 1 && group.bandIndices[0] == 0);
            const double coeffScale = isDcGroup ? 1.0 : 17.5;
            std::vector<std::vector<float>> eigvecF(fullSize, std::vector<float>(fullSize));
            for (size_t m = 0; m < fullSize; ++m) {
                for (size_t n = 0; n < fullSize; ++n) {
                    eigvecF[m][n] = static_cast<float>(group.eigvec[n][m] * coeffScale);
                }
            }
            aaps.gsht_klt.push_back(std::move(eigvecF));
            aaps.gsht_klt_std_dev.emplace_back(group.sigma.begin(), group.sigma.end());
            aaps.gsht_klt_mean.emplace_back(group.mean.begin(), group.mean.end());
        }
        // BT.709 (type 3) for every band outside a KLT group (TMC2 GS data-adaptive mode).
        aaps.gsht_tr_col_type.assign(aaps.aaps_vpcc_gs_sh_bands_count, 3);
    } else {
        aaps.gsht_tr_row_num_groups = 0;
    }

    aaps.aaps_vpcc_gs_scale_transform_present_flag = adaptMeta.scalePowerTransformUsed;
    if (aaps.aaps_vpcc_gs_scale_transform_present_flag) {
        aaps.gsst_scale_same_scaling_flag = true;
        aaps.gsst_scale_same_power_transform_flag = true;
        aaps.gsst_scale_scaling = {1.0f, 1.0f, 1.0f};
        aaps.gsst_scale_power = {
            static_cast<float>(adaptMeta.scalePower[0]),
            static_cast<float>(adaptMeta.scalePower[1]),
            static_cast<float>(adaptMeta.scalePower[2])};
    }

    aaps.aaps_vpcc_gs_geometry_prediction_present_flag = uvgvpccgs_enc::p_->enableGeometryPrediction;
    if (aaps.aaps_vpcc_gs_geometry_prediction_present_flag) {
        aaps.gsgp_enable_flag = true;
        aaps.gsgp_segment_size_minus1 = static_cast<uint32_t>(uvgvpccgs_enc::p_->geometryPredictionSegmentSize - 1);
    }
    return aaps;
}

void atlas_context::initialize_atlas_context(const std::shared_ptr<uvgvpccgs_enc::GOF>& gofUVG) {
    gof_id_ = gofUVG->gofId;
    asps_ = create_atlas_sequence_parameter_set(gofUVG);
    afps_ = create_atlas_frame_parameter_set();
    aaps_present_flag_ = true;
    for (size_t frame_index = 0; frame_index < gofUVG->nbFrames; ++frame_index) {
        auto& frameUVG = gofUVG->frames[frame_index];
        aaps_.push_back(create_atlas_adaptation_parameter_set(gofUVG, frame_index));
        const size_t tile_index = 0;
        // When sharing one VPS across all GOFs, AFOC must be globally unique so the
        // decoder can distinguish frames from different GOFs within the shared context.
        const size_t afoc_index = p_->singleParamSets ? gof_id_ * gofUVG->nbFrames + frame_index : frame_index;
        atlas_data_.push_back(create_atlas_tile_layer_rbsp(afoc_index, tile_index, frameUVG));
    }
    prepareAtlasContext(*this);
}

}  // namespace uvgvpccgs_enc
