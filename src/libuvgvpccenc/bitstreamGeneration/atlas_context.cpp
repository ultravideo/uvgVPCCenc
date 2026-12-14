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
#include <bit>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <ostream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>
#include "const_defs.h"
#include "utils/types.hpp"
#include "uvgutils/log.hpp"
#include "uvgutils/utils.hpp"

using namespace uvgv3cbitstream;

atlas_tile_header atlas_context::create_atlas_tile_header(size_t frameIndex, size_t tileIndex, const std::shared_ptr<uvgvpcc_enc::FrameContext>& frameUVG) const {
    atlas_tile_header ath;
    ath.ath_no_output_of_prior_atlas_frames_flag = false;
    ath.ath_atlas_frame_parameter_set_id = 0;
    ath.ath_atlas_adaptation_parameter_set_id = 0;
    ath.ath_id = tileIndex;
    if(frameUVG->frameType == uvgvpcc_enc::FrameType::I) {
        ath.ath_type = ATH::I_TILE;
    } else if(frameUVG->frameType == uvgvpcc_enc::FrameType::P) {
        ath.ath_type = ATH::P_TILE;
    } else {
        assert(false && "Unexpected frame type");
    }
    assert(ath.ath_type == ATH::I_TILE || ath.ath_type == ATH::P_TILE);    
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
        if (asps_.asps_normal_axis_limits_quantization_enabled_flag) {
            ath.ath_pos_min_d_quantizer = static_cast<uint8_t>(std::log2(uvgvpcc_enc::p_->minLevel));
            if (asps_.asps_normal_axis_max_delta_value_enabled_flag) {
                ath.ath_pos_delta_max_d_quantizer = static_cast<uint8_t>(std::log2(uvgvpcc_enc::p_->minLevel));
            }
        }
        const size_t geometry_nominal_2d_bitdepth = 8;
        if (afps_.afps_raw_3d_offset_bit_count_explicit_mode_flag) {
            ath.ath_raw_3d_offset_axis_bit_count_minus1 = uvgvpcc_enc::p_->geoBitDepthInput + 1 - geometry_nominal_2d_bitdepth - 1;
        }
        if (ath.ath_type == ATH::P_TILE && num_ltr_atlas_frm_entries > 1) {
            ath.ath_num_ref_idx_active_override_flag = false;
            if (ath.ath_num_ref_idx_active_override_flag) {
                ath.ath_num_ref_idx_active_minus1 = 0;
            }
        }
    }
    return ath;
}


patch_data_unit atlas_context::create_patch_data_unit(const uvgvpcc_enc::Patch& patchUVG, const size_t& min_level) const {
    // The encoder does not scale the patches (afps_lod_mode_enabled_flag is false), so the level of detail is always 1
    const size_t level_of_detail_x = 1;
    const size_t level_of_detail_y = 1;
    
    patch_data_unit pdu;
    pdu.pdu_2d_pos_x = patchUVG.omPPPosX_;
    pdu.pdu_2d_pos_y = patchUVG.omPPPosY_;

    // Patch size of a swapped patch (pdu_orientation_index 1, the patch is rotated by 90 degrees on the map): size x is the width of the
    // patch along its own tangent axis U (widthInPPBlk_), before the rotation, so on the map it is the height of the patch. TMC2 does the
    // same: its encoder writes sizeU0 (PCCEncoder.cpp) and its decoder places the patch with the swap (PCCPatch::patch2Canvas), as does
    // uvgVPCCdec. ISO/IEC 23090-5 describes TilePatch2dSizeX as the width of the patch bounding box in the atlas, and uses it along the
    // atlas x axis in the block to patch map and in the constraint PosX + SizeX <= horizontal limit. A decoder following this text
    // literally would see a transposed bounding box for the swapped patches. Open question, shared with TMC2.
    pdu.pdu_2d_size_x_minus1 = patchUVG.widthInPPBlk_ - 1;
    pdu.pdu_2d_size_y_minus1 = patchUVG.heightInPPBlk_ - 1;

    pdu.pdu_3d_offset_u = patchUVG.posU_;
    pdu.pdu_3d_offset_v = patchUVG.posV_;
    // Suspicious: for a far projection (projection_id 3 to 5, projectionMode_ 1), posD_ is the maximum depth of the patch and is written
    // as is, as TMC2 does (offset D1 / minLevel, the decoder computes D1 = offset * minLevel for every projection). The ISO/IEC
    // 23090-5 text available (2020 edition, eq. 32) instead derives the offset of these projections as
    // (Max3DCoordinate - pdu_3d_offset_d) << ath_pos_delta_max_d_quantizer. TMC2 and uvgVPCCdec ignore it. To check against the published
    // edition before any change: following eq. 32 would break the decoding by TMC2.
    pdu.pdu_3d_offset_d = (patchUVG.posD_ / min_level);
    if(uvgvpcc_enc::p_->swapPPI) {
        pdu.pdu_projection_id = (toIndex(patchUVG.patchPpi_) + 3) % 6;
    } else {
        pdu.pdu_projection_id = toIndex(patchUVG.patchPpi_);
    }
    pdu.pdu_orientation_index = static_cast<size_t>(patchUVG.axisSwap_);

    if (afps_.afps_lod_mode_enabled_flag) {
        pdu.pdu_lod_enabled_flag = (level_of_detail_x > 1 || level_of_detail_y > 1);
        if (pdu.pdu_lod_enabled_flag) {
            pdu.pdu_lod_scale_x_minus1 = 0;
            pdu.pdu_lod_scale_y_idc = 0;
        }
    }
    return pdu;
}

inter_patch_data_unit atlas_context::create_inter_patch_data_unit(const uvgvpcc_enc::Patch& patchUVG, const uvgvpcc_enc::Patch& refPatchUVG, const size_t& min_level,atlas_tile_header& ath, const size_t& actualRefIdx, const size_t& predictorIdx) const {
    inter_patch_data_unit ipdu;

    if (ath.ath_num_ref_idx_active_override_flag) {
        ipdu.ipdu_ref_index = 0; 
    }
    ipdu.ipdu_patch_index = static_cast<int64_t>(actualRefIdx) - static_cast<int64_t>(predictorIdx);

    ipdu.ipdu_2d_pos_x = static_cast<int64_t>(patchUVG.omPPPosX_) - static_cast<int64_t>(refPatchUVG.omPPPosX_);
    ipdu.ipdu_2d_pos_y = static_cast<int64_t>(patchUVG.omPPPosY_) - static_cast<int64_t>(refPatchUVG.omPPPosY_);
    ipdu.ipdu_2d_delta_size_x = static_cast<int64_t>(patchUVG.widthInPPBlk_) - static_cast<int64_t>(refPatchUVG.widthInPPBlk_);
    ipdu.ipdu_2d_delta_size_y = static_cast<int64_t>(patchUVG.heightInPPBlk_) - static_cast<int64_t>(refPatchUVG.heightInPPBlk_);

    ipdu.ipdu_3d_offset_u = static_cast<int64_t>(patchUVG.posU_) - static_cast<int64_t>(refPatchUVG.posU_);
    ipdu.ipdu_3d_offset_v = static_cast<int64_t>(patchUVG.posV_) - static_cast<int64_t>(refPatchUVG.posV_);
    
    int64_t currentPosD = patchUVG.posD_ / min_level;
    int64_t refPosD = refPatchUVG.posD_ / min_level;
    ipdu.ipdu_3d_offset_d = currentPosD - refPosD;

    return ipdu;
}

atlas_tile_data_unit atlas_context::create_atlas_tile_data_unit(
    const std::shared_ptr<uvgvpcc_enc::FrameContext>& frameUVG,
    atlas_tile_header& ath) const {
    
    assert(ath.ath_type == ATH::I_TILE || ath.ath_type == ATH::P_TILE);
    atlas_tile_data_unit atdu;
    const size_t min_level = static_cast<size_t>(std::pow(2., ath.ath_pos_min_d_quantizer));

    const auto& gof = frameUVG->gof.lock();
    // Position of the frame in its GOF. A GOF starts at a multiple of sizeGOF, and the last GOF of a sequence can hold fewer frames.
    const size_t currentFrameIndex = frameUVG->frameId % uvgvpcc_enc::p_->sizeGOF;
    const std::shared_ptr<uvgvpcc_enc::FrameContext>& refFrameUVG = 
        (currentFrameIndex > 0) ? gof->frames[currentFrameIndex - 1] : gof->frames[0];
    
    // Final position, in the patch list of the previous frame, of each patch position at matching time (Patch::matchingIndex_): the
    // packing reorders the lists after the matching and the discarded patches are removed, so bestMatchIdx is a matching-time position.
    std::vector<size_t> refIdxOfMatchingIdx;
    if (ath.ath_type == ATH::P_TILE) {
        for (size_t refIdx = 0; refIdx < refFrameUVG->patchList->size(); ++refIdx) {
            const size_t matchingIdx = (*refFrameUVG->patchList)[refIdx].matchingIndex_;
            if (matchingIdx == uvgvpcc_enc::INVALID_PATCH_INDEX) {
                continue;
            }
            if (matchingIdx >= refIdxOfMatchingIdx.size()) {
                refIdxOfMatchingIdx.resize(matchingIdx + 1, uvgvpcc_enc::INVALID_PATCH_INDEX);
            }
            refIdxOfMatchingIdx[matchingIdx] = refIdx;
        }
    }

    int64_t predictorIdx = 0;
    for (size_t patch_index = 0; patch_index < (*frameUVG->patchList).size(); ++patch_index) {
        const uvgvpcc_enc::Patch& patchUVG = (*frameUVG->patchList)[patch_index];
        patch_information_data pid;

        // A patch of a P tile matched with a patch of the previous frame is coded as an inter patch, as in TMC2: the patches of the
        // chains spanning the GOF (P_INTER) and the other matched patches, packed intra. An inter patch takes the projection and the
        // orientation of its reference, so a matched patch packed with another orientation stays intra.
        size_t refIdx = uvgvpcc_enc::INVALID_PATCH_INDEX;
        if (patchUVG.patchType != uvgvpcc_enc::PatchType::I_INTRA && patchUVG.bestMatchIdx < refIdxOfMatchingIdx.size()) {
            refIdx = refIdxOfMatchingIdx[patchUVG.bestMatchIdx];
            if (refIdx != uvgvpcc_enc::INVALID_PATCH_INDEX) {
                const uvgvpcc_enc::Patch& refPatchUVG = (*refFrameUVG->patchList)[refIdx];
                if (refPatchUVG.patchPpi_ != patchUVG.patchPpi_ || refPatchUVG.axisSwap_ != patchUVG.axisSwap_) {
                    refIdx = uvgvpcc_enc::INVALID_PATCH_INDEX;
                }
            }
        }
        assert(patchUVG.patchType != uvgvpcc_enc::PatchType::P_INTER || refIdx != uvgvpcc_enc::INVALID_PATCH_INDEX);

        if (patchUVG.patchType == uvgvpcc_enc::PatchType::I_INTRA) {
            pid.atdu_patch_mode = APM::I_INTRA;
            pid.patch_data_unit_ = create_patch_data_unit(patchUVG, min_level);
        } else if (refIdx == uvgvpcc_enc::INVALID_PATCH_INDEX) {
            pid.atdu_patch_mode = APM::P_INTRA;
            pid.patch_data_unit_ = create_patch_data_unit(patchUVG, min_level);
        } else {
            pid.atdu_patch_mode = APM::P_INTER;
            const uvgvpcc_enc::Patch& refPatchUVG = (*refFrameUVG->patchList)[refIdx];
            pid.inter_patch_data_unit_ = create_inter_patch_data_unit(patchUVG, refPatchUVG, min_level, ath, refIdx, predictorIdx);
            predictorIdx = static_cast<int64_t>(refIdx) + 1;
        }
        atdu.patch_information_data_.push_back(pid);
    }

    patch_information_data end_patch;
    if (ath.ath_type == ATH::I_TILE) {
        end_patch.atdu_patch_mode = APM::I_END;
    } else if(ath.ath_type == ATH::P_TILE) {
        end_patch.atdu_patch_mode = APM::P_END;
    } else {
        assert(false);
    }
    atdu.patch_information_data_.push_back(end_patch);
    return atdu;
}


atlas_tile_layer_rbsp atlas_context::create_atlas_tile_layer_rbsp(size_t frameIndex, size_t tileIndex,
                                                                  const std::shared_ptr<uvgvpcc_enc::FrameContext>& frameUVG) {
    atlas_tile_layer_rbsp rbsp;
    rbsp.ath_ = create_atlas_tile_header(frameIndex, tileIndex, frameUVG);
    rbsp.atdu_ = create_atlas_tile_data_unit(frameUVG, rbsp.ath_);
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
    afps.afps_raw_3d_offset_bit_count_explicit_mode_flag = false;
    afps.afps_extension_present_flag = true;
    afps.afps_miv_extension_present_flag = false;
    afps.afps_vdmc_extension_present_flag = false;
    afps.afps_extension_6bits = 0;
    return afps;
}

atlas_sequence_parameter_set atlas_context::create_atlas_sequence_parameter_set(const std::shared_ptr<uvgvpcc_enc::GOF>& gofUVG) {
    atlas_sequence_parameter_set asps;
    asps.asps_atlas_sequence_parameter_set_id = 0;
    asps.asps_frame_width = uvgvpcc_enc::p_->mapWidth;
    asps.asps_frame_height = gofUVG->mapHeightGOF;
    asps.asps_geometry_3d_bit_depth_minus1 = uvgvpcc_enc::p_->geoBitDepthInput;
    const size_t geometry_nominal_2d_bitdepth = 8;
    asps.asps_geometry_2d_bit_depth_minus1 = geometry_nominal_2d_bitdepth - 1;
    asps.asps_log2_max_atlas_frame_order_cnt_lsb_minus4 = 10 - 4;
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
    // minLevel 0 disables the depth quantization: the atlas tile headers then carry no quantizer, inferred as 0 by the decoder.
    asps.asps_normal_axis_limits_quantization_enabled_flag = uvgvpcc_enc::p_->minLevel != 0;
    // The patch depth range (pdu_3d_range_d) is not used by the reconstruction (ISO/IEC 23090-5 uses it only in the atlas hash SEI;
    // TMC2 and uvgVPCCdec read it without using it), so it is not written.
    asps.asps_normal_axis_max_delta_value_enabled_flag = false;
    asps.asps_patch_precedence_order_flag = false;
    asps.asps_log2_patch_packing_block_size = static_cast<uint8_t>(std::log2(uvgvpcc_enc::p_->patchPackingBlockSize));
    // The patch sizes are written in patch packing blocks, without the patch size quantizer of the atlas tile header.
    asps.asps_patch_size_quantizer_present_flag = false;
    asps.asps_map_count_minus1 = uvgvpcc_enc::p_->doubleLayer ? 1 : 0;
    asps.asps_pixel_deinterleaving_enabled_flag = false;
    asps.asps_raw_patch_enabled_flag = false;
    asps.asps_eom_patch_enabled_flag = false;
    asps.asps_plr_enabled_flag = false;
    asps.asps_vui_parameters_present_flag = false;
    asps.asps_extension_present_flag = true;
    asps.asps_vpcc_extension_present_flag = true;
    asps.asps_miv_extension_present_flag = false;
    asps.asps_miv_2_extension_present_flag = false;
    asps.asps_vdmc_extension_present_flag = false;
    asps.asps_extension_4bits = 0;
    asps.asps_vpcc_remove_duplicate_point_enabled_flag = true;
    return asps;
}

void atlas_context::initialize_atlas_context(const std::shared_ptr<uvgvpcc_enc::GOF>& gofUVG) {
    gof_id_ = gofUVG->gofId;
    asps_ = create_atlas_sequence_parameter_set(gofUVG);
    afps_ = create_atlas_frame_parameter_set();
    for (size_t frame_index = 0; frame_index < gofUVG->nbFrames; ++frame_index) {
        auto& frameUVG = gofUVG->frames[frame_index];
        const size_t tile_index = 0;
        atlas_data_.push_back(create_atlas_tile_layer_rbsp(frame_index, tile_index, frameUVG));
    }
    // NAL unit types, as in TMC2. The first atlas frame of the GOF is an IDR: it refers to no other frame, and its frame order count is 0
    // (ISO/IEC 23090-5, A.6.1). The other frames are not IRAP frames, because an IRAP frame cannot use inter patches. A frame is TRAIL_R
    // when the next frame refers to it (P tile, whose inter patches refer to the previous frame), and TRAIL_N otherwise.
    for (size_t frame_index = 1; frame_index < atlas_data_.size(); ++frame_index) {
        const bool isReferenced = frame_index + 1 < atlas_data_.size() && atlas_data_[frame_index + 1].ath_.ath_type == ATH::P_TILE;
        atlas_data_[frame_index].nal_unit_type_ = isReferenced ? NAL_TRAIL_R : NAL_TRAIL_N;
    }
    prepareAtlasContext(*this);
}

namespace {

// Minimal JSON writer for the atlas export: one key-value pair per line, commas handled by the writer.
class JsonWriter {
   public:
    explicit JsonWriter(std::ostream& out) : out_(out) {}
    void open(const std::string& key, const char bracket) {
        separate();
        indent();
        if (!key.empty()) {
            out_ << '"' << key << "\": ";
        }
        out_ << bracket << '\n';
        ++depth_;
        first_ = true;
    }
    void close(const char bracket) {
        out_ << '\n';
        --depth_;
        indent();
        out_ << bracket;
        first_ = false;
    }
    template <typename T>
    void value(const std::string& key, const T& v) {
        separate();
        indent();
        out_ << '"' << key << "\": ";
        if constexpr (std::is_same_v<T, bool>) {
            out_ << (v ? "true" : "false");
        } else if constexpr (std::is_same_v<T, std::string>) {
            out_ << '"' << v << '"';
        } else if constexpr (sizeof(T) == 1) {
            out_ << static_cast<int>(v);  // uint8_t would be written as a character
        } else {
            out_ << v;
        }
        first_ = false;
    }

   private:
    void separate() {
        if (!first_) {
            out_ << ",\n";
        }
    }
    void indent() { out_ << std::string(2 * depth_, ' '); }
    std::ostream& out_;
    size_t depth_ = 0;
    bool first_ = true;
};

std::string patchModeName(const uvgv3cbitstream::ATH tileType, const uint8_t patchMode) {
    if (tileType == uvgv3cbitstream::I_TILE) {
        switch (patchMode) {
            case uvgv3cbitstream::I_INTRA: return "I_INTRA";
            case uvgv3cbitstream::I_RAW: return "I_RAW";
            case uvgv3cbitstream::I_EOM: return "I_EOM";
            case uvgv3cbitstream::I_END: return "I_END";
            default: return "I_" + std::to_string(patchMode);
        }
    }
    switch (patchMode) {
        case uvgv3cbitstream::P_SKIP: return "P_SKIP";
        case uvgv3cbitstream::P_MERGE: return "P_MERGE";
        case uvgv3cbitstream::P_INTER: return "P_INTER";
        case uvgv3cbitstream::P_INTRA: return "P_INTRA";
        case uvgv3cbitstream::P_RAW: return "P_RAW";
        case uvgv3cbitstream::P_EOM: return "P_EOM";
        case uvgv3cbitstream::P_END: return "P_END";
        default: return "P_" + std::to_string(patchMode);
    }
}

std::string tileTypeName(const uvgv3cbitstream::ATH tileType) {
    switch (tileType) {
        case uvgv3cbitstream::I_TILE: return "I_TILE";
        case uvgv3cbitstream::P_TILE: return "P_TILE";
        case uvgv3cbitstream::SKIP_TILE: return "SKIP_TILE";
        default: return std::to_string(static_cast<int>(tileType));
    }
}

void writePatchDataUnit(JsonWriter& json, const uvgv3cbitstream::patch_data_unit& pdu) {
    json.value("pdu_2d_pos_x", pdu.pdu_2d_pos_x);
    json.value("pdu_2d_pos_y", pdu.pdu_2d_pos_y);
    json.value("pdu_2d_size_x_minus1", pdu.pdu_2d_size_x_minus1);
    json.value("pdu_2d_size_y_minus1", pdu.pdu_2d_size_y_minus1);
    json.value("pdu_3d_offset_u", pdu.pdu_3d_offset_u);
    json.value("pdu_3d_offset_v", pdu.pdu_3d_offset_v);
    json.value("pdu_3d_offset_d", pdu.pdu_3d_offset_d);
    json.value("pdu_3d_range_d", pdu.pdu_3d_range_d);
    json.value("pdu_projection_id", pdu.pdu_projection_id);
    json.value("pdu_orientation_index", pdu.pdu_orientation_index);
    json.value("pdu_lod_enabled_flag", pdu.pdu_lod_enabled_flag);
    json.value("pdu_lod_scale_x_minus1", pdu.pdu_lod_scale_x_minus1);
    json.value("pdu_lod_scale_y_idc", pdu.pdu_lod_scale_y_idc);
}

void writeInterPatchDataUnit(JsonWriter& json, const uvgv3cbitstream::inter_patch_data_unit& ipdu) {
    json.value("ipdu_ref_index", ipdu.ipdu_ref_index);
    json.value("ipdu_patch_index", ipdu.ipdu_patch_index);
    json.value("ipdu_2d_pos_x", ipdu.ipdu_2d_pos_x);
    json.value("ipdu_2d_pos_y", ipdu.ipdu_2d_pos_y);
    json.value("ipdu_2d_delta_size_x", ipdu.ipdu_2d_delta_size_x);
    json.value("ipdu_2d_delta_size_y", ipdu.ipdu_2d_delta_size_y);
    json.value("ipdu_3d_offset_u", ipdu.ipdu_3d_offset_u);
    json.value("ipdu_3d_offset_v", ipdu.ipdu_3d_offset_v);
    json.value("ipdu_3d_offset_d", ipdu.ipdu_3d_offset_d);
    json.value("ipdu_3d_range_d", ipdu.ipdu_3d_range_d);
}

}  // anonymous namespace

void atlas_context::exportToJson() const {
    const std::string filePath =
        uvgvpcc_enc::p_->intermediateFilesDir + "/16-atlasInformation/ATLAS_g" + uvgutils::zeroPad(gof_id_, 3) + ".json";
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("EXPORT FILE", "Export the atlas data of gof " + std::to_string(gof_id_) + ".\n");
    std::filesystem::create_directories(std::filesystem::path(filePath).parent_path());
    std::ofstream file(filePath);
    if (!file.is_open()) {
        throw std::runtime_error("Unable to open file: " + filePath);
    }

    JsonWriter json(file);
    json.open("", '{');
    json.value("gof_id", gof_id_);

    const auto& asps = asps_;
    json.open("atlas_sequence_parameter_set", '{');
    json.value("asps_frame_width", asps.asps_frame_width);
    json.value("asps_frame_height", asps.asps_frame_height);
    json.value("asps_geometry_3d_bit_depth_minus1", asps.asps_geometry_3d_bit_depth_minus1);
    json.value("asps_geometry_2d_bit_depth_minus1", asps.asps_geometry_2d_bit_depth_minus1);
    json.value("asps_log2_max_atlas_frame_order_cnt_lsb_minus4", asps.asps_log2_max_atlas_frame_order_cnt_lsb_minus4);
    json.value("asps_max_dec_atlas_frame_buffering_minus1", asps.asps_max_dec_atlas_frame_buffering_minus1);
    json.value("asps_num_ref_atlas_frame_lists_in_asps", asps.asps_num_ref_atlas_frame_lists_in_asps);
    json.value("asps_use_eight_orientations_flag", asps.asps_use_eight_orientations_flag);
    json.value("asps_extended_projection_enabled_flag", asps.asps_extended_projection_enabled_flag);
    json.value("asps_normal_axis_limits_quantization_enabled_flag", asps.asps_normal_axis_limits_quantization_enabled_flag);
    json.value("asps_normal_axis_max_delta_value_enabled_flag", asps.asps_normal_axis_max_delta_value_enabled_flag);
    json.value("asps_patch_precedence_order_flag", asps.asps_patch_precedence_order_flag);
    json.value("asps_log2_patch_packing_block_size", asps.asps_log2_patch_packing_block_size);
    json.value("asps_patch_size_quantizer_present_flag", asps.asps_patch_size_quantizer_present_flag);
    json.value("asps_map_count_minus1", asps.asps_map_count_minus1);
    json.value("asps_pixel_deinterleaving_enabled_flag", asps.asps_pixel_deinterleaving_enabled_flag);
    json.value("asps_raw_patch_enabled_flag", asps.asps_raw_patch_enabled_flag);
    json.value("asps_eom_patch_enabled_flag", asps.asps_eom_patch_enabled_flag);
    json.value("asps_plr_enabled_flag", asps.asps_plr_enabled_flag);
    json.value("asps_vpcc_remove_duplicate_point_enabled_flag", asps.asps_vpcc_remove_duplicate_point_enabled_flag);
    json.value("asps_vpcc_surface_thickness_minus1", asps.asps_vpcc_surface_thickness_minus1);
    json.close('}');

    const auto& afps = afps_;
    json.open("atlas_frame_parameter_set", '{');
    json.value("afps_atlas_frame_parameter_set_id", afps.afps_atlas_frame_parameter_set_id);
    json.value("afps_atlas_sequence_parameter_set_id", afps.afps_atlas_sequence_parameter_set_id);
    json.value("afti_single_tile_in_atlas_frame_flag", afps.afti.afti_single_tile_in_atlas_frame_flag);
    json.value("afps_output_flag_present_flag", afps.afps_output_flag_present_flag);
    json.value("afps_num_ref_idx_default_active_minus1", afps.afps_num_ref_idx_default_active_minus1);
    json.value("afps_additional_lt_afoc_lsb_len", afps.afps_additional_lt_afoc_lsb_len);
    json.value("afps_lod_mode_enabled_flag", afps.afps_lod_mode_enabled_flag);
    json.value("afps_raw_3d_offset_bit_count_explicit_mode_flag", afps.afps_raw_3d_offset_bit_count_explicit_mode_flag);
    json.close('}');

    json.open("atlas_frames", '[');
    for (const auto& tile : atlas_data_) {
        const auto& ath = tile.ath_;
        json.open("", '{');
        json.open("atlas_tile_header", '{');
        json.value("ath_type", tileTypeName(ath.ath_type));
        json.value("ath_id", ath.ath_id);
        json.value("ath_atlas_frm_order_cnt_lsb", ath.ath_atlas_frm_order_cnt_lsb);
        json.value("ath_ref_atlas_frame_list_asps_flag", ath.ath_ref_atlas_frame_list_asps_flag);
        json.value("ath_ref_atlas_frame_list_idx", ath.ath_ref_atlas_frame_list_idx);
        json.value("ath_pos_min_d_quantizer", ath.ath_pos_min_d_quantizer);
        json.value("ath_pos_delta_max_d_quantizer", ath.ath_pos_delta_max_d_quantizer);
        json.value("ath_patch_size_x_info_quantizer", ath.ath_patch_size_x_info_quantizer);
        json.value("ath_patch_size_y_info_quantizer", ath.ath_patch_size_y_info_quantizer);
        json.value("ath_raw_3d_offset_axis_bit_count_minus1", ath.ath_raw_3d_offset_axis_bit_count_minus1);
        json.value("ath_num_ref_idx_active_override_flag", ath.ath_num_ref_idx_active_override_flag);
        json.value("ath_num_ref_idx_active_minus1", ath.ath_num_ref_idx_active_minus1);
        json.close('}');
        json.open("patches", '[');
        for (const auto& pid : tile.atdu_.patch_information_data_) {
            json.open("", '{');
            json.value("patch_mode", patchModeName(ath.ath_type, pid.atdu_patch_mode));
            const bool isEnd = pid.atdu_patch_mode == uvgv3cbitstream::I_END;  // I_END == P_END: end of the patch list, no data
            const bool isInter = ath.ath_type == uvgv3cbitstream::P_TILE && pid.atdu_patch_mode == uvgv3cbitstream::P_INTER;
            if (isInter) {
                writeInterPatchDataUnit(json, pid.inter_patch_data_unit_);
            } else if (!isEnd) {
                writePatchDataUnit(json, pid.patch_data_unit_);
            }
            json.close('}');
        }
        json.close(']');
        json.close('}');
    }
    json.close(']');
    json.close('}');
    file << '\n';
    if (!file) {
        throw std::runtime_error("Error while writing to file: " + filePath);
    }
}
