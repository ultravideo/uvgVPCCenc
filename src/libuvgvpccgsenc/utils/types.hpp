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
#include <functional>
#include <stdexcept>
#include <memory>
#include <span>
#include <unordered_map>
#include <vector>
#include <semaphore>

#include "uvgformat/uvgFrame.hpp"
#include "uvgutils/utils.hpp"
#include "constants.hpp"

namespace uvgvpccgs_enc {

struct GOF;

/// @brief A 3D voxel-block patch produced by patch generation.
struct Patch {
    uint16_t patchIndex_;
    uint64_t x_offset_;
    uint64_t y_offset_;
    uint64_t z_offset_;
    // 3D position of the patch origin in voxels: the corner of its block, or with patchMerging the minimum of its points
    // rounded down to the raw 3D offset step. The geometry map stores the positions relative to it.
    std::array<uint64_t, 3> origin_{};
    std::vector<uint64_t> point_indices_;
    std::vector<uint64_t> point_morton_addr_;

    uint64_t width_;
    uint64_t height_;
    uint64_t PosX_;
    uint64_t PosY_;

    // rpdu_sh_bitdepth_delta: SH bit depth reduction shared by all the points of the patch (adaptive SH quantization).
    uint8_t shBitdepthDelta_ = 0;

    // Owned by FrameContext::reference_frame_->patchListGS; never delete through this pointer.
    Patch* reference_patch_ = nullptr;

    Patch(uint16_t idx, uint64_t x, uint64_t y, uint64_t z)
        : patchIndex_(idx), x_offset_(x), y_offset_(y), z_offset_(z) {}
};

/// @brief Per-frame encoder state for GS encoding.
struct FrameContext {
    FrameContext(size_t frameId, std::shared_ptr<uvgformat::uvgFrame> uvgframe)
        : uvgframe(std::move(uvgframe)), frameId(frameId), frameNumber(this->uvgframe->frameNumber),
          geometryGS(std::visit(
              [](const auto& payload) -> const std::vector<uvgutils::VectorN<uint32_t, 3>>& {
                  using T = std::decay_t<decltype(payload)>;
                  if constexpr (std::is_same_v<T, uvgformat::GeometryGaussianSplatAttr10> ||
                                std::is_same_v<T, uvgformat::GeometryGaussianSplatAttr8>) {
                      return payload.geometry;
                  } else {
                      throw std::runtime_error("FrameContext: non-GS payload type");
                  }
              },
              this->uvgframe->payload)),
            attributesGS(
                std::visit(
                    [](const auto& payload) -> const std::unordered_map<std::string, std::vector<uint16_t>>& {
                        using T = std::decay_t<decltype(payload)>;
                        if constexpr (std::is_same_v<T, uvgformat::GeometryGaussianSplatAttr10>) {
                            return payload.attributes;
                        } else {
                            throw std::runtime_error("FrameContext: non-GS payload type");
                        }
                    },
                    this->uvgframe->payload)) {}

    std::shared_ptr<uvgformat::uvgFrame> uvgframe;

    // ---- Encoder-assigned identity ----
    size_t frameId;
    size_t gofId;
    size_t frameNumber;  // copied from uvgframe->frameNumber

    // ---- Encoder lifecycle ----
    std::weak_ptr<GOF> gof;
    std::shared_ptr<std::counting_semaphore<UINT16_MAX>> conccurentFrameSem;

    // ---- Patch generation data ----
    const std::vector<uvgutils::VectorN<uint32_t, 3>>& geometryGS;
    const std::unordered_map<std::string, std::vector<uint16_t>>& attributesGS;
    std::unordered_map<uint64_t, Patch> patchListGS;
    std::vector<std::reference_wrapper<Patch>> sortedPatchListGS;

    // ---- Patch packing data ----
    size_t mapHeight = 0;

    //---- Map generation data ----
    // Per-map pixel data; valid in both packed and unpacked encoding modes.
    std::array<std::span<uint16_t>, MAX_GS_MAP_SIZE>     GSmaps;
    std::array<std::vector<uint16_t>, MAX_GS_MAP_SIZE>*  frameMapSlot = nullptr;
    // Per slot of frameMapSlot, 1 for the pixels written with a Gaussian value, 0 for the empty ones (left at 0). Only
    // allocated with maskEncoding, empty otherwise.
    std::array<std::vector<uint8_t>, MAX_GS_MAP_SIZE>   validSlot;

    //--- Reference frame info ---
    std::shared_ptr<FrameContext> reference_frame_ = nullptr;
    
    ~FrameContext() {
        if (conccurentFrameSem) {
            conccurentFrameSem->release();
        }
    }
};

/// @brief Group of Frames container.
struct GOF {
    std::vector<std::shared_ptr<FrameContext>> frames;

    size_t nbFrames = 0;
    size_t gofId = 0;

    size_t mapHeightGOF = 0;

    std::array<std::vector<uint8_t>, MAX_GS_MAP_SIZE> bitstreamMaps;

    std::array<std::array<std::vector<uint16_t>, MAX_GS_MAP_SIZE>, MAX_GOF_SIZE>* frameMaps;


    GOF(const size_t& id);
    void setFrameMemoryPtrs(std::shared_ptr<FrameContext>& frame);
    ~GOF();
};

}  // namespace uvgvpccgs_enc
