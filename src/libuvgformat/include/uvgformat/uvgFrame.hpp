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

/// \file User-facing point cloud frame type for uvgformat.

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "uvgFramePayload.hpp"
#include "uvgutils/utils.hpp"

namespace uvgformat {

struct ShKltGroup {
    std::vector<int> bandIndices;
    std::vector<double> mean;
    std::vector<double> sigma;
    std::vector<std::vector<double>> eigvec;
};

struct OpacityQuantRegions {
    std::vector<int> transitionPoints;
    std::vector<double> stepSizes;
};

struct ScaleQuantRegions {
    std::array<std::vector<int>, 3> transitionPoints;
    std::array<std::vector<double>, 3> stepSizes;
};

/// @brief Quantization metadata recorded when an adaptation step (voxelization
/// or attribute quantization) was applied to a frame.
///
/// Allows the encoder or downstream consumers to invert the quantization and
/// reconstruct approximate original coordinates/values.
struct AdaptMeta {
    bool shYUVColor = false;
    bool shTransformSignalled = false;  // gs_sh_transform present: KLT groups (shKltAcGroups, DC PCA last) + BT.709 columns
    bool shInterleaved = false;
    uvgutils::VectorN<std::pair<double, double>, 3> geoBounds;
    std::unordered_map<std::string, std::pair<float, float>> attrBounds;
    std::vector<ShKltGroup> shKltAcGroups;
    OpacityQuantRegions opacityRegions;
    int shAcBandCount = 0;
    ScaleQuantRegions scaleRegions;
    std::unordered_map<std::string, OpacityQuantRegions> shRegions;  // per "SH<band>_<channel>": transition points, step sizes
    bool scalePowerTransformUsed = false;
    std::array<double, 3> scalePower = {0.0, 0.0, 0.0};
    // gs_sh_mapping: coded SH component m holds the interleaved component shMappingTable[m] (coefficient * 3 +
    // channel, DC = 0..2). Empty: the interleaved order, no explicit mapping.
    std::vector<int> shMappingTable;
    // Adaptive SH quantization (importance scores, TMC2 GS enableAdaptiveShQuantization): per point, in the payload
    // order, the number of bits removed from the SH bit depth (rpdu_sh_bitdepth_delta of its patch). Empty: off.
    std::vector<uint8_t> shBitDepthDelta;
};

/// @brief User-facing point cloud frame.
///
/// Contains the raw point cloud payload (geometry, optional attributes) plus
/// lightweight metadata. This type is created by the application (e.g., via
/// loadPly()) and passed to the encoder via API::encodeFrame(). The encoder
/// holds a shared_ptr to the frame for the duration of processing — no data
/// is copied.
///
/// frameNumber and sourcePath are informational and do not affect encoding.
struct uvgFrame {
    /// Sequential frame index from the input filename or application counter.
    size_t frameNumber = 0;

    /// Path to the source file; empty if the frame was not loaded from disk.
    std::string sourcePath;

    /// The active point cloud payload (geometry + optional attributes).
    uvgFramePayload payload;

    /// Quantization metadata, populated when an adaptation step was applied.
    AdaptMeta adaptMeta;
};

}  // namespace uvgformat
