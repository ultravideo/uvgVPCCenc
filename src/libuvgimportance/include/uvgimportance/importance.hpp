/*****************************************************************************
 * This file is part of uvgVPCCenc V-PCC encoder.
 *
 * Copyright (c) 2024-present, Tampere University, ITU/ISO/IEC, project contributors
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 *
 * * Redistributions of source code must retain the above copyright notice, this
 *   list of conditions and the following disclaimer.
 *
 * * Redistributions in binary form must reproduce the above copyright notice, this
 *   list of conditions and the following disclaimer in the documentation and/or
 *   other materials provided with the distribution.
 *
 * * Neither the name of the Tampere University or ITU/ISO/IEC nor the names of its
 *   contributors may be used to endorse or promote products derived from
 *   this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR
 * ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION HOWEVER CAUSED AND ON
 * ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 ****************************************************************************/

/// \file Importance scores of Gaussian splats (MPEG GSC importance tool, release_mpeg156 + uvgVPCCenc patches).
/// Plain types only: this header is included by C++20 code, the implementation is C++23.

#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace uvgimportance {

/// One training view, as gsTools `camera` writes it in the PLY header (comment camera_position).
struct View {
    int imageId = 0;
    int cameraId = 0;
    std::array<double, 3> position{};    // camera centre in world coordinates
    std::array<double, 4> quaternion{};  // world-to-camera rotation, w x y z (colmap)
    std::array<double, 2> focal{};
    int width = 0;
    int height = 0;
    std::array<double, 2> center{};  // principal point
    std::string name;
};

/// Reads the training views of a colmap reconstruction (folder with cameras.bin and images.bin), in the order of
/// images.bin, with the conversions of gsTools `camera` (release_mpeg155). Throws std::runtime_error on error.
std::vector<View> readColmap(const std::string& sparseDir);

/// PLY values of the Gaussians as stored in the file (before activation), one array of `count` values per property.
struct GaussianColumns {
    size_t count = 0;
    const float* x = nullptr;
    const float* y = nullptr;
    const float* z = nullptr;
    const float* opacity = nullptr;
    std::array<const float*, 3> scale{};
    std::array<const float*, 4> rot{};  // rot_0 (w) .. rot_3
};

/// Importance score of each Gaussian: the transmittance-weighted contribution summed over the views (in view order),
/// identical to the `importance-scores` tool given the same views in a camera-position PLY and the same
/// --downscaleFactor / --downscaleMinWidth. downscaleFactor > 1: each view is rasterized at width
/// max(downscaleMinWidth, round(width / downscaleFactor)), as the tool (the MPEG GSC CTC anchor uses 2, minimum width
/// 1920); downscaleFactor <= 1: original resolution. threads: 0 = hardware concurrency.
std::vector<float> computeScores(const GaussianColumns& gaussians, const std::vector<View>& views, size_t threads,
                                 float downscaleFactor = 2.0F, int downscaleMinWidth = 1920);

}  // namespace uvgimportance
