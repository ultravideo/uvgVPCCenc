/*****************************************************************************
 * This file is part of uvgVPCCenc V-PCC encoder.
 *
 * Copyright (c) 2024, Tampere University, ITU/ISO/IEC, project contributors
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

/// \file Library parameters related operations.

#pragma once

#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include "uvgutils/parameterManager.hpp"
#include "uvgutils/utils.hpp"

namespace uvgformat {

struct Parameters {
    size_t geoPrecisionInput = 0;   // Must be set before initializeFormat().
    size_t attrPrecisionInput = 0;  // Required for Gaussian Splat loading. Bit depth for attribute quantization.
    std::string logLevel = "INFO";
    bool bypassFormatConversion = true;
    size_t nbThreads = 0;  // threads of the Gaussian Splat loading and adaptation, 0 = the CPUs usable by the process

    // Voxelization adaptation
    bool enableVoxelization = false;
    bool keepGeoRatio = false;  // Use a single scale (largest range) so aspect ratio is kept.
    double voxelMin = std::numeric_limits<double>::quiet_NaN();  // NaN = compute from data, overrides per-axis if set
    double voxelMinX = std::numeric_limits<double>::quiet_NaN();  // NaN = compute from data
    double voxelMinY = std::numeric_limits<double>::quiet_NaN();
    double voxelMinZ = std::numeric_limits<double>::quiet_NaN();
    double voxelMax = std::numeric_limits<double>::quiet_NaN();  // NaN = compute from data, overrides per-axis if set
    double voxelMaxX = std::numeric_limits<double>::quiet_NaN();  // NaN = compute from data
    double voxelMaxY = std::numeric_limits<double>::quiet_NaN();
    double voxelMaxZ = std::numeric_limits<double>::quiet_NaN();
    // Gaussian Splat specific parameters
    bool rotationQuatCanonic = true;
    bool convertSHToYUV = true;
    bool interleaveSH = false;
    bool enableShKlt = true;
    bool enableShSortedMapping = true;  // AC components coded in decreasing std order, explicit gs_sh_mapping (TMC2 GS shExplicitMappingFlag)
    bool enableShDcPca = true;  // PCA of the SH DC, signalled as an SH transform group (TMC2 GS gsdPcaDcFlag, m76858)
    bool enableOpacityNonUniformQuantization = false;
    bool enableScaleNonUniformQuantization = true;
    bool enableScalePowerTransform = true;
    bool enableShNonUniformQuantization = true;  // three quantization regions per SH channel, like TMC2 GS (m75025)
    // Scale PLS (power transform, non-uniform sub-mode): keep the first segment below n1 (see gsScalePowerTransform.cpp);
    // false = TMC2 GS behaviour.
    bool scalePlsClampFirstSegment = true;
    // Position range: false = cube of side 256 from the minimum (points beyond clamped), true = TMC2 GS (largest range).
    bool positionRangeAsTmc2 = false;
    bool fixedAttributeRanges = true;  // quantize SH, opacity, scale and rotation over the fixed ranges of TMC2 GS, else each channel min/max
    // Importance scores (TMC2 GS adaptive SH quantization, CTC): printf pattern on the frame number of a text file with one
    // score per Gaussian, in the PLY order. Empty = not used. The Gaussians with a score of 0 are dropped (TMC2 GS
    // default, keepZeroShBitGaussians off).
    std::string importanceScoresPath;
    // Importance scores computed by the encoder (mpeg-gsc-importance, release_mpeg156 + patches; ENABLE_IMPORTANCE_SCORES):
    // printf pattern on the frame number of the colmap folder of the training views (cameras.bin, images.bin), e.g.
    // .../colmap_data/frame_%04d/sparse. Same scores as the importance-scores tool on the gsTools camera-position PLY.
    std::string importanceColmapPath;
    // importanceColmapPath: rasterization resolution of the views, as the tool's --downscaleFactor / --downscaleMinWidth
    // (width max(minWidth, round(width / factor)); factor <= 1: original resolution). Default: the MPEG GSC CTC anchor
    // (--downscaleFactor=2, minimum width 1920 by default).
    double importanceDownscaleFactor = 2.0;
    size_t importanceDownscaleMinWidth = 1920;
    // Adaptive quantization (importance scores): set by the GS encoder preset (veryslow, slow). On: exactly one of
    // importanceColmapPath and importanceScoresPath. Off: neither.
    bool adaptiveQuantization = false;
};

/// @brief Read-only view of the active parameters. nullptr until initializeFormat() is called.
extern const Parameters* p_; 

void initializeParameterMap(Parameters& param);
void setParameterValue(const std::string& parameterName, const std::string& parameterValue, const bool& fromPreset);

}  // namespace uvgformat
