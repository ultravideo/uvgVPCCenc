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
#include <cstdint>
#include <vector>

namespace uvgformat::adaptation {

// Rate-distortion grid search for the scale power-transform exponent, run once per frame over
// all 3 channels' concatenated, per-channel-normalized-to-[0,1] scale values. Mirrors the
// reference's findOptimalScalePower/metricsForPower/findBestPowerFromGrid.
//
// valMin/valMax: channel 0's data-driven scale bounds, used only as the weighting reference for
// the internal rate-distortion proxy metric (matches the reference exactly).
double findOptimalScalePower(const std::vector<double>& normalizedAllChannels, uint32_t bitDepth, double valMin,
                             double valMax);

struct PlsNodes {
    int n1;
    double x1;
    double step1;
    double step2;
};

// Pure function of power/bitDepth -- not transmitted, recomputed identically on both sides.
PlsNodes computePlsNodesFromPower(double power, uint32_t bitDepth);

// Runs the power search once (shared across all 3 channels) and quantizes each channel.
// useNonUniformSubMode selects the 2-segment PLS quantizer (true) vs. plain uniform
// quantization of the power-transformed value (false).
struct ScalePowerTransformResult {
    std::array<std::vector<uint16_t>, 3> quantized;
    double power;
};
ScalePowerTransformResult applyForwardScalePowerTransform(const std::array<const std::vector<float>*, 3>& channels,
                                                           const std::array<std::pair<float, float>, 3>& bounds,
                                                           uint32_t bitDepth, bool useNonUniformSubMode);

}  // namespace uvgformat::adaptation
