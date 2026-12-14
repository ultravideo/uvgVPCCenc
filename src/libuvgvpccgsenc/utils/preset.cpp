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

#include "preset.hpp"

#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "parameters.hpp"

namespace uvgvpccgs_enc {

namespace {

using Preset = std::vector<std::pair<const char*, const char*>>;

// Only the Kvazaar presets matter for speed: map encoding is ~80 % of the time at 20 threads. Measured on
// manwithfruit / plant / lego (r01-r04, BD-rate RGB vs slow) and r01 -t 20 wall time (plan
// 2026-11-29-0930_gs-presets.md). The geometry video is lossless: its preset changes its size only (<= 0.4 %).
// The other speed knobs (Morton point order, square patches) cost 2-23 % for at most ~7 % of the time.

// NOLINTBEGIN(cert-err58-cpp,bugprone-throwing-static-initialization)
// TMC2 GS CTC anchor settings (default). Kvazaar slower: 0.8x the time for +0.9-3.3 %, not worth a preset.
const Preset preset_slow = {
    {"geometryEncodingPreset", "veryslow"},
    {"attributeEncodingPreset", "veryslow"},
};

// 2.0-2.9x faster, BD-rate +3.9 / +6.7 / +5.7 % (lego / plant / manwithfruit).
const Preset preset_medium = {
    {"geometryEncodingPreset", "fast"},
    {"attributeEncodingPreset", "medium"},
};

// 3.1-4.3x faster, BD-rate +9.6 / +12.2 / +15.4 %. Kvazaar's fast, faster and ultrafast are no better here.
const Preset preset_fast = {
    {"geometryEncodingPreset", "ultrafast"},
    {"attributeEncodingPreset", "veryfast"},
};
// NOLINTEND(cert-err58-cpp,bugprone-throwing-static-initialization)

void setPresetValues(const Preset& preset) {
    for (const auto& pair : preset) {
        setParameterValue(pair.first, pair.second, true);
    }
}

}  // anonymous namespace

void applyPreset(const Parameters& param) {
    if (param.presetName == "slow") {
        setPresetValues(preset_slow);
    } else if (param.presetName == "medium") {
        setPresetValues(preset_medium);
    } else if (param.presetName == "fast") {
        setPresetValues(preset_fast);
    } else {
        throw std::invalid_argument("Unknown GS presetName '" + param.presetName + "'.");
    }
}

}  // namespace uvgvpccgs_enc
