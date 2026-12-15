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

// The four GS presets of the paper (uvgVPCCenc GS, Table "presets"): adaptive quantization (importance scores) and the
// Kvazaar presets of the attribute and geometry videos. Disabling AQ changes speed and BD-rate more than a faster Kvazaar
// preset, so veryslow/slow keep AQ and fast/ultrafast drop it; within each pair the Kvazaar presets set the trade-off.
// All use the occupancy mask in Kvazaar (maskEncoding). Point order, patch packing and SH degree are the same in all
// four: varying them gave no competitive trade-off. The geometry video is lossless: its preset changes its size only.

// NOLINTBEGIN(cert-err58-cpp,bugprone-throwing-static-initialization)
// TMC2 GS CTC anchor settings + AQ (default).
const Preset preset_veryslow = {
    {"adaptiveQuantization", "true"},
    {"maskEncoding", "true"},
    {"attributeEncodingPreset", "veryslow"},
    {"geometryEncodingPreset", "veryslow"},
};

const Preset preset_slow = {
    {"adaptiveQuantization", "true"},
    {"maskEncoding", "true"},
    {"attributeEncodingPreset", "veryfast"},
    {"geometryEncodingPreset", "ultrafast"},
};

const Preset preset_fast = {
    {"adaptiveQuantization", "false"},
    {"maskEncoding", "true"},
    {"attributeEncodingPreset", "medium"},
    {"geometryEncodingPreset", "fast"},
};

const Preset preset_ultrafast = {
    {"adaptiveQuantization", "false"},
    {"maskEncoding", "true"},
    {"attributeEncodingPreset", "veryfast"},
    {"geometryEncodingPreset", "ultrafast"},
};
// NOLINTEND(cert-err58-cpp,bugprone-throwing-static-initialization)

void setPresetValues(const Preset& preset) {
    for (const auto& pair : preset) {
        setParameterValue(pair.first, pair.second, true);
    }
}

}  // anonymous namespace

void applyPreset(const Parameters& param) {
    if (param.presetName == "veryslow") {
        setPresetValues(preset_veryslow);
    } else if (param.presetName == "slow") {
        setPresetValues(preset_slow);
    } else if (param.presetName == "fast") {
        setPresetValues(preset_fast);
    } else if (param.presetName == "ultrafast") {
        setPresetValues(preset_ultrafast);
    } else {
        throw std::invalid_argument("Unknown GS presetName '" + param.presetName + "' (veryslow, slow, fast, ultrafast).");
    }
}

}  // namespace uvgvpccgs_enc
