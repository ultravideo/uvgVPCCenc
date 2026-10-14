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

#include <cassert>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "parameters.hpp"
#include "uvgutils/log.hpp"

namespace uvgvpcc_enc {

namespace {

using Preset = std::vector<std::pair<const char*, const char*>>;

// NOLINTBEGIN(cert-err58-cpp,bugprone-throwing-static-initialization)

Preset preset_ultrafast = { 
    {"sizeGOF", "8"},
    {"doubleLayer", "False"},
    {"geoBitDepthShiftVoxel", "2"},
    {"geoBitDepthShiftRS", "3"},

    {"applyRSOnInternalVoxels", "false"},   
    {"SBPARSMaxNNVoxelDistanceLUT", "1"},
    {"SBPARSLambda", "4.2"},
    {"SBPARSIterationCount", "2"},
    {"LPSminNAPValuePerCC", "200"},
    {"PSMaxPropagationDistance", "1"},

    {"occupancyEncodingPreset", "ultrafast"},
    {"geometryEncodingPreset", "ultrafast"},
    {"attributeEncodingPreset", "ultrafast"},

    {"SBPARSIDEVDist", "0"},
    {"gpaTresholdIoU", "0.3"},
    {"LPSRSVoxelDistancePropagation", "0"},

    {"peakPerBlockBlockSize", "1"},
    {"discardInternalVoxels", "False"},
};

Preset preset_veryfast = {
    {"sizeGOF", "8"},
    {"doubleLayer", "True"},
    {"geoBitDepthShiftVoxel", "2"},
    {"geoBitDepthShiftRS", "3"},

    {"applyRSOnInternalVoxels", "false"},
    {"SBPARSMaxNNVoxelDistanceLUT", "1"},
    {"SBPARSLambda", "4.2"},
    {"SBPARSIterationCount", "2"},

    {"LPSminNAPValuePerCC", "200"},
    {"PSMaxPropagationDistance", "1"},
    {"occupancyEncodingPreset", "superfast"},
    {"geometryEncodingPreset", "superfast"},
    {"attributeEncodingPreset", "superfast"},

    {"SBPARSIDEVDist", "0"},
    {"gpaTresholdIoU", "0.3"},
    {"LPSRSVoxelDistancePropagation", "0"},

    {"peakPerBlockBlockSize", "1"},
    {"discardInternalVoxels", "False"},
};

Preset preset_fast = {
    {"sizeGOF", "8"},
    {"doubleLayer", "True"},
    {"geoBitDepthShiftVoxel", "1"},
    {"geoBitDepthShiftRS", "2"},

    {"applyRSOnInternalVoxels", "false"},
    {"SBPARSMaxNNVoxelDistanceLUT", "4"},
    {"SBPARSLambda", "3.8"},
    {"SBPARSIterationCount", "5"},

    {"LPSminNAPValuePerCC", "150"},
    {"PSMaxPropagationDistance", "1"},
    {"occupancyEncodingPreset", "fast"},
    {"geometryEncodingPreset", "fast"},
    {"attributeEncodingPreset", "fast"},

    {"SBPARSIDEVDist", "0"},
    {"gpaTresholdIoU", "0.25"},
    {"LPSRSVoxelDistancePropagation", "1"},

    {"peakPerBlockBlockSize", "1"},
    {"discardInternalVoxels", "False"},
};

Preset preset_medium = {
    {"sizeGOF", "16"},
    {"doubleLayer", "True"},
    {"geoBitDepthShiftVoxel", "1"},
    {"geoBitDepthShiftRS", "2"},

    {"applyRSOnInternalVoxels", "false"},
    {"SBPARSMaxNNVoxelDistanceLUT", "4"},
    {"SBPARSLambda", "3.5"},
    {"SBPARSIterationCount", "8"},

    {"LPSminNAPValuePerCC", "150"},
    {"PSMaxPropagationDistance", "1"},
    {"occupancyEncodingPreset", "medium"},
    {"geometryEncodingPreset", "medium"},
    {"attributeEncodingPreset", "medium"},

    {"SBPARSIDEVDist", "0"},
    {"gpaTresholdIoU", "0.2"},
    {"LPSRSVoxelDistancePropagation", "0"},

    {"peakPerBlockBlockSize", "1"},
    {"discardInternalVoxels", "False"},
};

Preset preset_slow = {
    {"sizeGOF", "16"},
    {"doubleLayer", "True"},
    {"geoBitDepthShiftVoxel", "0"},
    {"geoBitDepthShiftRS", "1"},

    {"applyRSOnInternalVoxels", "true"},
    {"SBPARSMaxNNVoxelDistanceLUT", "4"},
    {"SBPARSLambda", "3.2"},
    {"SBPARSIterationCount", "11"},

    {"LPSminNAPValuePerCC", "100"},
    {"PSMaxPropagationDistance", "1"},

    {"occupancyEncodingPreset", "slow"},
    {"geometryEncodingPreset", "slow"},
    {"attributeEncodingPreset", "slow"},

    {"SBPARSIDEVDist", "0"},
    {"gpaTresholdIoU", "0.15"},
    {"LPSRSVoxelDistancePropagation", "0"},

    {"peakPerBlockBlockSize", "1"},
    {"discardInternalVoxels", "False"},
};

Preset preset_veryslow = { 
    {"sizeGOF", "16"},
    {"doubleLayer", "True"},
    {"geoBitDepthShiftVoxel", "0"},
    {"geoBitDepthShiftRS", "1"},

    {"applyRSOnInternalVoxels", "true"},
    {"SBPARSMaxNNVoxelDistanceLUT", "8"},
    {"SBPARSLambda", "3.6"},
    {"SBPARSIterationCount", "20"},

    {"LPSminNAPValuePerCC", "100"},
    {"PSMaxPropagationDistance", "1"}, // TODO(lf): put it out, just for nearlossless ?

    {"occupancyEncodingPreset", "veryslow"},
    {"geometryEncodingPreset", "veryslow"},
    {"attributeEncodingPreset", "veryslow"},

    {"SBPARSIDEVDist", "5"},
    {"gpaTresholdIoU", "0.0"},
    {"LPSRSVoxelDistancePropagation", "4"},

    {"peakPerBlockBlockSize", "1"},
    {"discardInternalVoxels", "False"},
};

Preset preset_nearlossless = {
    {"sizeGOF", "16"},
    {"doubleLayer", "True"},
    {"geoBitDepthShiftVoxel", "0"},
    {"geoBitDepthShiftRS", "1"},

    {"applyRSOnInternalVoxels", "true"},
    {"SBPARSMaxNNVoxelDistanceLUT", "1"},
    {"SBPARSLambda", "5.0"},
    {"SBPARSIterationCount", "16"},
    {"LPSminNAPValuePerCC", "0"},
    {"PSMaxPropagationDistance", "8"},

    {"SBPARSIDEVDist", "1"},
    {"gpaTresholdIoU", "0.0"},
    {"LPSRSVoxelDistancePropagation", "0"},

    {"discardInternalVoxels", "False"},

    {"occupancyEncodingPreset", "veryslow"},
    {"geometryEncodingPreset", "veryslow"},
    {"attributeEncodingPreset", "veryslow"},

    // Parameters linked to nearlossless only
    {"geometryEncodingIsLossless", "True"},
    {"attributeEncodingIsLossless", "True"},
    {"useLosslessPS", "True"},
    {"peakPerBlockBlockSize", "1"},
    {"occupancyMapDSResolution", "1"},
};

Preset preset_voxel9 = {
    {"mapWidth", "608"},
    {"minimumMapHeight", "608"},
    {"distanceFiltering", "32"}, 
    {"peakPerBlockBlockSize", "1"}, // links to holes in input sequence
    {"LPSNAPValueFactorGeoBitDepthInput", "0.5"}, 
};
Preset preset_voxel10 = {
    {"mapWidth", "1024"},
    {"minimumMapHeight", "1024"},
    {"distanceFiltering", "32"}, 
    {"peakPerBlockBlockSize", "1"}, // links to holes in input sequence
    {"LPSNAPValueFactorGeoBitDepthInput", "1"}, 
};
Preset preset_voxel11 = {
    {"mapWidth", "2048"},
    {"minimumMapHeight", "2048"},
    {"distanceFiltering", "32"}, 
    {"peakPerBlockBlockSize", "1"}, // links to holes in input sequence
    {"LPSNAPValueFactorGeoBitDepthInput", "2"}, 
};
// NOLINTEND(cert-err58-cpp,bugprone-throwing-static-initialization)

void setPresetValues(const Preset& preset) {
    for (const auto& pair : preset) {
        uvgvpcc_enc::setParameterValue(pair.first, pair.second, true);
    }
}

// For voxel size 9, 10 and 11
void applyPresetCommon(const Parameters& param) {
    
    if (param.presetName == "ultrafast") setPresetValues(preset_ultrafast);
    else if (param.presetName == "veryfast") setPresetValues(preset_veryfast);
    else if (param.presetName == "fast") setPresetValues(preset_fast);
    else if (param.presetName == "medium") setPresetValues(preset_medium);
    else if (param.presetName == "slow") setPresetValues(preset_slow);
    else if (param.presetName == "veryslow") setPresetValues(preset_veryslow);
    else if (param.presetName == "nearlossless") setPresetValues(preset_nearlossless);
    else assert(false);
    
    if (param.geoBitDepthInput <= 9) setPresetValues(preset_voxel9);
    else if (param.geoBitDepthInput == 10) setPresetValues(preset_voxel10);
    else if (param.geoBitDepthInput >= 11) setPresetValues(preset_voxel11);
    else assert(false);
}

}  // anonymous namespace

void applyPreset(Parameters& param) {
    if (param.geoBitDepthInput == 9 || param.geoBitDepthInput == 10 || param.geoBitDepthInput == 11) {
        applyPresetCommon(param);
        return;
    }

    if (param.geoBitDepthInput < 9) {
    //     if (param.presetName == "fast") {
    //         setPresetValues(preset_vox9_fast);
    //         // Apply voxelization
    //         setParameterValue("geoBitDepthShiftVoxel", std::to_string(param.geoBitDepthInput - 1), true);
    //         setParameterValue("geoBitDepthShiftRS", std::to_string(param.geoBitDepthInput - 2), true);
    //     } else if (param.presetName == "slow") {
    //         setPresetValues(preset_vox9_slow);
    //         // Do not apply voxelization
    //         setParameterValue("geoBitDepthShiftVoxel", std::to_string(param.geoBitDepthInput), true);
    //         setParameterValue("geoBitDepthShiftRS", std::to_string(param.geoBitDepthInput - 1), true);
    //     } else if (param.presetName == "nearLossless") {
    //         setPresetValues(preset_vox9_lossless);
    //         // Do not apply voxelization
    //         setParameterValue("geoBitDepthShiftVoxel", std::to_string(param.geoBitDepthInput), true);
    //         setParameterValue("geoBitDepthShiftRS", std::to_string(param.geoBitDepthInput - 1), true);
    //     } else {
    //         assert(false);
    //     }  


        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
            "LIBRARY INTERFACE",
            "uvgVPCCenc can support most of the point cloud voxel sizes (or input bit depths). However, it is tested only for voxel 9, 10 "
            "and 11. Strange things may happened. The presets are tuned for those voxel sizes only.\n The current voxel size is: " +
                std::to_string(param.geoBitDepthInput) + ". The preset used is based on the preset 'vox9" + param.presetName +
                "'. Parameters link to the input bitdepth are changed accordingly.\n");
    }

    if (param.geoBitDepthInput > 11) {
        // if (param.presetName == "fast") {
        //     setPresetValues(preset_vox11_fast);
        //     // Adjust the voxelization
        //     setParameterValue("geoBitDepthShiftVoxel", std::to_string(param.geoBitDepthInput - 1), true);
        //     setParameterValue("geoBitDepthShiftRS", std::to_string(param.geoBitDepthInput - 2), true);
        // } else if (param.presetName == "slow") {
        //     setPresetValues(preset_vox11_slow);
        //     // Adjust the non-voxelization
        //     setParameterValue("geoBitDepthShiftVoxel", std::to_string(param.geoBitDepthInput), true);
        //     setParameterValue("geoBitDepthShiftRS", std::to_string(param.geoBitDepthInput - 1), true);
        // } else if (param.presetName == "nearLossless") {
        //     setPresetValues(preset_vox11_lossless);
        //     // Adjust the non-voxelization
        //     setParameterValue("geoBitDepthShiftVoxel", std::to_string(param.geoBitDepthInput), true);
        //     setParameterValue("geoBitDepthShiftRS", std::to_string(param.geoBitDepthInput - 1), true);
        // } else {
        //     assert(false);
        // }  

        // Adjust the size of the max size of the patch and maps dimension
        const std::string scaledSize = std::to_string((1 + param.geoBitDepthInput - 11) * 2048);

        setParameterValue("mapWidth", scaledSize, true);
        setParameterValue("minimumMapHeight", scaledSize, true);

        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
            "LIBRARY INTERFACE",
            "uvgVPCCenc can support most of the point cloud voxel sizes (or input bit depths). However, it is tested only for voxel 9, 10 "
            "and 11. Strange things may happened. The presets are tuned for those voxel sizes only.\n The current voxel size is: " +
                std::to_string(param.geoBitDepthInput) + ". The preset used is based on the preset 'vox11" + param.presetName +
                "'. Parameters link to the input bitdepth are changed accordingly.\n");
    }
}

}  // namespace uvgvpcc_enc
