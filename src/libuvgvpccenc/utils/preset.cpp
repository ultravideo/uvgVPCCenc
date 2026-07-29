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
Preset preset_vox9_fast = {
    // ___ General parameters __ //
    {"sizeGOF", "16"},

    // ___ Voxelization ___ //       (grid-based segmentation)
    {"geoBitDepthVoxelized", "8"},

    // ___ Normal computation ___ //
    {"normalComputationKnnCount", "6"},
    {"normalComputationMaxDiagonalStep", "4"},

    // ___ PPI smoothing  ___  //    (fast grid-based refine segmentation)
    {"geoBitDepthRefineSegmentation", "7"},
    {"refineSegmentationIDEVDist", "3"},
    {"refineSegmentationMaxNNVoxelDistanceLUT", "2"},  // old : 2
    {"refineSegmentationLambda", "3.5"},               // old : 3.5
    {"refineSegmentationIterationCount", "3"},         // old : 3

    // ___ PPI smoothing for Slicing Algorithm ___ //
    {"slicingRefineSegmentationIDEVDist", "1"},
    {"slicingRefineSegmentationMaxNNVoxelDistanceLUT", "2"},
    {"slicingRefineSegmentationLambda", "3.5"},
    {"slicingRefineSegmentationIterationCount", "3"},

    // ___ Patch generation ___ //   (patch segmentation)
    {"minPointCountPerCC", "16"},  // TODO(lf)-PRESET: subjective quality and performance only
    {"minNAPValuePerCC", "75"},
    {"newPatchSegmentationMaxPropagationDistance", "2"},

    // ___ Patch packing ___ //
    {"mapWidth", "608"},
    {"minimumMapHeight", "608"},

    // ___ Occupancy map downscaling ___ //
    {"omRefinementTreshold2", "1"},
    {"omRefinementTreshold4", "2"},  // TODO(lf): This does not correlate with the CTC (and TMC2). Deeper profiling might be necessary.

    // ___ 2D encoding parameters ___ //
    {"sizeGOP2DEncoding", "16"},
    {"occupancyEncodingPreset", "ultrafast"},  // (Always lossless) Negligeable impact on both performance and bitrate (Kvazaar)
    {"geometryEncodingPreset", "fast"},        // TODO(lf)-PRESET: fast or medium ?  // old : fast
    {"attributeEncodingPreset", "ultrafast"}   // TODO(lf)-PRESET: fixed ?     // old : ultrafast
};

Preset preset_vox9_slow = {
    // ___ General parameters __ //
    {"sizeGOF", "8"},

    // ___ Voxelization ___ //       (grid-based segmentation)
    {"geoBitDepthVoxelized", "9"},  // TODO(lf)-PRESET: fixed

    // ___ Normal computation ___ //
    {"normalComputationKnnCount", "12"},        // TODO(lf)-PRESET: fixed
    {"normalComputationMaxDiagonalStep", "8"},  // TODO(lf)-PRESET: relaunch on all sequences all frames

    // ___ PPI smoothing  ___  //    (fast grid-based refine segmentation)
    {"geoBitDepthRefineSegmentation", "8"},             // TODO(lf)-PRESET: fixed
    {"refineSegmentationIDEVDist", "3"},
    {"refineSegmentationMaxNNVoxelDistanceLUT", "9"},   // TODO(lf)-PRESET: fixed
    {"refineSegmentationLambda", "3"},                  // TODO(lf)-PRESET : should be tested with iterations
    {"refineSegmentationIterationCount", "15"},         // old : 15 // TODO(lf)-PRESET : should be tested with lambda

    // ___ PPI smoothing for Slicing Algorithm ___ //
    {"slicingRefineSegmentationIDEVDist", "1"},
    {"slicingRefineSegmentationMaxNNVoxelDistanceLUT", "4"},
    {"slicingRefineSegmentationLambda", "5"},
    {"slicingRefineSegmentationIterationCount", "10"},

    // ___ Patch generation ___ //   (patch segmentation)
    {"minPointCountPerCC", "5"},  // TODO(lf)-PRESET: fixed
    {"minNAPValuePerCC", "50"},
    {"newPatchSegmentationMaxPropagationDistance", "2"},

    // ___ Patch packing ___ //
    {"mapWidth", "608"},
    {"minimumMapHeight", "608"},

    // ___ Occupancy map downscaling ___ //
    {"omRefinementTreshold2", "1"},
    {"omRefinementTreshold4", "2"},  // TODO(lf): This does not correlate with the CTC (and TMC2). Deeper profiling might be necessary.

    // ___ 2D encoding parameters ___ //
    {"sizeGOP2DEncoding", "8"},
    {"occupancyEncodingPreset", "veryslow"},  // (Always lossless) Negligeable impact on both performance and bitrate (Kvazaar)
    {"geometryEncodingPreset", "veryslow"},   // TODO(lf)-PRESET: Really useful ?
    {"attributeEncodingPreset", "veryslow"}   // TODO(lf)-PRESET: Really useful ?
};


Preset preset_vox9_lossless = {
    // ___ General parameters __ //
    {"sizeGOF", "8"},

    // ___ Voxelization ___ //       (grid-based segmentation)
    {"geoBitDepthVoxelized", "9"},  // TODO(lf)-PRESET: fixed

    // ___ Normal computation ___ //
    {"normalComputationKnnCount", "12"},        // TODO(lf)-PRESET: fixed
    {"normalComputationMaxDiagonalStep", "8"},  // TODO(lf)-PRESET: relaunch on all sequences all frames

    // ___ PPI smoothing  ___  //    (fast grid-based refine segmentation)
    {"geoBitDepthRefineSegmentation", "8"},             // TODO(lf)-PRESET: fixed
    {"refineSegmentationIDEVDist", "3"},
    {"refineSegmentationMaxNNVoxelDistanceLUT", "9"},   // TODO(lf)-PRESET: fixed
    {"refineSegmentationLambda", "3"},                  // TODO(lf)-PRESET : should be tested with iterations
    {"refineSegmentationIterationCount", "15"},         // old : 15 // TODO(lf)-PRESET : should be tested with lambda

    // ___ PPI smoothing for Slicing Algorithm ___ //
    {"slicingRefineSegmentationIDEVDist", "1"},
    {"slicingRefineSegmentationMaxNNVoxelDistanceLUT", "4"},
    {"slicingRefineSegmentationLambda", "5"},
    {"slicingRefineSegmentationIterationCount", "10"},

    // ___ Patch generation ___ //   (patch segmentation)
    {"minPointCountPerCC", "5"},  // TODO(lf)-PRESET: fixed
    {"minNAPValuePerCC", "10"},
    {"newPatchSegmentationMaxPropagationDistance", "3"},

    // ___ Patch packing ___ //
    {"mapWidth", "608"},
    {"minimumMapHeight", "608"},

    // ___ Occupancy map downscaling ___ //
    {"omRefinementTreshold2", "1"},
    {"omRefinementTreshold4", "1"},  // TODO(lf): This does not correlate with the CTC (and TMC2). Deeper profiling might be necessary.

    // ___ 2D encoding parameters ___ //
    {"sizeGOP2DEncoding", "8"},
    {"occupancyEncodingPreset", "veryslow"},  // (Always lossless) Negligeable impact on both performance and bitrate (Kvazaar)
    {"geometryEncodingPreset", "veryslow"},   // TODO(lf)-PRESET: Really useful ?
    {"attributeEncodingPreset", "veryslow"},   // TODO(lf)-PRESET: Really useful ?
    
    {"geometryEncodingIsLossless", "true"},
    {"attributeEncodingIsLossless", "true"},
    {"occupancyMapDSResolution", "1"},
    {"peakPerBlockBlockSize", "1"},
};


Preset preset_vox10_fast = {
    // ___ General parameters __ //
    {"sizeGOF", "16"},

    // ___ Voxelization ___ //       (grid-based segmentation)
    {"geoBitDepthVoxelized", "9"},  // fixed

    // ___ Normal computation ___ //
    {"normalComputationKnnCount", "6"},
    {"normalComputationMaxDiagonalStep", "4"},

    // ___ PPI smoothing  ___  //    (fast grid-based refine segmentation)
    {"geoBitDepthRefineSegmentation", "8"},  // fixed
    {"refineSegmentationIDEVDist", "3"},
    {"refineSegmentationMaxNNVoxelDistanceLUT", "2"},
    {"refineSegmentationLambda", "3.5"},
    {"refineSegmentationIterationCount", "3"},  // old : 3

    // ___ PPI smoothing for Slicing Algorithm ___ //
    {"slicingRefineSegmentationIDEVDist", "1"},
    {"slicingRefineSegmentationMaxNNVoxelDistanceLUT", "2"},
    {"slicingRefineSegmentationLambda", "3.5"},
    {"slicingRefineSegmentationIterationCount", "3"},

    // ___ Patch generation ___ //   (patch segmentation)
    {"minPointCountPerCC", "16"},
    {"minNAPValuePerCC", "150"},
    {"newPatchSegmentationMaxPropagationDistance", "1"},

    // ___ Patch packing ___ //
    {"mapWidth", "1024"},
    {"minimumMapHeight", "1024"},

    // ___ Occupancy map downscaling ___ //
    {"omRefinementTreshold2", "1"},
    {"omRefinementTreshold4", "1"},  // TODO(lf): This does not correlate with the CTC (and TMC2). Deeper profiling might be necessary.

    // ___ 2D encoding parameters ___ //
    {"sizeGOP2DEncoding", "16"},
    {"occupancyEncodingPreset", "ultrafast"},   // old ultrafast
    {"geometryEncodingPreset", "fast"},         // old fast
    {"attributeEncodingPreset", "ultrafast"}};  // old ultrafast};

Preset preset_vox10_slow = {
    // ___ General parameters __ //
    {"sizeGOF", "16"},

    // ___ Voxelization ___ //       (grid-based segmentation)
    {"geoBitDepthVoxelized", "10"},  // fixed

    // ___ Normal computation ___ //
    {"normalComputationKnnCount", "12"},
    {"normalComputationMaxDiagonalStep", "8"},

    // ___ PPI smoothing  ___  //    (fast grid-based refine segmentation)
    {"geoBitDepthRefineSegmentation", "9"},  // fixed
    {"refineSegmentationIDEVDist", "3"},
    {"refineSegmentationMaxNNVoxelDistanceLUT", "9"},
    {"refineSegmentationLambda", "3.0"},
    {"refineSegmentationIterationCount", "15"},  // old : 15

    // ___ PPI smoothing for Slicing Algorithm ___ //
    {"slicingRefineSegmentationIDEVDist", "1"},
    {"slicingRefineSegmentationMaxNNVoxelDistanceLUT", "6"},
    {"slicingRefineSegmentationLambda", "5"},
    {"slicingRefineSegmentationIterationCount", "10"},

    // ___ Patch generation ___ //   (patch segmentation)
    {"minPointCountPerCC", "5"},
    {"minNAPValuePerCC", "75"},
    {"newPatchSegmentationMaxPropagationDistance", "3"},

    // ___ Patch packing ___ //
    {"mapWidth", "1024"},
    {"minimumMapHeight", "1024"},

    // ___ Occupancy map downscaling ___ //
    {"omRefinementTreshold2", "1"},
    {"omRefinementTreshold4", "1"},  // TODO(lf): This does not correlate with the CTC (and TMC2). Deeper profiling might be necessary.

    // ___ 2D encoding parameters ___ //
    {"sizeGOP2DEncoding", "8"},
    {"occupancyEncodingPreset", "veryslow"},
    {"geometryEncodingPreset", "veryslow"},
    {"attributeEncodingPreset", "veryslow"}};


Preset preset_vox10_lossless = {
    // ___ General parameters __ //
    {"sizeGOF", "16"},

    // ___ Voxelization ___ //       (grid-based segmentation)
    {"geoBitDepthVoxelized", "10"},  // fixed

    // ___ Normal computation ___ //
    {"normalComputationKnnCount", "12"},
    {"normalComputationMaxDiagonalStep", "8"},

    // ___ PPI smoothing  ___  //    (fast grid-based refine segmentation)
    {"geoBitDepthRefineSegmentation", "9"},  // fixed
    {"refineSegmentationIDEVDist", "3"},
    {"refineSegmentationMaxNNVoxelDistanceLUT", "9"},
    {"refineSegmentationLambda", "3.0"},
    {"refineSegmentationIterationCount", "15"},  // old : 15

    // ___ PPI smoothing for Slicing Algorithm ___ //
    {"slicingRefineSegmentationIDEVDist", "1"},
    {"slicingRefineSegmentationMaxNNVoxelDistanceLUT", "6"},
    {"slicingRefineSegmentationLambda", "5"},
    {"slicingRefineSegmentationIterationCount", "10"},

    // ___ Patch generation ___ //   (patch segmentation)
    {"minPointCountPerCC", "5"},
    {"minNAPValuePerCC", "25"},
    {"newPatchSegmentationMaxPropagationDistance", "3"},

    // ___ Patch packing ___ //
    {"mapWidth", "1024"},
    {"minimumMapHeight", "1024"},

    // ___ Occupancy map downscaling ___ //
    {"omRefinementTreshold2", "1"},
    {"omRefinementTreshold4", "1"},  // TODO(lf): This does not correlate with the CTC (and TMC2). Deeper profiling might be necessary.

    // ___ 2D encoding parameters ___ //
    {"sizeGOP2DEncoding", "8"},
    {"occupancyEncodingPreset", "veryslow"},
    {"geometryEncodingPreset", "veryslow"},
    {"attributeEncodingPreset", "veryslow"},

    {"geometryEncodingIsLossless", "true"},
    {"attributeEncodingIsLossless", "true"},
    {"occupancyMapDSResolution", "1"},
    {"peakPerBlockBlockSize", "1"},
};


Preset preset_vox11_fast = {
    // ___ General parameters __ //
    {"sizeGOF", "16"},

    // ___ Voxelization ___ //       (grid-based segmentation)
    {"geoBitDepthVoxelized", "9"},

    // ___ Normal computation ___ //
    {"normalComputationKnnCount", "8"},
    {"normalComputationMaxDiagonalStep", "8"},

    // ___ PPI smoothing  ___  //    (fast grid-based refine segmentation)
    {"geoBitDepthRefineSegmentation", "6"},
    {"refineSegmentationIDEVDist", "3"},
    {"refineSegmentationMaxNNVoxelDistanceLUT", "5"},
    {"refineSegmentationLambda", "3.5"},
    {"refineSegmentationIterationCount", "9"},

    // ___ PPI smoothing for Slicing Algorithm ___ //
    {"slicingRefineSegmentationIDEVDist", "3"},
    {"slicingRefineSegmentationMaxNNVoxelDistanceLUT", "5"},
    {"slicingRefineSegmentationLambda", "3.5"},
    {"slicingRefineSegmentationIterationCount", "9"},

    // ___ Patch generation ___ //   (patch segmentation)
    {"minPointCountPerCC", "16"},
    {"minNAPValuePerCC", "25"},
    {"newPatchSegmentationMaxPropagationDistance", "3"},

    // ___ Patch packing ___ //
    {"mapWidth", "2048"},
    {"minimumMapHeight", "2048"},

    // ___ Occupancy map downscaling ___ //
    {"omRefinementTreshold2", "1"},
    {"omRefinementTreshold4", "1"},  // TODO(lf): This does not correlate with the CTC (and TMC2). Deeper profiling might be necessary.

    // ___ 2D encoding parameters ___ //
    {"sizeGOP2DEncoding", "16"},
    {"occupancyEncodingPreset", "ultrafast"},
    {"geometryEncodingPreset", "fast"},
    {"attributeEncodingPreset", "ultrafast"}};

Preset preset_vox11_slow = {
    // ___ General parameters __ //
    {"sizeGOF", "16"},

    // ___ Voxelization ___ //       (grid-based segmentation)
    {"geoBitDepthVoxelized", "10"},

    // ___ Normal computation ___ //
    {"normalComputationKnnCount", "9"},
    {"normalComputationMaxDiagonalStep", "13"},

    // ___ PPI smoothing  ___  //    (fast grid-based refine segmentation)
    {"geoBitDepthRefineSegmentation", "10"},
    {"refineSegmentationIDEVDist", "3"},
    {"refineSegmentationMaxNNVoxelDistanceLUT", "9"},
    {"refineSegmentationLambda", "3.5"},
    {"refineSegmentationIterationCount", "19"},

    // ___ PPI smoothing for Slicing Algorithm ___ //
    {"slicingRefineSegmentationIDEVDist", "3"},
    {"slicingRefineSegmentationMaxNNVoxelDistanceLUT", "9"},
    {"slicingRefineSegmentationLambda", "3.5"},
    {"slicingRefineSegmentationIterationCount", "19"},

    // ___ Patch generation ___ //   (patch segmentation)
    {"minPointCountPerCC", "16"},
    {"minNAPValuePerCC", "25"},
    {"newPatchSegmentationMaxPropagationDistance", "3"},

    // ___ Patch packing ___ //
    {"mapWidth", "2048"},
    {"minimumMapHeight", "2048"},

    // ___ Occupancy map downscaling ___ //
    {"omRefinementTreshold2", "1"},
    {"omRefinementTreshold4", "1"},  // TODO(lf): This does not correlate with the CTC (and TMC2). Deeper profiling might be necessary.

    // ___ 2D encoding parameters ___ //
    {"sizeGOP2DEncoding", "8"},
    {"occupancyEncodingPreset", "veryslow"},
    {"geometryEncodingPreset", "veryslow"},
    {"attributeEncodingPreset", "veryslow"}};



Preset preset_vox11_lossless = {
    // ___ General parameters __ //
    {"sizeGOF", "16"},

    // ___ Voxelization ___ //       (grid-based segmentation)
    {"geoBitDepthVoxelized", "10"},

    // ___ Normal computation ___ //
    {"normalComputationKnnCount", "9"},
    {"normalComputationMaxDiagonalStep", "13"},

    // ___ PPI smoothing  ___  //    (fast grid-based refine segmentation)
    {"geoBitDepthRefineSegmentation", "10"},
    {"refineSegmentationIDEVDist", "3"},
    {"refineSegmentationMaxNNVoxelDistanceLUT", "9"},
    {"refineSegmentationLambda", "3.5"},
    {"refineSegmentationIterationCount", "19"},

    // ___ PPI smoothing for Slicing Algorithm ___ //
    {"slicingRefineSegmentationIDEVDist", "3"},
    {"slicingRefineSegmentationMaxNNVoxelDistanceLUT", "9"},
    {"slicingRefineSegmentationLambda", "3.5"},
    {"slicingRefineSegmentationIterationCount", "19"},

    // ___ Patch generation ___ //   (patch segmentation)
    {"minPointCountPerCC", "16"},
    {"minNAPValuePerCC", "25"},
    {"newPatchSegmentationMaxPropagationDistance", "3"},

    // ___ Patch packing ___ //
    {"mapWidth", "2048"},
    {"minimumMapHeight", "2048"},

    // ___ Occupancy map downscaling ___ //
    {"omRefinementTreshold2", "1"},
    {"omRefinementTreshold4", "1"},  // TODO(lf): This does not correlate with the CTC (and TMC2). Deeper profiling might be necessary.

    // ___ 2D encoding parameters ___ //
    {"sizeGOP2DEncoding", "8"},
    {"occupancyEncodingPreset", "veryslow"},
    {"geometryEncodingPreset", "veryslow"},
    {"attributeEncodingPreset", "veryslow"},

    {"geometryEncodingIsLossless", "true"},
    {"attributeEncodingIsLossless", "true"},
    {"occupancyMapDSResolution", "1"},
    {"peakPerBlockBlockSize", "1"},

};

// NOLINTEND(cert-err58-cpp,bugprone-throwing-static-initialization)

void setPresetValues(const Preset& preset) {
    for (const auto& pair : preset) {
        uvgvpcc_enc::setParameterValue(pair.first, pair.second, true);
    }
}

// For voxel size 9, 10 and 11
void applyPresetCommon(const Parameters& param) {
    Preset selectedPreset;

    switch (param.geoBitDepthInput) {
        case 9:
            if (param.presetName == "fast") {
                selectedPreset = preset_vox9_fast;
            } else if (param.presetName == "slow") {
                selectedPreset = preset_vox9_slow;
            } else if (param.presetName == "nearLossless") {
                selectedPreset = preset_vox9_lossless;
            } else {
                assert(false);
            }
            break;
        case 10:
            if (param.presetName == "fast") {
                selectedPreset = preset_vox10_fast;
            } else if (param.presetName == "slow") {
                selectedPreset = preset_vox10_slow;
            } else if (param.presetName == "nearLossless") {
                selectedPreset = preset_vox10_lossless;
            } else {
                assert(false);
            }
            break;
        case 11:
            if (param.presetName == "fast") {
                selectedPreset = preset_vox11_fast;
            } else if (param.presetName == "slow") {
                selectedPreset = preset_vox11_slow;
            } else if (param.presetName == "nearLossless") {
                selectedPreset = preset_vox11_lossless;
            } else {
                assert(false);
            }
            break;
        default:
            uvgutils::Logger::log<uvgutils::LogLevel::ERROR>("LIBRARY INTERFACE", "In applyPresetCommon(), the geoBitDepthInput correspond to no preset: " +
                                                                    std::to_string(param.geoBitDepthInput) + ".\n");
            throw std::runtime_error("uvgVPCC log of type ERROR");
    }

    setPresetValues(selectedPreset);
}

}  // anonymous namespace

void applyPreset(Parameters& param) {
    if (param.geoBitDepthInput == 9 || param.geoBitDepthInput == 10 || param.geoBitDepthInput == 11) {
        applyPresetCommon(param);
        return;
    }

    if (param.geoBitDepthInput < 9) {
        if (param.presetName == "fast") {
            setPresetValues(preset_vox9_fast);
            // Apply voxelization
            setParameterValue("geoBitDepthVoxelized", std::to_string(param.geoBitDepthInput - 1), true);
            setParameterValue("geoBitDepthRefineSegmentation", std::to_string(param.geoBitDepthInput - 2), true);
        } else if (param.presetName == "slow") {
            setPresetValues(preset_vox9_slow);
            // Do not apply voxelization
            setParameterValue("geoBitDepthVoxelized", std::to_string(param.geoBitDepthInput), true);
            setParameterValue("geoBitDepthRefineSegmentation", std::to_string(param.geoBitDepthInput - 1), true);
        } else if (param.presetName == "nearLossless") {
            setPresetValues(preset_vox9_lossless);
            // Do not apply voxelization
            setParameterValue("geoBitDepthVoxelized", std::to_string(param.geoBitDepthInput), true);
            setParameterValue("geoBitDepthRefineSegmentation", std::to_string(param.geoBitDepthInput - 1), true);
        } else {
            assert(false);
        }  


        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
            "LIBRARY INTERFACE",
            "uvgVPCCenc can support most of the point cloud voxel sizes (or input bit depths). However, it is tested only for voxel 9, 10 "
            "and 11. Strange things may happened. The presets are tuned for those voxel sizes only.\n The current voxel size is: " +
                std::to_string(param.geoBitDepthInput) + ". The preset used is based on the preset 'vox9" + param.presetName +
                "'. Parameters link to the input bitdepth are changed accordingly.\n");
    }

    if (param.geoBitDepthInput > 11) {
        if (param.presetName == "fast") {
            setPresetValues(preset_vox11_fast);
            // Adjust the voxelization
            setParameterValue("geoBitDepthVoxelized", std::to_string(param.geoBitDepthInput - 1), true);
            setParameterValue("geoBitDepthRefineSegmentation", std::to_string(param.geoBitDepthInput - 2), true);
        } else if (param.presetName == "slow") {
            setPresetValues(preset_vox11_slow);
            // Adjust the non-voxelization
            setParameterValue("geoBitDepthVoxelized", std::to_string(param.geoBitDepthInput), true);
            setParameterValue("geoBitDepthRefineSegmentation", std::to_string(param.geoBitDepthInput - 1), true);
        } else if (param.presetName == "nearLossless") {
            setPresetValues(preset_vox11_lossless);
            // Adjust the non-voxelization
            setParameterValue("geoBitDepthVoxelized", std::to_string(param.geoBitDepthInput), true);
            setParameterValue("geoBitDepthRefineSegmentation", std::to_string(param.geoBitDepthInput - 1), true);
        } else {
            assert(false);
        }  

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
