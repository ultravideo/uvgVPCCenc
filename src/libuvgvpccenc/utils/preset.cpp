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
#include <string>
#include <utility>
#include <vector>

#include "parameters.hpp"
#include "uvgutils/log.hpp"

namespace uvgvpcc_enc {

namespace {

using Preset = std::vector<std::pair<const char*, const char*>>;


// NOLINTBEGIN(cert-err58-cpp,bugprone-throwing-static-initialization)
// The presets leave groupDilation to the encoder: it is turned on in double layer when the geometry or the attribute video is coded
// without the occupancy mask (RGB 4:4:4 attribute of the lossless presets, FFmpeg videos).
Preset preset_ultrafast = { 
    {"sizeGOF", "8"},
    {"doubleLayer", "False"},
    {"geoBitDepthShiftVoxel", "2"},
    {"geoBitDepthShiftRS", "3"},

    {"applyRSOnInternalVoxels", "False"},   
    {"refineSegmentationMaxNNVoxelDistanceLUT", "2"},
    {"refineSegmentationLambda", "3.5"},
    {"refineSegmentationIterationCount", "4"},
    {"LPSminNAPValuePerCC", "150"},
    {"PSMaxPropagationDistance", "1"},

    {"occupancyEncodingPreset", "superfast"},
    {"geometryEncodingPreset", "superfast"},
    {"attributeEncodingPreset", "superfast"},
    {"geometryMaskEncoding", "True"},
    {"attributeMaskEncoding", "True"},
    {"geometryBypassBgFill", "True"},
    {"attributeBypassBgFill", "True"},
    {"maskedResidual", "mean"},
    {"geometryEncodingBitDepth", "8"},
    {"attributeEncodingBitDepth", "8"},

    {"refineSegmentationIDEVDist", "1"},
    {"gpaTresholdIoU", "0.3"},
    {"LPSRSVoxelDistancePropagation", "1"},
};

Preset preset_veryfast = {
    {"sizeGOF", "8"},
    {"doubleLayer", "True"},
    {"geoBitDepthShiftVoxel", "2"},
    {"geoBitDepthShiftRS", "3"},

    {"applyRSOnInternalVoxels", "False"},
    {"refineSegmentationMaxNNVoxelDistanceLUT", "2"},
    {"refineSegmentationLambda", "3.5"},
    {"refineSegmentationIterationCount", "4"},

    {"LPSminNAPValuePerCC", "150"},
    {"PSMaxPropagationDistance", "1"},
    {"occupancyEncodingPreset", "superfast"},
    {"geometryEncodingPreset", "superfast"},
    {"attributeEncodingPreset", "superfast"},
    {"geometryMaskEncoding", "True"},
    {"attributeMaskEncoding", "True"},
    {"geometryBypassBgFill", "True"},
    {"attributeBypassBgFill", "True"},
    {"maskedResidual", "mean"},
    {"geometryEncodingBitDepth", "8"},
    {"attributeEncodingBitDepth", "8"},

    {"refineSegmentationIDEVDist", "1"},
    {"gpaTresholdIoU", "0.3"},
    {"LPSRSVoxelDistancePropagation", "1"},
};

Preset preset_fast = {
    {"sizeGOF", "8"},
    {"doubleLayer", "True"},
    {"geoBitDepthShiftVoxel", "1"},
    {"geoBitDepthShiftRS", "2"},

    {"applyRSOnInternalVoxels", "True"},
    {"refineSegmentationMaxNNVoxelDistanceLUT", "5"},
    {"refineSegmentationLambda", "5.0"},
    {"refineSegmentationIterationCount", "6"},

    {"LPSminNAPValuePerCC", "200"},
    {"PSMaxPropagationDistance", "1"},
    {"occupancyEncodingPreset", "fast"},
    {"geometryEncodingPreset", "fast"},
    // Larger geometry inter blocks with the rd 0 mode decision of this Kvazaar preset (see geometryEncodingPuDepthInter)
    {"geometryEncodingPuDepthInter", "1-2"},
    {"attributeEncodingPreset", "fast"},
    {"geometryMaskEncoding", "True"},
    {"attributeMaskEncoding", "True"},
    {"geometryBypassBgFill", "True"},
    {"attributeBypassBgFill", "True"},
    {"maskedResidual", "mean"},
    {"geometryEncodingBitDepth", "8"},
    {"attributeEncodingBitDepth", "8"},

    {"refineSegmentationIDEVDist", "1"},
    {"gpaTresholdIoU", "0.0"},
    {"LPSRSVoxelDistancePropagation", "2"},

};

Preset preset_medium = {
    {"sizeGOF", "16"},
    {"doubleLayer", "True"},
    {"geoBitDepthShiftVoxel", "1"},
    {"geoBitDepthShiftRS", "2"},

    {"applyRSOnInternalVoxels", "True"},
    {"refineSegmentationMaxNNVoxelDistanceLUT", "5"},
    {"refineSegmentationLambda", "5.0"},
    {"refineSegmentationIterationCount", "6"},

    {"LPSminNAPValuePerCC", "200"},
    {"PSMaxPropagationDistance", "1"},
    {"occupancyEncodingPreset", "medium"},
    {"geometryEncodingPreset", "medium"},
    // Larger geometry inter blocks with the rd 0 mode decision of this Kvazaar preset (see geometryEncodingPuDepthInter)
    {"geometryEncodingPuDepthInter", "0-2"},
    {"attributeEncodingPreset", "medium"},
    {"geometryMaskEncoding", "True"},
    {"attributeMaskEncoding", "True"},
    {"geometryBypassBgFill", "True"},
    {"attributeBypassBgFill", "True"},
    {"maskedResidual", "pocs"},
    {"geometryEncodingBitDepth", "8"},
    {"attributeEncodingBitDepth", "8"},

    {"refineSegmentationIDEVDist", "1"},
    {"gpaTresholdIoU", "0.0"},
    {"LPSRSVoxelDistancePropagation", "3"},

};

Preset preset_slow = {
    {"sizeGOF", "16"},
    {"doubleLayer", "True"},
    {"geoBitDepthShiftVoxel", "0"},
    {"geoBitDepthShiftRS", "1"},

    {"applyRSOnInternalVoxels", "True"},
    {"refineSegmentationMaxNNVoxelDistanceLUT", "9"},
    {"refineSegmentationLambda", "5.0"},
    {"refineSegmentationIterationCount", "20"},

    {"LPSminNAPValuePerCC", "200"},
    {"PSMaxPropagationDistance", "1"},

    {"occupancyEncodingPreset", "slow"},
    {"geometryEncodingPreset", "slow"},
    {"attributeEncodingPreset", "slow"},
    {"geometryMaskEncoding", "True"},
    {"attributeMaskEncoding", "True"},
    {"geometryBypassBgFill", "True"},
    {"attributeBypassBgFill", "True"},
    {"maskedResidual", "pocs"},
    {"geometryEncodingBitDepth", "10"},
    {"attributeEncodingBitDepth", "10"},

    {"refineSegmentationIDEVDist", "2"},
    {"gpaTresholdIoU", "0.0"},
    {"LPSRSVoxelDistancePropagation", "4"},

};

Preset preset_veryslow = { 
    {"sizeGOF", "16"},
    // The random access 2D GOP of the CTC HM configurations of TMC2, with its QP hierarchy (setCtcPictureQps, encoderKvazaar.cpp).
    {"sizeGOP2DEncoding", "16"},
    {"doubleLayer", "True"},
    {"geoBitDepthShiftVoxel", "0"},
    {"geoBitDepthShiftRS", "1"},

    {"applyRSOnInternalVoxels", "True"},
    {"refineSegmentationMaxNNVoxelDistanceLUT", "9"},
    {"refineSegmentationLambda", "5.0"},
    {"refineSegmentationIterationCount", "20"},

    {"LPSminNAPValuePerCC", "200"},
    {"PSMaxPropagationDistance", "1"}, // TODO(lf): put it out, just for the lossless presets ?

    {"occupancyEncodingPreset", "veryslow"},
    {"geometryEncodingPreset", "veryslow"},
    {"attributeEncodingPreset", "veryslow"},
    {"geometryMaskEncoding", "True"},
    {"attributeMaskEncoding", "True"},
    {"geometryBypassBgFill", "True"},
    {"attributeBypassBgFill", "True"},
    {"maskedResidual", "pocs"},
    {"geometryEncodingBitDepth", "10"},
    {"attributeEncodingBitDepth", "10"},

    {"refineSegmentationIDEVDist", "2"},
    {"gpaTresholdIoU", "0.0"},
    {"LPSRSVoxelDistancePropagation", "5"},

};

// placebo: the best coding efficiency, at an encoding time that no practical use can afford. It is not part of the uvgVPCCenc
// presets ladder (ultrafast to veryslow, all meant for practical encoding) nor of the CI.
// Tried: the Kvazaar placebo preset for the three videos instead of veryslow: a worse PCQM BD-rate in AI, RA and LD, and a slower
// encoding. Kvazaar placebo only adds mv-rdo, cu-split-termination off and early-skip 0, which act on the inter pictures, the far
// layers of AI included.
Preset preset_placebo = {
    {"useSBPA", "False"},
    {"sizeGOF", "16"},
    {"doubleLayer", "True"},
    {"geoBitDepthShiftVoxel", "0"},
    {"geoBitDepthShiftRS", "1"},

    {"refineSegmentationMaxNNVoxelDistanceLUT", "9"},
    {"refineSegmentationLambda", "2.8"},
    {"refineSegmentationIterationCount", "50"},

    {"LPSminNAPValuePerCC", "50"},
    {"PSMaxPropagationDistance", "1"},

    {"occupancyEncodingPreset", "veryslow"},
    {"geometryEncodingPreset", "veryslow"},
    {"attributeEncodingPreset", "veryslow"},
    {"geometryMaskEncoding", "True"},
    {"attributeMaskEncoding", "True"},
    {"geometryBypassBgFill", "True"},
    {"attributeBypassBgFill", "True"},
    {"maskedResidual", "pocs"},
    {"geometryEncodingBitDepth", "10"},
    {"attributeEncodingBitDepth", "10"},

    {"refineSegmentationIDEVDist", "6"},
    {"gpaTresholdIoU", "0.0"},
    {"LPSRSVoxelDistancePropagation", "5"},
};

// The lossless presets decode to the same point cloud, the source. losslessSlow aims at the smallest bitstream whatever the encoding
// time, losslessFast at the fastest encoding whatever the size.
Preset preset_losslessFast = {
    {"sizeGOF", "8"},
    {"doubleLayer", "True"},
    {"geoBitDepthShiftVoxel", "0"},
    {"geoBitDepthShiftRS", "1"},

    {"applyRSOnInternalVoxels", "True"},
    {"refineSegmentationMaxNNVoxelDistanceLUT", "9"},
    {"refineSegmentationLambda", "5.0"},
    {"refineSegmentationIterationCount", "3"}, // more iterations do not reduce the size in lossless
    {"LPSminNAPValuePerCC", "0"},
    {"PSMaxPropagationDistance", "8"},

    {"refineSegmentationIDEVDist", "6"},
    {"gpaTresholdIoU", "0.0"},
    {"LPSRSVoxelDistancePropagation", "5"},


    {"occupancyEncodingPreset", "ultrafast"},
    {"geometryEncodingPreset", "ultrafast"},
    {"attributeEncodingPreset", "ultrafast"},
    {"geometryMaskEncoding", "True"},
    {"geometryBypassBgFill", "True"},
    {"maskedResidual", "pocs"},
    
    // Parameters linked to the lossless presets only
    {"geometryEncodingIsLossless", "True"},
    {"attributeEncodingIsLossless", "True"},
    {"useLosslessPS", "True"},
    {"peakPerBlockBlockSize", "1"},
    {"occupancyMapDSResolution", "1"},
    {"blockSizeBBPE","2"},
    {"attributeEncodingFormat", "RGB444"}, // colours decoded exactly (HEVC444 codec group)
};

Preset preset_losslessSlow = {
    {"sizeGOF", "16"},
    {"doubleLayer", "True"},
    {"geoBitDepthShiftVoxel", "0"},
    {"geoBitDepthShiftRS", "1"},

    {"applyRSOnInternalVoxels", "True"},
    {"refineSegmentationMaxNNVoxelDistanceLUT", "9"},
    {"refineSegmentationLambda", "5.0"},
    {"refineSegmentationIterationCount", "3"}, // more iterations do not reduce the size in lossless
    {"LPSminNAPValuePerCC", "0"},
    {"PSMaxPropagationDistance", "8"},

    {"refineSegmentationIDEVDist", "6"},
    {"gpaTresholdIoU", "0.0"},
    {"LPSRSVoxelDistancePropagation", "5"},


    {"occupancyEncodingPreset", "veryslow"},
    {"geometryEncodingPreset", "veryslow"},
    {"attributeEncodingPreset", "veryslow"},
    {"geometryMaskEncoding", "True"},
    {"geometryBypassBgFill", "True"},
    {"maskedResidual", "pocs"},
    
    // Parameters linked to the lossless presets only
    {"geometryEncodingIsLossless", "True"},
    {"attributeEncodingIsLossless", "True"},
    {"useLosslessPS", "True"},
    {"peakPerBlockBlockSize", "1"},
    {"occupancyMapDSResolution", "1"},
    {"blockSizeBBPE","2"},
    {"attributeEncodingFormat", "RGB444"}, // colours decoded exactly (HEVC444 codec group)
};

Preset inputBitDepthAdaptation_voxel9 = {
    {"mapWidth", "576"},
    {"minimumMapHeight", "576"},
    {"LPSNAPValueFactorGeoBitDepthInput", "0.5"}, 
};
Preset inputBitDepthAdaptation_voxel10 = {
    {"mapWidth", "1024"},
    {"minimumMapHeight", "1024"},
    {"LPSNAPValueFactorGeoBitDepthInput", "1"}, 
};
Preset inputBitDepthAdaptation_voxel11 = {
    {"mapWidth", "2048"},
    {"minimumMapHeight", "2048"},
    {"LPSNAPValueFactorGeoBitDepthInput", "2"}, 
};
// The encoding mode presets, applied after the preset and the voxel size adaptation, before the user parameters.
// A mode sets two independent things:
// - the 2D video coding of the occupancy, geometry and attribute maps by Kvazaar (picture types and references, encoderKvazaar.cpp);
// - the V-PCC patch packing across frames (patch positions and inter patches of the atlas).
// AI
// - 2D video coding: occupancy map, every picture intra. Geometry and attribute maps in single layer, every picture intra; in double
//   layer, the near layer picture of a frame is intra and its far layer picture is predicted from it (period 2, gop 0).
// - V-PCC patch packing: each frame packed on its own, I atlas frames.
// RA
// - 2D video coding: occupancy map in low delay (each picture predicted from previous pictures). Geometry and attribute maps in
//   random access (hierarchical GOP of sizeGOP2DEncoding pictures); in double layer, the near and far layer pictures of a frame are
//   consecutive pictures of the video.
// - V-PCC patch packing: the GOF packed at once, the patch chains spanning the GOF at one shared position (union patches, TMC2
//   globalPatchAllocation), then the other patches frame after frame, a patch matched with a patch of the previous frame first
//   trying its position (constrained patch packing, TMC2 constrainedPack), P atlas frames.
// LD
// - 2D video coding: every map in low delay. Geometry and attribute maps in double layer: each near layer picture refers to the
//   previous near layer picture, each far layer picture to the near layer picture of its frame.
// - V-PCC patch packing: each frame packed after the previous frame of its GOF, a patch matched with a patch of the previous frame
//   first trying its position (constrained patch packing, TMC2 constrainedPack without globalPatchAllocation), P atlas frames.
Preset mode_AI = {
    {"occupancyEncodingMode", "AI"},
    {"geometryEncodingMode", "AI"},
    {"attributeEncodingMode", "AI"},
    {"interPatchPacking", "0"},
    {"constrainedPatchPacking", "0"},
};
Preset mode_RA = {
    {"occupancyEncodingMode", "RA"},
    {"geometryEncodingMode", "RA"},
    {"attributeEncodingMode", "RA"},
    {"interPatchPacking", "1"},
    {"constrainedPatchPacking", "1"},
};
Preset mode_LD = {
    {"occupancyEncodingMode", "LD"},
    {"geometryEncodingMode", "LD"},
    {"attributeEncodingMode", "LD"},
    {"interPatchPacking", "0"},
    {"constrainedPatchPacking", "1"},
};
// NOLINTEND(cert-err58-cpp,bugprone-throwing-static-initialization)

void setPresetValues(const Preset& preset) {
    for (const auto& pair : preset) {
        uvgvpcc_enc::setParameterValue(pair.first, pair.second, true);
    }
}

}  // anonymous namespace

void applyPreset(Parameters& param) {

    if (param.presetName == PresetName::Ultrafast) setPresetValues(preset_ultrafast);
    else if (param.presetName == PresetName::Veryfast) setPresetValues(preset_veryfast);
    else if (param.presetName == PresetName::Fast) setPresetValues(preset_fast);
    else if (param.presetName == PresetName::Medium) setPresetValues(preset_medium);
    else if (param.presetName == PresetName::Slow) setPresetValues(preset_slow);
    else if (param.presetName == PresetName::Veryslow) setPresetValues(preset_veryslow);
    else if (param.presetName == PresetName::Placebo) setPresetValues(preset_placebo);
    else if (param.presetName == PresetName::LosslessFast) setPresetValues(preset_losslessFast);
    else if (param.presetName == PresetName::LosslessSlow) setPresetValues(preset_losslessSlow);
    else assert(false);
    
    if (param.geoBitDepthInput <= 9) setPresetValues(inputBitDepthAdaptation_voxel9);
    else if (param.geoBitDepthInput == 10) setPresetValues(inputBitDepthAdaptation_voxel10);
    else if (param.geoBitDepthInput >= 11) setPresetValues(inputBitDepthAdaptation_voxel11);
    else assert(false);

    if (param.mode == Mode::AI) setPresetValues(mode_AI);
    else if (param.mode == Mode::RA) setPresetValues(mode_RA);
    else if (param.mode == Mode::LD) setPresetValues(mode_LD);
    else assert(false);

    if (param.presetName == PresetName::Placebo) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
            "LIBRARY INTERFACE",
            "The preset 'placebo' aims at the best coding efficiency, at an encoding time that no practical use can afford. It is a "
            "theoretical preset, outside the uvgVPCCenc presets ladder (ultrafast to veryslow), which are meant for practical encoding. "
            "Use 'veryslow' for the best coding efficiency in practice.\n");
    }

    if (param.geoBitDepthInput < 9) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
            "LIBRARY INTERFACE",
            "uvgVPCCenc can support most of the point cloud voxel sizes (or input bit depths). However, it is tested only for voxel 9, 10 "
            "and 11. The presets are tuned for those voxel sizes only.\n The current voxel size is: " +
                std::to_string(param.geoBitDepthInput) + ". The preset used is based on the preset 'inputBitDepthAdaptation_voxel9' " + toString(param.presetName) +
                "'.\n");
    }

    if (param.geoBitDepthInput > 11) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
            "LIBRARY INTERFACE",
            "uvgVPCCenc can support most of the point cloud voxel sizes (or input bit depths). However, it is tested only for voxel 9, 10 "
            "and 11. Strange things may happened. The presets are tuned for those voxel sizes only.\n The current voxel size is: " +
                std::to_string(param.geoBitDepthInput) + ". The preset used is based on the preset 'inputBitDepthAdaptation_voxel11' " +  toString(param.presetName) +
                "'.\n");
    }
}

}  // namespace uvgvpcc_enc
