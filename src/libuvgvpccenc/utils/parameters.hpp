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
#include <string>
#include <vector>

#include "uvgutils/utils.hpp"


namespace uvgvpcc_enc {

enum class PresetName {
    Ultrafast,
    Veryfast,
    Fast,
    Medium,
    Slow,
    Veryslow,
    Nearlossless
};

inline constexpr std::array<std::pair<std::string_view, PresetName>, 7> presetNameTable{{
    {"ultrafast", PresetName::Ultrafast}, {"veryfast", PresetName::Veryfast},
    {"fast", PresetName::Fast},           {"medium", PresetName::Medium},
    {"slow", PresetName::Slow},           {"veryslow", PresetName::Veryslow},
    {"nearlossless", PresetName::Nearlossless},
}};

constexpr std::string_view toStringView(PresetName p) {
    for (const auto& [name, value] : presetNameTable) if (value == p) return name;
    return "unknown";
}

inline std::string toString(PresetName presetName) {
    return std::string(toStringView(presetName));
}

inline std::ostream& operator<<(std::ostream& os, PresetName presetName) {
    return os << toStringView(presetName);
}

// Configuration of the encoder, only const variable //
// Value here are default values non defined in presets. It is strongly NON-recommended to modify the values here. Use 'setParameter' or
// 'setParameters' function in the application instead.
struct Parameters {
    // ___ General parameters __ //
    size_t geoBitDepthInput; // number of bit used to store the input point cloud geometry coordinates
    PresetName presetName;
    size_t nbThreads = 0;            // Thread budget of uvgVPCCenc. 0 means the actual number of detected threads
    size_t nbThreadPCPart = 0;       // 0 means half of nbThreads (at least 1)
    size_t maxConcurrentFrames = 0;  // 0 means the actual value is set to the max(nbThreads,sizeGOF)
    bool doubleLayer = true;
    std::string logLevel = "INFO";
    bool errorsAreFatal = true;
    
    // ___ Debug parameters ___ //
    bool exportIntermediateFiles = false;
    bool exportStatistics = false;
    bool intermediateFilesDirTimeStamp = true;
    std::string intermediateFilesDir;
    bool timerLog = false;  // TODO(lf): remove and activate it if loglevel is profiling
    
    // ___ Activate or not some features ___ //
    bool lowDelayBitstream = false;
    
    
    size_t sizeGOF;
    
    // ___ Voxelization ___ //       (grid-based segmentation)
    size_t geoBitDepthShiftVoxel;  // number of bit to substract from the geoBitDepthInput to obtain the voxelized geometry bit depth. 

    


    // PPI segmentation //
    const std::vector<uvgutils::VectorN<double, 3>> projectionPlaneOrientations = {
        {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, {-1.0, 0.0, 0.0}, {0.0, -1.0, 0.0}, {0.0, 0.0, -1.0}}};
    const size_t projectionPlaneCount = 6;  // TODO(lf): move out from parameters ?

    // ___ Refine segmentation  ___  //    (fast grid-based refine segmentation)
    // TODO(lf)verify that all scale set by user are compatible
    // TODO(lf)check the config if all concerned parameters are poqwer of two
    size_t geoBitDepthShiftRS;  // number of bit to substract from the geoBitDepthInput to obtain the refine segmentation geometry bit depth. 
    
    // size_t SBPARSMaxNNVoxelDistanceLUT;
    // double SBPARSLambda;
    // size_t SBPARSIterationCount;
    
    bool useSBPA = true;
    bool applyRSOnInternalVoxels = false;
    bool discardInternalVoxels = false;
    size_t SBPARSMaxNNVoxelDistanceLUT;
    double SBPARSLambda; //TODO(lf) : float ?
    size_t SBPARSIterationCount;
    size_t SBPARSIDEVDist;

    // ___ Patch generation ___ //   (patch segmentation)
    // TODO(lf): add verification to avoid segfault because index out of bound (PSmaxAllowedDist2RawPointsDetection)
    // lf : for reworked function only. If the value is 4, the euclidian distance is 16.  // TODO(lf): the default value should be 2 I
    // guess // Nop, it should be 1 // TODO(lf): make sure to use <= instead of < in the for loop so to avoid this confusion.

    bool swapPPI = true; // swapPPI allows the Patch segmentation to create the 1st layer as the external hull of the point cloud
                         // When enabled, the projection mode is reversed :
                            // swapPPI = false : PPI(0,1,2) -> ProjectionMode = 0
                            //                   PPI(3,4,5) -> ProjectionMode = 1
                            // swapPPI = true  : PPI(0,1,2) -> ProjectionMode = 1
                            //                   PPI(3,4,5) -> ProjectionMode = 0
                         // The PPI value is modulated (+3 % 6) in the bistsream to have the correct Projection Mode in the decoder

    bool useLosslessPS = false;      // used in both PS and LPS

    size_t PSMaxPropagationDistance; // used in  both PS and LPS
     
    bool useLPS = true;
    size_t LPSminNAPValuePerCC;      // used only in LPS
    double LPSNAPValueFactorGeoBitDepthInput;     // used only in LPS
    size_t LPSRSVoxelDistancePropagation = 0; // used only in LPS   // if 0, it means 6 adjacent faces of the RS-voxel
    size_t reserveCountCC = 64;      // used in both PS and LPS

    // TODO(lf)there is a mix with patchPackingBlockSize // TODO(lf)rename it as blocSizeOccupancyMap or something like this
    // TODO(lf): must be a power of 2 ? So give the power of two and do only shifting, no division // might be
    // related to the different avaliable position of the projection plan of each path

    size_t distanceFiltering = 32; 
    size_t peakPerBlockBlockSize = 2; // peak per block filtering size (1 means deactivated) (separate nearby patch)

    // ___ Patch packing ___ //
    size_t mapWidth;  // TODO(lf)check if it is a multipl of occupancy resolution
    size_t minimumMapHeight;
    // TODO(lf): lf : As Joose explain to me, in theory, it would be the height which is constant and equals to 64*nbThreads
    
    bool interPatchPacking;
    double gpaTresholdIoU = 0.3;  // global patch allocation threshold for the intersection over union process

    // ___ Map generation ___ //
    size_t mapGenerationBackgroundValueAttribute = 128;
    size_t mapGenerationBackgroundValueGeometry = 128;
    std::string attributeBgFill = "bbpe";
    size_t blockSizeBBPE = 0;       // 0 means an automatic selection based on the chosen rate (BBPE+)
    bool useDirectAttributeMapConversion = true;
    bool dynamicMapHeight = true;
    
    // ___ 2D encoding parameters ___ //
    size_t intraFramePeriod = 64;  // TODO(lf): Not useful yet as a new 2D encoder is created for each GOF. (64 is default Kvazaar value. In
                                   // uvgVPCCenc, the value is indirectly set by 8 or 16, depending on the size of the 2D encoding GOP)
    bool encoderInfoSEI = false;

    // Occupancy map
    std::string occupancyEncoderName = "Kvazaar";
    bool occupancyEncodingIsLossless = true;
    std::string occupancyEncodingMode;
    std::string occupancyEncodingFormat = "YUV420";
    size_t occupancyEncodingNbThread =
        0;  // 0 by default means that this variable will have for value during execution a third of nbThreads (rounded up)
    size_t occupancyMapDSResolution;  // 'Rate' or 'qp' for the occupancy map (downscalling factor)
    std::string occupancyEncodingPreset;
    // size_t omRefinementTreshold2; // lf not supported yet
    // size_t omRefinementTreshold4; // lf not supported yet
    std::string occupancyFFmpegCodecName;  // Name of the codec as specified in ffmpeg documentation
    std::string occupancyFFmpegCodecOptions;
    std::string occupancyFFmpegCodecParams;

    // Geometry map
    std::string geometryEncoderName = "Kvazaar";
    bool geometryEncodingIsLossless = false;
    std::string geometryEncodingMode;
    std::string geometryEncodingFormat = "YUV420";
    size_t geometryEncodingNbThread =
        0;  // 0 by default means that this variable will have for value during execution a third of nbThreads (rounded up)
    size_t geometryEncodingQp;
    std::string geometryEncodingPreset;
    std::string geometryFFmpegCodecName;  // Name of the codec as specified in ffmpeg documentation
    std::string geometryFFmpegCodecOptions;
    std::string geometryFFmpegCodecParams;

    // Attribute map
    std::string attributeEncoderName = "Kvazaar";
    bool attributeEncodingIsLossless = false;
    std::string attributeEncodingMode;
    std::string attributeEncodingFormat = "YUV420";
    size_t attributeEncodingNbThread =
        0;  // 0 by default means that this variable will have for value during execution a third of nbThreads (rounded up)
    size_t attributeEncodingQp;
    std::string attributeEncodingPreset;
    std::string attributeFFmpegCodecName;  // Name of the codec as specified in ffmpeg documentation
    std::string attributeFFmpegCodecOptions;
    std::string attributeFFmpegCodecParams;

    // ___ Bitstream generation ___ //
    bool displayBitstreamGenerationFps = false;

    // ___ Miscellaneous ___ //
    // bool useEncoderCommand = false; // lf : All mention of this parameter has been commented. This might be usefull to support command line
    // 2D encoder in the futur.

    //// Normal computation (TMC2-based algorithm), not used by default ////
    size_t normalComputationKnnCount = 12; 
    size_t normalComputationMaxDiagonalStep = 8;
    size_t normalOrientationKnnCount = 4;
    size_t kdTreeMaxLeafSize = 10;  // TODO(lf)deprecated no ? (as there are other parameterrs for it, for each kdtree case)


    //// Patch segmentation (TMC-based algorithm), not used by default ////
    size_t PSmaxAllowedDist2RawPointsDetection = 5; // used only in PS
    size_t PSminPointCountPerCC = 5;                    // used only in PS    


    //// Constant accross presets and input voxel sizes ////
    size_t minLevel = 1;   
    size_t log2QuantizerSizeX = 4;
    size_t log2QuantizerSizeY = 4;
    size_t quantizerSizeX = static_cast<size_t>(1) << log2QuantizerSizeX; //TODO(lf): why is it in parameters?
    size_t quantizerSizeY = static_cast<size_t>(1) << log2QuantizerSizeY;
    size_t surfaceThickness = 4;
    size_t patchPackingBlockSize = 8;  // link in the bitsream to asps.asps_log2_patch_packing_block_size
    size_t spacePatchPacking = 0;
    size_t sizeGOP2DEncoding = 8;


};


extern const Parameters* p_;  // Const pointer to a non-const Parameter struct instance in parameters.cpp

void initializeParameterMap(Parameters& param);
void setParameterValue(const std::string& parameterName, const std::string& parameterValue, const bool& fromPreset);

}  // namespace uvgvpcc_enc