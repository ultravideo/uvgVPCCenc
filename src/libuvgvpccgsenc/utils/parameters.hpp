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

#include <cstddef>
#include <string>

#include "uvgutils/parameterManager.hpp"


namespace uvgvpccgs_enc {

/// @brief Encoder parameters for the GS encoding pipeline.
struct Parameters {
    size_t geoPrecisionInput = 0;   // Must be set before initializeFormat().
    size_t attrPrecisionInput = 0;  // Required for Gaussian Splat loading. Bit depth for attribute quantization.
    std::string presetName;  // veryslow (default), slow, fast, ultrafast (utils/preset.cpp)
    // Adaptive quantization with importance scores (set by the preset: on for veryslow and slow). The scores come from
    // uvgformat (importanceColmapPath or importanceScoresPath); the application passes this value to uvgformat.
    bool adaptiveQuantization = false;
    size_t sizeGOF = 1;
    size_t nbThreadGSPart = 0;       // 0 means the actual number of detected threads
    size_t maxConcurrentFrames = 0;  // 0 means the actual value is set to 4 times sizeGOF
    std::string logLevel = "INFO";


    // Map generation parameters
    size_t minimumMapHeight = 8;  // the map grows with the patches (608 gave larger maps, same size and quality)
    size_t mapWidth = 1024;
    // "none" = 20 independent streams, "all" = all 20 maps in one tall video,
    // "grouped" = geometry alone + non-SH attrs packed + SH packed (3 streams)
    std::string packingMode = "grouped";
    bool implicitPacking = true; // Implicit (as TMC2): regions on a grid in raster order, only the grid size in the VPS; false: explicit region boxes
    bool enableGeometryPrediction = true;  // code each geometry value as the residual to the previous point (gs_geometry_prediction)
    // Points per segment, the first one is coded as it is. Large: the geometry is lossless by default (no drift).
    // 2^24: one anchor per patch in practice (a longer patch only gets another anchor). TMC2 28.1 / FDIS d20 read
    // gsgp_segment_size_minus1 on 32 bits; TMC2 28.0 stored it on 16 bits (and needed patches split at 65535 points).
    size_t geometryPredictionSegmentSize = 1UL << 24;
    size_t rawPatchDataArrangementMethod = 0; // 0 = Vertical arangement, 1 = vertical planar arrangement (square block patch packing)
    // 0: square patches (width = next power of 2 of sqrt(pixels)). Otherwise strip patches of this height, as TMC2
    // (width = ceil(pixels / patchStripLength), after its transposition): vertical neighbours are close in the point
    // order. 256 with the shelf tiler ("default"): about TMC2's efficiency at the map size of square patches.
    size_t patchStripLength = 256;
    // Merge the patches of the same SH bit depth whose points fit together in one 2^encoder2Dbitdepth box, as TMC2 GS
    // (PCCGSPatchGenerator::mergePatchesByAABB: greedy first fit in block order, two passes). The merged patch starts
    // at the minimum of its points, rounded down to the raw 3D offset step: needs the explicit raw 3D offset mode.
    bool patchMerging = true;
    // ath_raw_3d_offset_axis_bit_count_minus1 with patchMerging (explicit mode): offset step 2^(geo3D - 1 - this),
    // 13 as TMC2 GS (step 16 for 18-bit positions).
    size_t raw3dOffsetAxisBitCountMinus1 = 13;
    // Order the patches by SH bit depth reduction first, then by size (TMC2 GS packing order), instead of by size only.
    // Defaults merging + SH order + skyline: BD-rate -3.0 %, encode time +2.5 % (7 CTC seq, veryslow + AQ, 095f86f7).
    bool patchOrderShGroups = true;
    bool enableInterPatchSorting = false; // If enabled, sort patches based on reference patch and inter-patch sorting method (currently only morton order is supported)
    std::string patchTilingMethod = "skyline"; // "skyline": bottom-left first fit on a skyline; "default": shelf packing

    // 2D encoding parameters
    size_t encoder2Dbitdepth = 10;
    bool encoderInfoSEI = false;
    std::string mapEncodingMode = "RA";
    size_t intraFramePeriod = 8;
    size_t sizeGOP2DEncoding = 8;
    size_t geometryEncodingQp = 0;
    size_t geometryEncodingNbThread = 0;  // 0 means the actual number of detected threads
    bool geometryEncodingIsLossless = true;
    std::string geometryEncodingPreset = "veryslow";
    size_t attributeEncodingQp = 0;
    int attributeShEncodingQp = -1;  // QP of the SH videos, -1 means attributeEncodingQp
    size_t attributeEncodingNbThread = 0;  // 0 means the actual number of detected threads
    bool attributeEncodingIsLossless = false;
    std::string attributeEncodingPreset = "veryslow";
    // Pass the pixels with a Gaussian to Kvazaar as a mask (kvz_picture::data_mask), so that the empty pixels do not
    // affect any encoding decision. Requires a Kvazaar version with data_mask support.
    bool maskEncoding = false;
    // Residual Kvazaar codes for the masked pixels with maskEncoding (Kvazaar --mask-residual): "pocs" makes the block
    // cheap to code, "mean" is the mean of the valid residual, "zero" is zero. Transform-skip and lossless blocks (the
    // geometry by default) always use zero.
    std::string maskedResidual = "pocs";
    bool singleParamSets = false;  // Send VPS, ASPS, AFPS only in the first GOF
};

extern const Parameters* p_;

void initializeParameterMap(Parameters& param);
void setParameterValue(const std::string& name, const std::string& value, const bool& fromPreset);

}  // namespace uvgvpccgs_enc
