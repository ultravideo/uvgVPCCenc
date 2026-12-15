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

/// \file Library parameters related operations.

#include "parameters.hpp"

#include <iterator>
#include <numeric>
#include <string>
#include <unordered_map>

#include "uvgutils/log.hpp"
#include "uvgutils/parameterManager.hpp"

namespace uvgvpccgs_enc {

namespace {

uvgutils::ParameterMap parameterMap;

}  // anonymous namespace

void initializeParameterMap(Parameters& param) {
    using uvgutils::BOOL;
    using uvgutils::DOUBLE;
    using uvgutils::INT;
    using uvgutils::STRING;
    using uvgutils::UINT;
    parameterMap = {
        // ___ General parameters __ //
        {"geoPrecisionInput", {UINT, "", &param.geoPrecisionInput}},
        {"attrPrecisionInput", {UINT, "", &param.attrPrecisionInput}},
        {"presetName", {STRING, "veryslow,slow,fast,ultrafast", &param.presetName}},
        {"adaptiveQuantization", {BOOL, "", &param.adaptiveQuantization}},
        {"sizeGOF", {UINT, "", &param.sizeGOF}},  // TODO(lf)merge both gof size param ?
        {"nbThreadGSPart", {UINT, "", &param.nbThreadGSPart}},
        {"maxConcurrentFrames", {UINT, "", &param.maxConcurrentFrames}},
        {"logLevel",
         {STRING,
          std::accumulate(std::next(std::begin(uvgutils::LogLevelStr)), std::end(uvgutils::LogLevelStr), uvgutils::LogLevelStr[0],
                          [](const std::string& a, const std::string& b) { return a + "," + b; }),
          &param.logLevel}},
        // ___ Map generation parameters __ //
        {"minimumMapHeight", {UINT, "", &param.minimumMapHeight}},
        {"mapWidth", {UINT, "", &param.mapWidth}},
        {"packingMode", {STRING, "none,all,grouped", &param.packingMode}},
        {"implicitPacking", {BOOL, "", &param.implicitPacking}},
        {"enableGeometryPrediction", {BOOL, "", &param.enableGeometryPrediction}},
        {"geometryPredictionSegmentSize", {UINT, "", &param.geometryPredictionSegmentSize}},
        {"rawPatchDataArrangementMethod", {UINT, "0,1", &param.rawPatchDataArrangementMethod}},
        {"patchStripLength", {UINT, "", &param.patchStripLength}},
        {"patchMerging", {BOOL, "", &param.patchMerging}},
        {"raw3dOffsetAxisBitCountMinus1", {UINT, "", &param.raw3dOffsetAxisBitCountMinus1}},
        {"patchOrderShGroups", {BOOL, "", &param.patchOrderShGroups}},
        {"enableInterPatchSorting", {BOOL, "", &param.enableInterPatchSorting}},
        {"patchTilingMethod", {STRING, "default,skyline", &param.patchTilingMethod}},
        // ___ 2D encoding parameters __ //
        {"encoder2Dbitdepth", {UINT, "8,10", &param.encoder2Dbitdepth}},
        {"encoderInfoSEI",    {BOOL, "", &param.encoderInfoSEI}},
        {"singleParamSets",   {BOOL, "", &param.singleParamSets}},
        {"mapEncodingMode", {STRING, "AI,RA", &param.mapEncodingMode}},
        {"intraFramePeriod", {UINT, "", &param.intraFramePeriod}},
        {"sizeGOP2DEncoding", {UINT, "", &param.sizeGOP2DEncoding}},
        {"geometryEncodingQp", {UINT, "", &param.geometryEncodingQp}},
        {"geometryEncodingNbThread", {UINT, "", &param.geometryEncodingNbThread}},
        {"geometryEncodingIsLossless", {BOOL, "", &param.geometryEncodingIsLossless}},
        {"geometryEncodingPreset", {STRING, "", &param.geometryEncodingPreset}},
        {"attributeEncodingQp", {UINT, "", &param.attributeEncodingQp}},
        {"attributeShEncodingQp", {INT, "", &param.attributeShEncodingQp}},
        {"attributeEncodingNbThread", {UINT, "", &param.attributeEncodingNbThread}},
        {"attributeEncodingIsLossless", {BOOL, "", &param.attributeEncodingIsLossless}},
        {"attributeEncodingPreset", {STRING, "", &param.attributeEncodingPreset}},
        {"maskEncoding", {BOOL, "", &param.maskEncoding}},
        {"maskedResidual", {STRING, "pocs,mean,zero", &param.maskedResidual}},
    };
}

void setParameterValue(const std::string& parameterName, const std::string& parameterValue, const bool& fromPreset) {
    uvgutils::setParameterValue(parameterMap, parameterName, parameterValue, fromPreset);
}

}  // namespace uvgvpccgs_enc
