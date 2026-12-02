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

/// \file Interface between uvgVPCCenc and the encoders of the FFmpeg library libavcodec, implementing 'abstract2DMapEncoder'.

#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "abstract2DMapEncoder.hpp"
#include "utils/types.hpp"

struct AVCodec;

/// A map video coded by a libavcodec encoder. The encoder and its options are given by the FFmpeg command line of the map
/// (occupancyFFmpeg, geometryFFmpeg or attributeFFmpeg), in the syntax of the ffmpeg tool: "-c:v libx265 -preset medium -crf 22".
/// uvgVPCCenc sets the picture size and format, the threads and the GOP structure of the encoding mode; the command line sets everything
/// else, the QP or the lossless coding included.
class EncoderFFmpeg : public Abstract2DMapEncoder {
public:
    /// Parses the command line and opens the encoder once on a small picture, so that an unknown encoder or option, or an invalid
    /// value, is reported when uvgVPCCenc is initialized rather than at the first GOF.
    EncoderFFmpeg(const ENCODER_TYPE& encoderType, const std::string& commandLine);
    static void initializeLogCallback();
    void encodeGOFMaps(const std::shared_ptr<uvgvpcc_enc::GOF>& gof) override;
    uint8_t codecGroupIdc() const override;

private:
    const AVCodec* codec_ = nullptr;
    std::vector<std::pair<std::string, std::string>> options_;  ///< The options of the command line, in their order
    std::string encoderName_;                                    ///< For the logs and the errors
};
