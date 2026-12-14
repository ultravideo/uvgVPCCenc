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
 * SOFTWARE EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 * INCLUDING NEGLIGENCE OR OTHERWISE ARISING IN ANY WAY OUT OF THE USE OF THIS
 ****************************************************************************/

/// \file Entry point for the GS map encoding process.

#include "mapEncoding.hpp"

#include <memory>
#include <string>

#include "encoderKvazaar.hpp"
#include "mapEncodingStrategy.hpp"
#include "utils/constants.hpp"
#include "utils/parameters.hpp"
#include "uvgutils/log.hpp"

namespace uvgvpccgs_enc {

namespace {

EncoderArray                          mapEncoder;
std::unique_ptr<IMapEncodingStrategy> mapStrategy;

}  // anonymous namespace

namespace MapEncoding {

void initializeStaticParameters() {
    EncoderKvazaar::initializeLogCallback();
}

void initializeEncoderPointers() {
    mapStrategy = makeMapEncodingStrategy();
    mapStrategy->initEncoders(mapEncoder);
}

void encodeGOFMaps(std::shared_ptr<GOF> gof) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("MAP ENCODING",
                                                     "Encode maps of GOF " + std::to_string(gof->gofId) + ".\n");
    mapStrategy->encodeGOF(gof, mapEncoder);
}

}  // namespace MapEncoding

}  // namespace uvgvpccgs_enc
