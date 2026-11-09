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

/// \file Main file of the uvgVPCCenc library. Defines the public API.

#pragma once

#include <cstddef>
#include <memory>
#include <mutex>
#include <queue>
#include <semaphore>
#include <string>
#include <vector>

#include "uvgformat/uvgFrame.hpp"
#include "v3cbitstream.hpp"

namespace uvgvpcc_enc {

/// @brief API of the uvgVPCCenc library
namespace API {

using VUT = uvgv3cbitstream::VUT;
using v3c_unit = uvgv3cbitstream::v3c_unit;
using v3c_unit_batch = uvgv3cbitstream::v3c_unit_batch;
using v3c_unit_stream = uvgv3cbitstream::v3c_unit_stream;

// Call order: setParameter... -> initializeEncoder -> encodeFrame... -> emptyFrameQueue -> stopEncoder. One sequence per process.
// Errors are reported by exceptions derived from std::exception, with a message: std::logic_error for a call out of this order, other types
// for an invalid parameter, an invalid frame or a failure during the encoding.

void initializeEncoder();
void setParameter(const std::string& parameterName, const std::string& parameterValue);
// Thread-safe: concurrent calls are serialized, and the frames are encoded in the order of the calls.
// Precondition: every point coordinate of the frame is below 2^geoBitDepthInput. It is checked only by an assert in debug builds, a
// violation is undefined behavior in release builds. uvgformat::API::loadPly drops the points that do not respect it.
void encodeFrame(std::shared_ptr<uvgformat::uvgFrame> frame, v3c_unit_stream* output);
// Waits for the end of the encoding of all the frames given to encodeFrame. It ends the sequence: encodeFrame can't be called afterwards.
void emptyFrameQueue();
void stopEncoder();

}  // namespace API

};  // namespace uvgvpcc_enc
