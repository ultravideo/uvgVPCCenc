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

/// \file 3D Gaussian Splatting PLY extraction (internal). Reads raw PLY properties into
/// float/double arrays and hands them to adaptation::adapt() for quantization -- this file
/// itself performs no quantization, only miniply I/O and raw-value sanitization.

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "miniply.h"
#include "uvgformat/uvgFrame.hpp"

namespace uvgformat {

/// @brief Load a 3D Gaussian Splatting PLY file from an already-opened miniply reader positioned on the vertex element.
///
/// The vertex rows come either from vertexRows (the raw binary rows read directly from the file, byte-swapped when
/// swapBytes) or, when vertexRows is null, from the reader (reader.load_element() called). Extracts raw position/attribute values, drops any splat
/// with a non-finite value, then calls adaptation::adapt() to quantize positions to
/// geoPrecisionInput bits and each attribute to attrPrecisionInput bits using per-attribute
/// bounding boxes. All splats are preserved -- no deduplication.
/// Populates result->adaptMeta with the bounds used for both geometry and attributes so the
/// quantization can be inverted downstream.
///
/// @throws std::runtime_error if attrPrecisionInput is not set (== 0).
std::shared_ptr<uvgFrame> loadGaussianSplat(miniply::PLYReader& reader,
                                             const uint8_t* vertexRows,
                                             bool swapBytes,
                                             const std::string& filePath,
                                             size_t frameNumber);


}  // namespace uvgformat
