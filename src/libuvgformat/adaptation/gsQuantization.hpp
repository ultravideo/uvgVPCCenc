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

/// \file Gaussian Splatting adaptation: float-to-fixed-point quantization of geometry and
/// per-attribute (opacity, scale, rotation, spherical harmonics) values.

#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <unordered_map>
#include <vector>

#include "uvgformat/uvgFrame.hpp"
#include "uvgformat/uvgFramePayload.hpp"

namespace uvgformat::adaptation {

/// @brief Quantize raw (float/double) Gaussian Splat geometry and attributes using the active
/// library parameters (p_), same convention as voxelize().
///
/// Reads geoPrecisionInput, attrPrecisionInput, keepGeoRatio, rotationQuatCanonic,
/// convertSHToYUV and interleaveSH from uvgformat::p_. Initializes `payload` to the
/// GeometryGaussianSplatAttr10 or GeometryGaussianSplatAttr8 alternative (chosen by
/// attrPrecisionInput), quantizes position to geoPrecisionInput bits and each present
/// attribute to attrPrecisionInput bits using per-attribute bounding boxes, and records the
/// bounds used into `adaptMeta` so the quantization can be inverted.
/// All splats are preserved — no deduplication.
///
/// @param rawGeo    Per-splat position, in original floating-point coordinates.
/// @param rawAttrs  Per-splat attribute values keyed by original 3DGS PLY property name
///                  (opacity, scale_0..2, rot_0..3, f_dc_0..2, f_rest_0..44). Attributes not
///                  present in the input are simply absent from the map.
/// @param[out] payload    Set to the quantized Gaussian Splat payload.
/// @param[out] adaptMeta  Set to the bounds used for geometry and attribute quantization.
///
/// @throws std::runtime_error if attrPrecisionInput is not 8 or 10.
void adapt(std::vector<std::array<double, 3>>& rawGeo,
           std::unordered_map<std::string, std::vector<float>>& rawAttrs, uvgFramePayload& payload,
           AdaptMeta& adaptMeta);

}  // namespace uvgformat::adaptation
