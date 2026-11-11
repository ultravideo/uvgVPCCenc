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

/// \file Common tools used by the uvgVPCCenc library.

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <sstream>

#include "uvgutils/utils.hpp"

namespace uvgvpcc_enc {

using typeGeometryInput = uint16_t;
using typeVoxelId = uint32_t;

const typeGeometryInput g_infiniteDepth = (std::numeric_limits<typeGeometryInput>::max)();
const size_t g_infinitenumber = (std::numeric_limits<size_t>::max)();
const typeVoxelId g_infinitePointIndex = (std::numeric_limits<typeVoxelId>::max)();
const size_t g_valueNotSet = (std::numeric_limits<size_t>::max)();

constexpr size_t INVALID_PATCH_INDEX = std::numeric_limits<size_t>::max();
constexpr size_t UNDEFINED_PARENT_VOXEL_ID = std::numeric_limits<size_t>::max();

// Projection Plane Index. ppi0 to ppi5 are the six planes of the bounding box. The other values mark an element without a projection plane:
// ppiBlank is used by the slice weaving, notAssigned marks an element without PPI, and undefinedParent a parent voxel of the slice-based
// PPI attribution whose PPI is decided after the other parents.
enum class PPI : uint8_t { ppi0, ppi1, ppi2, ppi3, ppi4, ppi5, ppiBlank, notAssigned, undefinedParent };

// Index of a projection plane in the arrays holding one element per plane
constexpr size_t toIndex(const PPI ppi) { return static_cast<size_t>(ppi); }
constexpr PPI toPPI(const size_t index) { return static_cast<PPI>(index); }
constexpr bool isProjectionPlane(const PPI ppi) { return toIndex(ppi) < 6; }

// lf: centralized memory handling //
constexpr size_t MAX_GOF_SIZE = 16; 


}  // namespace uvgvpcc_enc
