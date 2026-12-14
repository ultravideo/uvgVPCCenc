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

#include <array>
#include <cstddef>
#include <cstdint>

namespace uvgvpccgs_enc {

static constexpr size_t MAX_GOF_SIZE    = 16;
static constexpr size_t MAX_GS_MAP_SIZE = 20;

// packingMode == "grouped"'s non-SH-attrs stream (opacity, scale, rotation) is always exactly
// 3 maps, unaffected by SH degree -- a single fixed grid.
static constexpr size_t GS_PACKED_ATTR_NCOLS = 3;
static constexpr size_t GS_PACKED_ATTR_NROWS = 1;

struct GridDims {
    size_t cols;
    size_t rows;
};

// Grid dimensions (columns, rows) for packingMode == "all", indexed by SH degree (0-3).
// Chosen to exactly fit that degree's total map count (4 fixed maps + cumulative SH levels:
// 5/8/13/20 for degree 0/1/2/3) with minimal wasted cells. Edit directly to retune the packing.
static constexpr std::array<GridDims, 4> GS_PACKED_ALL_GRID_BY_DEGREE = {{
    {5, 1},  // degree 0: 5 maps
    {4, 2},  // degree 1: 8 maps
    {5, 3},  // degree 2: 13 maps
    {5, 4},  // degree 3: 20 maps
}};

// Grid dimensions for packingMode == "grouped"'s SH-only stream, indexed by SH degree (0-3).
// Chosen to exactly fit that degree's SH level count (1/4/9/16). Edit directly to retune.
static constexpr std::array<GridDims, 4> GS_PACKED_SH_GRID_BY_DEGREE = {{
    {1, 1},  // degree 0: 1 SH level
    {4, 1},  // degree 1: 4 SH levels
    {3, 3},  // degree 2: 9 SH levels
    {4, 4},  // degree 3: 16 SH levels
}};

}  // namespace uvgvpccgs_enc
