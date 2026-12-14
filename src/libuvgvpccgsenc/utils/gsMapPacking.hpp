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

/// \file Shared packed-map layout logic, used identically by map generation, map encoding,
/// and VPS/bitstream generation so all three agree on exactly where each logical attribute
/// map lands in the packed video canvas.

#pragma once

#include <cstddef>
#include <memory>

#include "types.hpp"

namespace uvgvpccgs_enc {

// Logical map ids written by mapGeneration.cpp::writePatch().
inline constexpr size_t kMapGeo      = 0;
inline constexpr size_t kMapOpacity  = 1;
inline constexpr size_t kMapShBase   = 2;   // SH level L (0=DC/color, 1..14=AC bands 0..13) -> mapId 2+L
inline constexpr size_t kMapScale    = 18;
inline constexpr size_t kMapRotation = 19;

/// SH level count (DC + AC bands, 1..16) for this content. Constant for the whole sequence,
/// so reading it from the GOF's first frame is sufficient.
int shLevelCount(const std::shared_ptr<GOF>& gof);

/// Where logical map `mapId` lands in the packed scheme for the current p_->packingMode and
/// a given SH level count / cell size. Returns false if this mapId has no content for this
/// SH level count (a truncated SH band) -- caller must not write or allocate for it.
struct MapPlacement {
    size_t slot = 0;            // which frameMapSlot[]/bitstreamMaps[] entry (output stream)
    size_t pixelColOffset = 0;  // this map's cell offset within that slot's canvas, in pixels
    size_t pixelRowOffset = 0;
    size_t slotTotalWidth = 0;  // total pixel width of that slot's canvas
};
bool mapPlacement(size_t mapId, int numShLevels, size_t cellW, size_t cellH, MapPlacement& out);

/// Total pixel dimensions of a given output stream/slot for the current packingMode/numShLevels.
struct SlotDimensions {
    size_t width = 0;
    size_t height = 0;
};
SlotDimensions slotDimensions(size_t slot, int numShLevels, size_t cellW, size_t cellH);

/// True if output stream/slot `slot` holds only SH maps for the current packingMode (never for "all").
bool isShSlot(size_t slot);

}  // namespace uvgvpccgs_enc
