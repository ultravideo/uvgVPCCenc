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
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 ****************************************************************************/

#include "gsMapPacking.hpp"

#include <stdexcept>

#include "constants.hpp"
#include "parameters.hpp"
#include "uvgformat/uvgFrame.hpp"

namespace uvgvpccgs_enc {

int shLevelCount(const std::shared_ptr<GOF>& gof) {
    if (gof->frames.empty()) {
        return 16;  // fallback: assume full degree-3 content if no frame is available yet.
    }
    return 1 + gof->frames.front()->uvgframe->adaptMeta.shAcBandCount;
}

namespace {

// numShLevels is always exactly 1/4/9/16 (AC band count 0/3/8/15 + 1, gsQuantization.cpp adapt), so
// this recovers the degree exactly; rounds down defensively for any other value.
int degreeFromShLevels(int numShLevels) {
    if (numShLevels <= 1) return 0;
    if (numShLevels <= 4) return 1;
    if (numShLevels <= 9) return 2;
    return 3;
}

}  // namespace

bool mapPlacement(size_t mapId, int numShLevels, size_t cellW, size_t cellH, MapPlacement& out) {
    const size_t levels = static_cast<size_t>(numShLevels);
    const bool isShMap = mapId >= kMapShBase && mapId < kMapShBase + 16;  // mapId 2..17 (16 SH levels)
    const bool shPresent = isShMap && mapId < kMapShBase + levels;

    if (p_->packingMode == "none") {
        if (isShMap && !shPresent) {
            return false;
        }
        out = {mapId, 0, 0, cellW};
        return true;
    }

    if (p_->packingMode == "all") {
        size_t position = 0;
        if (mapId == kMapGeo) {
            position = 0;
        } else if (mapId == kMapOpacity) {
            position = 1;
        } else if (shPresent) {
            position = mapId;
        } else if (mapId == kMapScale) {
            position = 2 + levels;
        } else if (mapId == kMapRotation) {
            position = 3 + levels;
        } else {
            return false;  // truncated SH band, or unknown mapId
        }
        const size_t ncols = GS_PACKED_ALL_GRID_BY_DEGREE.at(degreeFromShLevels(numShLevels)).cols;
        const size_t col = position % ncols;
        const size_t row = position / ncols;
        out = {0, col * cellW, row * cellH, ncols * cellW};
        return true;
    }

    if (p_->packingMode == "grouped") {
        if (mapId == kMapGeo) {
            out = {0, 0, 0, cellW};
            return true;
        }
        if (mapId == kMapOpacity || mapId == kMapScale || mapId == kMapRotation) {
            const size_t position = (mapId == kMapOpacity) ? 0 : (mapId == kMapScale ? 1 : 2);
            const size_t ncols = GS_PACKED_ATTR_NCOLS;
            out = {1, (position % ncols) * cellW, (position / ncols) * cellH, ncols * cellW};
            return true;
        }
        if (shPresent) {
            const size_t position = mapId - kMapShBase;
            const size_t ncols = GS_PACKED_SH_GRID_BY_DEGREE.at(degreeFromShLevels(numShLevels)).cols;
            out = {2, (position % ncols) * cellW, (position / ncols) * cellH, ncols * cellW};
            return true;
        }
        return false;  // truncated SH band, or unknown mapId
    }

    throw std::runtime_error("mapPlacement: unknown packingMode '" + p_->packingMode + "'");
}

bool isShSlot(size_t slot) {
    if (p_->packingMode == "none") {
        return slot >= kMapShBase && slot < kMapShBase + 16;
    }
    if (p_->packingMode == "grouped") {
        return slot == 2;
    }
    return false;
}

SlotDimensions slotDimensions(size_t slot, int numShLevels, size_t cellW, size_t cellH) {
    if (p_->packingMode == "none") {
        return {cellW, cellH};
    }

    if (p_->packingMode == "all") {
        const GridDims grid = GS_PACKED_ALL_GRID_BY_DEGREE.at(degreeFromShLevels(numShLevels));
        return {grid.cols * cellW, grid.rows * cellH};
    }

    if (p_->packingMode == "grouped") {
        if (slot == 0) {
            return {cellW, cellH};  // geometry alone
        }
        if (slot == 1) {
            return {GS_PACKED_ATTR_NCOLS * cellW, GS_PACKED_ATTR_NROWS * cellH};  // fixed 3x1
        }
        if (slot == 2) {
            const GridDims grid = GS_PACKED_SH_GRID_BY_DEGREE.at(degreeFromShLevels(numShLevels));
            return {grid.cols * cellW, grid.rows * cellH};
        }
        return {0, 0};
    }

    throw std::runtime_error("slotDimensions: unknown packingMode '" + p_->packingMode + "'");
}

}  // namespace uvgvpccgs_enc
