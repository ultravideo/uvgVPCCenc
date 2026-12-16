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

#include "patchPacking.hpp"

#include <algorithm>
#include <cmath>

#include "uvgvpccgsenc/uvgvpccgsenc.hpp"
#include "utils/parameters.hpp"
#include "uvgutils/utils.hpp"

namespace uvgvpccgs_enc::PatchPacking {

void framePatchPacking(std::shared_ptr<FrameContext> frame) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH PACKING GS", "Pack patches of frame " + std::to_string(frame->frameId) + ".\n");

    const uint8_t nbComponentsPerPatch = 3;  // x, y, z

    // Old tiling method: simple shelf packing
    size_t posX = 0;
    size_t posY = 0;
    size_t rowMaxHeight = 0;
    const auto tile_patch_old = [&posX, &posY, &rowMaxHeight](const auto& patch) {
        if (posX + patch.get().width_ > p_->mapWidth) {
            // Patch does not fit on the current shelf: open a new one.
            posY += rowMaxHeight;
            rowMaxHeight = 0;
            posX = 0;
            patch.get().PosX_ = 0;
            patch.get().PosY_ = posY;
            posX = patch.get().width_;
            rowMaxHeight = patch.get().height_;
        } else {
            patch.get().PosX_ = posX;
            patch.get().PosY_ = posY;
            posX += patch.get().width_;
            rowMaxHeight = std::max<size_t>(rowMaxHeight, patch.get().height_);
            if (posX == p_->mapWidth) {
                posY += rowMaxHeight;
                rowMaxHeight = 0;
                posX = 0;
            }
        }
    }; 

    // Skyline bottom-left first fit ("skyline"): each patch goes to the lowest position where it fits on top of the
    // patches already placed (leftmost on ties). A fast stand-in for TMC2 GS's first fit on an occupancy map: it does not
    // fill holes under overhangs, which the largest-first order makes rare. O(mapWidth x patch width) per patch, where
    // MaxRects (BL) grew with the number of free rectangles (musical, 9721 patches: 17x the encoding time).
    std::vector<uint64_t> skyline(p_->mapWidth, 0);
    uint64_t skylineTop = 0;
    // Lowest (then leftmost) position of a w-wide patch on skyline sky.
    const auto skyline_find = [](const std::vector<uint64_t>& sky, uint64_t w, uint64_t& bestX, uint64_t& bestY) {
        bestX = 0;
        bestY = UINT64_MAX;
        for (uint64_t x = 0; x + w <= p_->mapWidth; ++x) {
            const uint64_t y = *std::max_element(sky.begin() + static_cast<std::ptrdiff_t>(x),
                                                 sky.begin() + static_cast<std::ptrdiff_t>(x + w));
            if (y < bestY) {
                bestY = y;
                bestX = x;
                if (y == 0) break;
            }
        }
    };
    const auto skyline_place = [&skyline_find](std::vector<uint64_t>& sky, uint64_t& top, Patch& patch) {
        uint64_t bestX = 0;
        uint64_t bestY = 0;
        skyline_find(sky, patch.width_, bestX, bestY);
        patch.PosX_ = bestX;
        patch.PosY_ = bestY;
        std::fill(sky.begin() + static_cast<std::ptrdiff_t>(bestX), sky.begin() + static_cast<std::ptrdiff_t>(bestX + patch.width_), bestY + patch.height_);
        top = std::max(top, bestY + patch.height_);
    };
    const auto tile_patch_skyline = [&skyline, &skylineTop, &skyline_place](const auto& patch) {
        skyline_place(skyline, skylineTop, patch.get());
    };

    // Patch rectangle (width_, height_) for a strip length (rows).
    const auto set_patch_shape = [&](Patch& p, size_t stripLength) {
        const size_t nPixels = p.point_indices_.size() * nbComponentsPerPatch;
        const size_t sqrtWidth = static_cast<size_t>(std::ceil(std::sqrt(static_cast<double>(p.point_indices_.size()))));
        if (stripLength > 0) {
            p.width_ = std::min(p_->mapWidth, std::max(1UL, (nPixels + stripLength - 1) / stripLength));
        } else if (nPixels < 16) {
            p.width_ = std::min(p_->mapWidth, sqrtWidth);
        } else {
            p.width_ = std::min(1UL << static_cast<size_t>(std::ceil(std::log2(std::sqrt(static_cast<double>(nPixels))))), p_->mapWidth);
        }
        if (p_->rawPatchDataArrangementMethod == 0) {
            p.height_ = std::max<uint64_t>(1, (nPixels + p.width_ - 1) / p.width_);
        } else if (p_->rawPatchDataArrangementMethod == 1) {
            const size_t compHeight = static_cast<size_t>(std::ceil(static_cast<double>(p.point_indices_.size()) / static_cast<double>(p.width_)));
            p.height_ = std::max(1UL, compHeight * nbComponentsPerPatch);
        }
        else {
            throw std::runtime_error("framePatchPacking: invalid rawPatchDataArrangementMethod");
        }
    };

    const auto patch_pixels = [&](const Patch& p) { return p.point_indices_.size() * nbComponentsPerPatch; };
    auto& patches = frame->sortedPatchListGS;
    bool lastStripDone = false;
    for (size_t i = 0; i < patches.size(); ++i) {
        auto& patch = patches[i];
        set_patch_shape(patch.get(), p_->patchStripLength);

        // Last strip (skyline only): when this patch would raise the map and all the remaining
        // patches fit in less than one strip, pack them with a lower strip height h instead of opening a full strip
        // for them. h starts at the rows the remaining pixels need and grows by 8 until the remaining patches fit
        // within h rows above the current map; otherwise the h giving the lowest map is kept (h = strip: as before).
        if (p_->patchTilingMethod == "skyline" && p_->patchStripLength > 0 && !lastStripDone) {
            uint64_t bx = 0;
            uint64_t by = 0;
            skyline_find(skyline, patch.get().width_, bx, by);
            size_t remaining = 0;
            for (size_t j = i; j < patches.size(); ++j) remaining += patch_pixels(patches[j].get());
            if (by + patch.get().height_ > skylineTop && remaining < p_->mapWidth * p_->patchStripLength) {
                lastStripDone = true;
                const size_t h0 = std::max<size_t>(8, uvgutils::roundUp((remaining + p_->mapWidth - 1) / p_->mapWidth, static_cast<size_t>(8)));
                size_t bestH = p_->patchStripLength;
                uint64_t bestTop = UINT64_MAX;
                for (size_t h = std::min(h0, p_->patchStripLength); ; h = std::min(h + 8, p_->patchStripLength)) {
                    std::vector<uint64_t> sky = skyline;
                    uint64_t top = skylineTop;
                    for (size_t j = i; j < patches.size(); ++j) {
                        set_patch_shape(patches[j].get(), h);
                        skyline_place(sky, top, patches[j].get());
                    }
                    if (top < bestTop) {
                        bestTop = top;
                        bestH = h;
                    }
                    if (top <= skylineTop + h || h == p_->patchStripLength) break;
                }
                for (size_t j = i; j < patches.size(); ++j) {
                    set_patch_shape(patches[j].get(), bestH);
                    tile_patch_skyline(patches[j]);
                }
                break;
            }
        }

        if (p_->patchTilingMethod == "default") {
            tile_patch_old(patch);
        } else {
            tile_patch_skyline(patch);
        }

        uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>(
            "PATCH PACKING GS", "  Patch index: " + std::to_string(patch.get().patchIndex_) + ",\n\toffset: (" +
                                    std::to_string(patch.get().x_offset_) + ", " + std::to_string(patch.get().y_offset_) + ", " +
                                    std::to_string(patch.get().z_offset_) + ")," + "\n\tsize: (" + std::to_string(patch.get().width_) + "x"
                                    + std::to_string(patch.get().height_) + ")" + ",\n\tposition: (" + std::to_string(patch.get().PosX_) +
                                    "x" + std::to_string(patch.get().PosY_) +
                                    "),\n\tpoint count: " + std::to_string(patch.get().point_indices_.size()) + ".\n");
    }
    frame->mapHeight = p_->patchTilingMethod == "default" ? posY + rowMaxHeight : skylineTop;
}

}  // namespace uvgvpccgs_enc::PatchPacking
