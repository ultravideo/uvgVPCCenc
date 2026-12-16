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

#include "mapGeneration.hpp"

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <cmath>

#include "utils/constants.hpp"
#include "utils/gsMapPacking.hpp"
#include "utils/parameters.hpp"
#include "uvgutils/parallelFor.hpp"
#include "uvgutils/threadqueue.hpp"

namespace uvgvpccgs_enc {

namespace {

// Allocate the map/canvas buffer(s) actually needed for the current packingMode and SH level
// count, directly at their final packed size -- no separate per-attribute buffer is ever
// allocated only to be copied into a combined canvas later (see writeMapPixel()/writePatch()).
// Any of the 20 pool slots not used by the current configuration is emptied, so no stale
// buffer from a previous (differently packed/truncated) run lingers.
void allocateMaps(const std::shared_ptr<FrameContext>& frame) {
    const size_t W = p_->mapWidth;
    const size_t H = frame->mapHeight;
    const int numShLevels = 1 + frame->uvgframe->adaptMeta.shAcBandCount;

    std::array<SlotDimensions, MAX_GS_MAP_SIZE> used{};
    if (p_->packingMode == "none") {
        for (size_t mapId = 0; mapId < MAX_GS_MAP_SIZE; ++mapId) {
            MapPlacement mp;
            if (mapPlacement(mapId, numShLevels, W, H, mp)) {
                used[mapId] = {W, H};
            }
        }
    } else {
        const size_t numSlots = (p_->packingMode == "all") ? 1 : 3;
        for (size_t slot = 0; slot < numSlots; ++slot) {
            used[slot] = slotDimensions(slot, numShLevels, W, H);
        }
    }

    for (size_t i = 0; i < MAX_GS_MAP_SIZE; ++i) {
        (*frame->frameMapSlot)[i].assign(used[i].width * used[i].height, 0);
        frame->GSmaps[i] = std::span<uint16_t>((*frame->frameMapSlot)[i]);
        if (p_->maskEncoding) {
            frame->validSlot[i].assign(used[i].width * used[i].height, 0);
        } else {
            frame->validSlot[i].clear();
        }
    }
}

inline void writeMapPixel(const std::shared_ptr<FrameContext>& frame, const MapPlacement& mp,
                          size_t localPixelIndex, size_t cellW, uint16_t value) {
    const size_t localRow = localPixelIndex / cellW;
    const size_t localCol = localPixelIndex % cellW;
    const size_t idx = (mp.pixelRowOffset + localRow) * mp.slotTotalWidth + (mp.pixelColOffset + localCol);
    (*frame->frameMapSlot)[mp.slot][idx] = value;
    std::vector<uint8_t>& valid = frame->validSlot[mp.slot];
    if (!valid.empty()) {
        valid[idx] = 1;
    }
}

// Map placements and attribute arrays of a frame, resolved once per frame rather than per point.
struct FrameMapSources {
    MapPlacement geoP{}, opacityP{}, colorP{}, scaleP{}, rotP{};
    std::array<MapPlacement, 15> shAcP{};
    int numAcBandsPresent = 0;
    const std::vector<uint16_t>* opacity = nullptr;
    std::array<const std::vector<uint16_t>*, 3> scale{}, rotation{}, dc{};
    // Values coded as component ch of AC map i, at index i * 3 + ch.
    std::vector<const std::vector<uint16_t>*> shAc;
};

FrameMapSources frameMapSources(const std::shared_ptr<FrameContext>& frame) {
    const size_t W = p_->mapWidth;
    const size_t H = frame->mapHeight;
    const int numShLevels = 1 + frame->uvgframe->adaptMeta.shAcBandCount;
    FrameMapSources src;
    mapPlacement(kMapGeo, numShLevels, W, H, src.geoP);
    mapPlacement(kMapOpacity, numShLevels, W, H, src.opacityP);
    mapPlacement(kMapShBase, numShLevels, W, H, src.colorP);  // SH level 0 == DC/color
    mapPlacement(kMapScale, numShLevels, W, H, src.scaleP);
    mapPlacement(kMapRotation, numShLevels, W, H, src.rotP);
    src.numAcBandsPresent = numShLevels - 1;
    for (int i = 0; i < src.numAcBandsPresent; ++i) {
        mapPlacement(kMapShBase + 1 + static_cast<size_t>(i), numShLevels, W, H, src.shAcP[i]);
    }
    const auto& attrs = frame->attributesGS;
    src.opacity = &attrs.at("opacity");
    src.scale = {&attrs.at("scale_0"), &attrs.at("scale_1"), &attrs.at("scale_2")};
    src.rotation = {&attrs.at("rotation_x"), &attrs.at("rotation_y"), &attrs.at("rotation_z")};
    src.dc = {&attrs.at("f_dc_0"), &attrs.at("f_dc_1"), &attrs.at("f_dc_2")};
    // Key of the value coded as component ch of AC map i: the coded component (i + 1) * 3 + ch holds the interleaved
    // component given by the SH mapping table (identity without explicit mapping); attributesGS keeps the f_rest_*
    // order of the input PLY (adaptMeta.shInterleaved). Exactly numAcBandsPresent bands exist in attributesGS (matches
    // adaptMeta.shAcBandCount by construction).
    const auto& adaptMeta = frame->uvgframe->adaptMeta;
    for (int m = 3; m < 3 * (src.numAcBandsPresent + 1); ++m) {
        const int t = adaptMeta.shMappingTable.empty() ? m : adaptMeta.shMappingTable[static_cast<size_t>(m)];
        const int band = t / 3 - 1;
        const int channel = t % 3;
        const int key = adaptMeta.shInterleaved ? band * 3 + channel : channel * src.numAcBandsPresent + band;
        src.shAc.push_back(&attrs.at("f_rest_" + std::to_string(key)));
    }
    return src;
}

template<typename GSMapType>
void writePatch(const Patch& patch, const std::shared_ptr<FrameContext>& frame, const FrameMapSources& src) {
    GSMapType geometryMask = static_cast<GSMapType>((1UL << p_->encoder2Dbitdepth) - 1);
    const size_t geometryRange = 1UL << p_->encoder2Dbitdepth;
    size_t patchStartOffset = patch.PosY_ * p_->mapWidth + patch.PosX_;
    const size_t W = p_->mapWidth;
    const MapPlacement& geoP = src.geoP;
    const MapPlacement& opacityP = src.opacityP;
    const MapPlacement& colorP = src.colorP;
    const MapPlacement& scaleP = src.scaleP;
    const MapPlacement& rotP = src.rotP;
    const int numAcBandsPresent = src.numAcBandsPresent;
    // SH samples of a patch with rpdu_sh_bitdepth_delta d hold (bitDepth - d)-bit values, centred by dcOffset =
    // mid - (mid >> d) (V3C GS reconstruction, TMC2 GS getShDcOffset); 0 when d is 0.
    const uint16_t midPoint = static_cast<uint16_t>(1U << (p_->encoder2Dbitdepth - 1));
    const uint16_t shDcOffset =
        static_cast<uint16_t>(midPoint - (patch.shBitdepthDelta_ < p_->encoder2Dbitdepth ? (midPoint >> patch.shBitdepthDelta_) : 0));

    // SIMD candidate: little to gain, the loop is dominated by gathers (point_indices_ order) and scattered writes to 19
    // maps; writing one map at a time over the patch rows (contiguous pixels) would help the cache more.
    for (size_t pointIndex = 0; pointIndex < patch.point_indices_.size(); ++pointIndex) {
        const size_t pointId = patch.point_indices_[pointIndex];
        size_t pixelIndexC0, pixelIndexC1, pixelIndexC2;
        if (p_->rawPatchDataArrangementMethod == 0) {
            pixelIndexC0 = patchStartOffset + (pointIndex/patch.width_)*p_->mapWidth + pointIndex%patch.width_;
            pixelIndexC1 = patchStartOffset + ((patch.point_indices_.size() + pointIndex)/patch.width_)*p_->mapWidth + (patch.point_indices_.size() + pointIndex)%patch.width_;
            pixelIndexC2 = patchStartOffset + ((patch.point_indices_.size()*2 + pointIndex)/patch.width_)*p_->mapWidth + (patch.point_indices_.size()*2 + pointIndex)%patch.width_;
        }
        else if (p_->rawPatchDataArrangementMethod == 1) {
            size_t compHeight = static_cast<size_t>(std::ceil(static_cast<double>(patch.point_indices_.size()) / static_cast<double>(patch.width_)));
            pixelIndexC0 = patchStartOffset + (pointIndex/patch.width_)*p_->mapWidth + pointIndex%patch.width_;
            pixelIndexC1 = patchStartOffset + ((pointIndex/patch.width_)+compHeight)*p_->mapWidth + pointIndex%patch.width_;
            pixelIndexC2 = patchStartOffset + ((pointIndex/patch.width_)+compHeight*2)*p_->mapWidth + pointIndex%patch.width_;
        }
        else {
            throw std::runtime_error("writePatch: invalid rawPatchDataArrangementMethod");
        }

        // Position relative to the patch origin (the block corner unless the patches are merged): below 2^encoder2Dbitdepth.
        GSMapType x = static_cast<GSMapType>((frame->geometryGS[pointId][0] - patch.origin_[0]) & geometryMask);
        GSMapType y = static_cast<GSMapType>((frame->geometryGS[pointId][1] - patch.origin_[1]) & geometryMask);
        GSMapType z = static_cast<GSMapType>((frame->geometryGS[pointId][2] - patch.origin_[2]) & geometryMask);
        if (p_->enableGeometryPrediction && pointIndex % p_->geometryPredictionSegmentSize != 0) {
            // Residual to the previous point of the patch, offset by half the range, modulo the range
            // (gs_geometry_prediction, like TMC2 GS). The first point of each segment is the anchor.
            const size_t prevId = patch.point_indices_[pointIndex - 1];
            const auto residual = [&](GSMapType cur, size_t axis) {
                const GSMapType prev = static_cast<GSMapType>((frame->geometryGS[prevId][axis] - patch.origin_[axis]) & geometryMask);
                return static_cast<GSMapType>((cur + geometryRange / 2 + geometryRange - prev) % geometryRange);
            };
            x = residual(x, 0);
            y = residual(y, 1);
            z = residual(z, 2);
        }

        writeMapPixel(frame, geoP, pixelIndexC0, W, x);
        writeMapPixel(frame, geoP, pixelIndexC1, W, y);
        writeMapPixel(frame, geoP, pixelIndexC2, W, z);

        // opacity
        writeMapPixel(frame, opacityP, pixelIndexC0, W, (*src.opacity)[pointId]);
        // scale
        writeMapPixel(frame, scaleP, pixelIndexC0, W, (*src.scale[0])[pointId]);
        writeMapPixel(frame, scaleP, pixelIndexC1, W, (*src.scale[1])[pointId]);
        writeMapPixel(frame, scaleP, pixelIndexC2, W, (*src.scale[2])[pointId]);
        // rotation
        writeMapPixel(frame, rotP, pixelIndexC0, W, (*src.rotation[0])[pointId]);
        writeMapPixel(frame, rotP, pixelIndexC1, W, (*src.rotation[1])[pointId]);
        writeMapPixel(frame, rotP, pixelIndexC2, W, (*src.rotation[2])[pointId]);
        // color (DC)
        writeMapPixel(frame, colorP, pixelIndexC0, W, static_cast<uint16_t>((*src.dc[0])[pointId] + shDcOffset));
        writeMapPixel(frame, colorP, pixelIndexC1, W, static_cast<uint16_t>((*src.dc[1])[pointId] + shDcOffset));
        writeMapPixel(frame, colorP, pixelIndexC2, W, static_cast<uint16_t>((*src.dc[2])[pointId] + shDcOffset));
        // SH AC coefficients
        for (int i = 0; i < numAcBandsPresent; ++i) {
            for (int ch = 0; ch < 3; ++ch) {
                const size_t pixelIndex = ch == 0 ? pixelIndexC0 : (ch == 1 ? pixelIndexC1 : pixelIndexC2);
                writeMapPixel(frame, src.shAcP[i], pixelIndex, W,
                              static_cast<uint16_t>((*src.shAc[static_cast<size_t>(i * 3 + ch)])[pointId] + shDcOffset));
            }
        }
    }
}

// The patches occupy disjoint rectangles of the maps: they are written in parallel.
void writePatches(const std::shared_ptr<FrameContext>& frame) {
    const FrameMapSources src = frameMapSources(frame);
    const auto& patches = frame->sortedPatchListGS;
    uvgutils::parallelFor(patches.size(), p_->nbThreadGSPart,
                          [&](size_t i) { writePatch<uint16_t>(patches[i].get(), frame, src); });
}

void exportGSMapPGM(const std::shared_ptr<FrameContext>& frame) {
    const size_t W = p_->mapWidth;
    const size_t H = frame->mapHeight;
    const int shift = static_cast<int>(p_->encoder2Dbitdepth) - 8;

    auto toU8 = [shift](uint16_t v) -> uint8_t {
        return shift >= 0 ? static_cast<uint8_t>(v >> shift) : static_cast<uint8_t>(v << -shift);
    };

    for (size_t idMap = 0; idMap < MAX_GS_MAP_SIZE; ++idMap) {
        const auto& m = frame->GSmaps[idMap];
        const std::string path = "./_tmp/gsmap_f" + std::to_string(frame->frameNumber) + "_map" +
                                 std::to_string(idMap) + "_" + std::to_string(W) + "x" +
                                 std::to_string(H) + ".pgm";
        std::ofstream f(path, std::ios::binary);
        if (!f.is_open()) {
            throw std::runtime_error("exportGSMapPGM: cannot open " + path);
        }
        f << "P5\n" << W << " " << H << "\n255\n";
        for (size_t i = 0; i < W * H; ++i) {
            f.put(static_cast<char>(toU8(m[i])));
        }
    }
}

}  // namespace

void MapGeneration::initGOFMapGeneration(std::shared_ptr<GOF> gof) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("MAP GENERATION GS", "Initialize maps of GOF " + std::to_string(gof->gofId) + ".\n");

    for (const std::shared_ptr<FrameContext>& frame : gof->frames) {
        gof->mapHeightGOF = std::max(gof->mapHeightGOF, frame->mapHeight);
    }

    gof->mapHeightGOF = uvgutils::roundUp(gof->mapHeightGOF, static_cast<size_t>(8));

    for (const std::shared_ptr<FrameContext>& frame : gof->frames) {
        frame->mapHeight = gof->mapHeightGOF;
    }
}

void MapGeneration::generateFrameMaps(std::shared_ptr<FrameContext> frame) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("MAP GENERATION GS", "Generate maps of frame " + std::to_string(frame->frameNumber) + ".\n");
    allocateMaps(frame);
    writePatches(frame);
}

}  // namespace uvgvpccgs_enc
