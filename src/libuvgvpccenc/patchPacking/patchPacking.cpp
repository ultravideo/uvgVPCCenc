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

/// \file Entry point for the patch packing process. Assign a 2D location to each patch.

#include "patchPacking.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "utils/parameters.hpp"
#include "utils/constants.hpp"
#include "uvgutils/utils.hpp"
#include "uvgutils/log.hpp"
#include "utils/types.hpp"

using namespace uvgvpcc_enc;

PatchPacking::PatchPacking() = default;
/// Check that the patch bounding box, enlarged by spacePatchPacking blocks, covers only free blocks of the packing grid.
/// TMC2 equivalent: PCCPatch::checkFitPatchCanvas (PCCPatch.cpp), with bPrecedence (lowDelayEncoding) false.
/// Differences from TMC2: the spacing margin is clipped at the grid borders, while TMC2 rejects any position whose
/// safeGuardDistance margin leaves the canvas. The orientation is handled by the caller (dimensions given already swapped).
inline bool PatchPacking::checkFitPatch(const size_t& patchPosX, const size_t& patchPosY, const size_t& patchWidthBlk,
          const size_t& patchHeightBlk, const size_t& gridWidth, const size_t& gridHeight,
          const std::vector<uint8_t>& packingGrid) {
    const size_t spaceBlk = p_->spacePatchPacking;
    const size_t areaPosX = patchPosX - std::min(spaceBlk, patchPosX);
    const size_t areaPosY = patchPosY - std::min(spaceBlk, patchPosY);
    const size_t areaWidth =
    patchWidthBlk + std::min(spaceBlk, patchPosX) + std::min(spaceBlk, gridWidth - (patchPosX + patchWidthBlk));
    const size_t areaHeight =
    patchHeightBlk + std::min(spaceBlk, patchPosY) + std::min(spaceBlk, gridHeight - (patchPosY + patchHeightBlk));

    const uint8_t* gridPtr = packingGrid.data() + areaPosY * gridWidth + areaPosX;
    // Quick 4-corner check before scanning rows
    if (gridPtr[0] | gridPtr[areaWidth - 1] |
        gridPtr[(areaHeight - 1) * gridWidth] | gridPtr[(areaHeight - 1) * gridWidth + areaWidth - 1]) {
        return false;
    }

    // Scan rows 8 bytes at a time
    for (size_t y = 0; y < areaHeight; ++y) {
        const uint8_t* row = gridPtr + y * gridWidth;
        size_t x = 0;
        for (; x + 8 <= areaWidth; x += 8) {
            uint64_t word = 0;
            std::memcpy(&word, row + x, sizeof(uint64_t));
            if (word != 0) return false;
        }
        for (; x < areaWidth; ++x) {
            if (row[x] != 0) return false;
        }
    }
    return true;
}

/// Test one position for one orientation: bounds check, fit test, and on success store the position and update the
/// bottom-most occupied row.
/// TMC2 equivalent: inner body of the position/orientation loop of PCCEncoder::packFlexible (PCCEncoder.cpp).
inline bool PatchPacking::checkLocation(const size_t& gridWidth, const size_t& gridHeight, const size_t& posOMu, const size_t& posOMv,
          const size_t& patchWidthBlk, const size_t& patchHeightBlk, size_t& maxPatchHeightBlk,
          uvgvpcc_enc::Patch& patch, const std::vector<uint8_t>& packingGrid) {
    const size_t heightBound = posOMv + patchHeightBlk;
    const size_t widthBound = posOMu + patchWidthBlk;
    if (heightBound > gridHeight || widthBound > gridWidth) {
        return false;
    }
    if (checkFitPatch(posOMu, posOMv, patchWidthBlk, patchHeightBlk, gridWidth, gridHeight, packingGrid)) {
        patch.omPPPosX_ = posOMu;
        patch.omPPPosY_ = posOMv;
        maxPatchHeightBlk = std::max(maxPatchHeightBlk, heightBound);
        return true;
    }
    return false;
}

/// Raster scan (rows, then columns) for the first position where the patch fits, trying two orientations per position.
/// TMC2 equivalent: position/orientation loop of PCCEncoder::packFlexible (PCCEncoder.cpp), packingStrategy 1, two orientations.
/// Differences from TMC2: TMC2 tries SWAP first when sizeU0 > sizeV0 and DEFAULT first otherwise (tall footprint first),
/// here the orientation with the smaller canvas height is tried first. Positions are tested on a lattice of step
/// 1 + spacePatchPacking, TMC2 tests every position.
bool PatchPacking::findPatchLocation(const size_t& gridWidth, const size_t& gridHeight, size_t& maxPatchHeightBlk,
          uvgvpcc_enc::Patch& patch, const std::vector<uint8_t>& packingGrid) {
    const size_t step = 1 + p_->spacePatchPacking;
    const size_t minDim = std::min(patch.widthInPPBlk_, patch.heightInPPBlk_);
    if (minDim > gridWidth || minDim > gridHeight) {
        return false;
    }
    const size_t maxV = gridHeight - minDim;
    const size_t maxU = gridWidth - minDim;

    for (size_t posOMv = 0; posOMv <= maxV; posOMv += step) {
        const uint8_t* topRow = packingGrid.data() + posOMv * gridWidth;
        for (size_t posOMu = 0; posOMu <= maxU; posOMu += step) {
            // If the starting cell itself is occupied, neither normal nor swapped orientation can fit here
            if (topRow[posOMu] != 0) {
                continue;
            }
            // The flatter orientation is tried first: a patch lying on its longest side keeps the map lower
            const bool swapFirst = patch.heightInPPBlk_ > patch.widthInPPBlk_;
            for (const bool swap : {swapFirst, !swapFirst}) {
                const size_t w = swap ? patch.heightInPPBlk_ : patch.widthInPPBlk_;
                const size_t h = swap ? patch.widthInPPBlk_ : patch.heightInPPBlk_;
                if (checkLocation(gridWidth, gridHeight, posOMu, posOMv, w, h, maxPatchHeightBlk, patch, packingGrid)) {
                    patch.axisSwap_ = swap;
                    return true;
                }
            }
        }
    }
    return false;
}

/// Mark the occupied blocks of a placed patch in the packing grid (empty blocks of its bounding box stay free).
/// TMC2 equivalent: canvas update loop after placement in PCCEncoder::packFlexible (PCCEncoder.cpp), lowDelayEncoding false.
/// Differences from TMC2: only DEFAULT and SWAP orientations are supported.
void PatchPacking::writePatchOccupancy(const uvgvpcc_enc::Patch& patch,
                                       std::vector<uint8_t>& packingGrid,
                                       const size_t& gridWidth) {
    const uint8_t* patchOccBlk = patch.ppBlockOccupancyMap_.data();
    for (size_t blkV = 0; blkV < patch.heightInPPBlk_; ++blkV) {
        const size_t rowOffset = blkV * patch.widthInPPBlk_;
        for (size_t blkU = 0; blkU < patch.widthInPPBlk_; ++blkU) {
            if (patchOccBlk[rowOffset + blkU] != 0U) {
                const size_t gridX = patch.axisSwap_ ? (patch.omPPPosX_ + blkV) : (patch.omPPPosX_ + blkU);
                const size_t gridY = patch.axisSwap_ ? (patch.omPPPosY_ + blkU) : (patch.omPPPosY_ + blkV);
                packingGrid[gridX + gridY * gridWidth] = 1U;
            }
        }
    }
}

/// Intra packing of the patches of a frame in the packing grid.
/// TMC2 equivalent: PCCEncoder::packFlexible (PCCEncoder.cpp).
/// Differences from TMC2: the patches are not sorted here (sorted by largest dimension in patch generation, without the
/// smaller dimension and index tie-breaks of PCCPatch::gt). As TMC2 (minimumImageWidth), the width stays constant and the
/// height grows; TMC2 widens the canvas when a patch is wider than it, uvgVPCCenc discards a patch whose smaller side
/// exceeds mapWidth. With dynamicMapHeight false, a patch that does not fit is discarded, TMC2 always doubles the height.
/// The final height is rounded up to occupancyMapDSResolution.
/// With previousPatchOfMatchingIdx (constrainedPatchPacking), a patch matched with a patch of the previous frame first tries the
/// position and orientation of that patch, then the usual search. TMC2 equivalent: placement loop of
/// PCCEncoder::spatialConsistencyPackFlexible, same test (checkFitPatchCanvas at the previous U0, V0 and orientation). Differences from
/// TMC2: TMC2 packs the matched patches first, in the order of their previous patches, then the others in size order; here all the
/// patches keep the size order.
// Patch placement and indirect occupancy map generation //
void PatchPacking::frameIntraPatchPacking(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
                                          std::span<uvgvpcc_enc::Patch>* patchListSpan,
                                          std::vector<uint8_t>* externalPackingGrid,
                                          bool isMockUnionPacking,
                                          const std::vector<const uvgvpcc_enc::Patch*>* previousPatchOfMatchingIdx) {
    if (!p_->interPatchPacking) {
        uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH PACKING",
                                                         "Intra pack patches of frame " + std::to_string(frame->frameId) + ".\n");
    }

    if (!p_->dynamicMapHeight) {
        assert(frame->mapHeight == p_->minimumMapHeight);
    }

    const size_t ppBlkSize = p_->patchPackingBlockSize;
    assert(p_->mapWidth % ppBlkSize == 0);
    const size_t gridWidth = p_->mapWidth / ppBlkSize;
    size_t mapHeightTemp = frame->mapHeight;
    size_t gridHeightTemp = mapHeightTemp / ppBlkSize;

    // Allocate or reuse packingGrid
    std::vector<uint8_t> localPackingGrid;
    std::vector<uint8_t>& packingGrid = (externalPackingGrid != nullptr) ? *externalPackingGrid : localPackingGrid;
    if (externalPackingGrid == nullptr) {
        packingGrid.resize(gridWidth * gridHeightTemp, 0);
    }

    const std::span<uvgvpcc_enc::Patch>& patchList = patchListSpan != nullptr ? *patchListSpan : *frame->patchList;

    size_t maxPatchHeightBlk = 0;  // Maximum height occupied by a patch (in PP blocks)
    assert(frame->frameType == FrameType::I || frame->frameType == FrameType::P);
    const PatchType patchType = frame->frameType == FrameType::I ? PatchType::I_INTRA : PatchType::P_INTRA;

    // Iterate over all patches of the frame //
    bool locationFound = false;
    for (auto& patch : patchList) {
        if (std::min(patch.widthInPixel_, patch.heightInPixel_) > p_->mapWidth) {
            uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("PATCH PACKING",
                "Patch " + std::to_string(patch.patchIndex_) +
                " was discarded because its dimensions (" +
                std::to_string(patch.widthInPixel_) + "x" +
                std::to_string(patch.heightInPixel_) +
                ") exceed mapWidth (" + std::to_string(p_->mapWidth) +
                "). Consider increasing mapWidth.\n");

            patch.isDiscarded = true;
            continue;
        }

        // A patch matched with a patch of the previous frame first tries its position and orientation
        locationFound = false;
        if (previousPatchOfMatchingIdx != nullptr && patch.bestMatchIdx < previousPatchOfMatchingIdx->size()) {
            const uvgvpcc_enc::Patch* previous = (*previousPatchOfMatchingIdx)[patch.bestMatchIdx];
            if (previous != nullptr) {
                const size_t w = previous->axisSwap_ ? patch.heightInPPBlk_ : patch.widthInPPBlk_;
                const size_t h = previous->axisSwap_ ? patch.widthInPPBlk_ : patch.heightInPPBlk_;
                locationFound = checkLocation(gridWidth, gridHeightTemp, previous->omPPPosX_, previous->omPPPosY_, w, h,
                                              maxPatchHeightBlk, patch, packingGrid);
                if (locationFound) patch.axisSwap_ = previous->axisSwap_;
            }
        }

        while (!locationFound) {
            locationFound = findPatchLocation(gridWidth, gridHeightTemp, maxPatchHeightBlk, patch, packingGrid);
            if (locationFound || !p_->dynamicMapHeight) {
                break;
            }
            mapHeightTemp *= 2;
            gridHeightTemp = mapHeightTemp / ppBlkSize;
            packingGrid.resize(gridWidth * gridHeightTemp, 0);
        }



        if (!locationFound) {
            assert(!p_->dynamicMapHeight);
            uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("PATCH PACKING",
                "A patch was not packed and is therefore discarded! This is due to dynamicMapHeight being off and the minimumMapHeight being too small. Frame " + std::to_string(frame->frameId) + ", patch " + std::to_string(patch.patchIndex_) + ".\n");
            patch.isDiscarded = true;
            continue;
        }

        patch.patchType = patchType;

        if (isMockUnionPacking) {
            // Union patches are full rectangles: only mark the packingGrid, do not touch frame->occupancyMap
            const size_t extWBlk = patch.axisSwap_ ? patch.heightInPPBlk_ : patch.widthInPPBlk_;
            const size_t extHBlk = patch.axisSwap_ ? patch.widthInPPBlk_ : patch.heightInPPBlk_;
            for (size_t blkY = 0; blkY < extHBlk; ++blkY) {
                uint8_t* rowPtr = &packingGrid[(patch.omPPPosY_ + blkY) * gridWidth + patch.omPPPosX_];
                std::fill_n(rowPtr, extWBlk, uint8_t{1});
            }
        } else {
            writePatchOccupancy(patch, packingGrid, gridWidth);
        }
    }

    const size_t maxPatchHeight = maxPatchHeightBlk * ppBlkSize;
    if (p_->dynamicMapHeight) {
        frame->mapHeight = std::max(frame->mapHeight, maxPatchHeight);
        // Round up to ensure integer division doesn't truncate active map area
        frame->mapHeightDS = (frame->mapHeight + p_->occupancyMapDSResolution - 1) / p_->occupancyMapDSResolution;
        // Update mapHeight to match the rounded downscaled map
        frame->mapHeight = frame->mapHeightDS * p_->occupancyMapDSResolution;
    } else {
        assert(frame->mapHeight == p_->minimumMapHeight);
        assert(maxPatchHeight <= p_->minimumMapHeight);
    }
}

/// Place the matched patches of a frame at the position and orientation of their union patch, and mark their own occupied blocks.
/// TMC2 equivalent: global patch part of PCCEncoder::performGPAPacking (PCCEncoder.cpp).
// Patch placement and indirect occupancy map generation using union patch information for the matched patch //
void PatchPacking::frameInterPatchPacking(const std::vector<uvgvpcc_enc::Patch>& unionPatches,
                                          const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
                                          std::span<uvgvpcc_enc::Patch>* matchedPatchList,
                                          std::vector<uint8_t>& packingGrid) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>(
        "GLOBAL PATCH PACKING", "Inter patch packing of the matched patches of frame " + std::to_string(frame->frameId) + ".\n");

    assert(frame->frameType == FrameType::I || frame->frameType == FrameType::P);
    assert((frame->frameType == FrameType::I) == (frame->frameId % p_->sizeGOF == 0));
    const PatchType patchType = frame->frameType == FrameType::I ? PatchType::I_INTRA : PatchType::P_INTER;
    const size_t gridWidth = p_->mapWidth / p_->patchPackingBlockSize;

    // Iterate over all patches of the frame that are matched with a union patch //
    for (auto& patch : *matchedPatchList) {
        if (!p_->dynamicMapHeight) {
            assert(patch.unionPatchReferenceIdx != INVALID_PATCH_INDEX);
        }
        const auto& linkedMegaPatch = unionPatches[patch.unionPatchReferenceIdx];

        assert(patch.widthInPixel_ <= linkedMegaPatch.widthInPixel_);
        assert(patch.heightInPixel_ <= linkedMegaPatch.heightInPixel_);

        patch.omPPPosX_ = linkedMegaPatch.omPPPosX_;
        patch.omPPPosY_ = linkedMegaPatch.omPPPosY_;
        patch.axisSwap_ = linkedMegaPatch.axisSwap_;
        patch.patchType = patchType;

        const size_t extW = patch.axisSwap_ ? patch.heightInPixel_ : patch.widthInPixel_;
        const size_t extH = patch.axisSwap_ ? patch.widthInPixel_ : patch.heightInPixel_;
        assert(patch.omPPPosX_ * p_->patchPackingBlockSize + extW <= p_->mapWidth);
        assert(patch.omPPPosY_ * p_->patchPackingBlockSize + extH <= frame->mapHeight);

        writePatchOccupancy(patch, packingGrid, gridWidth);
    }
}

/// Intersection over union of the 3D projected bounding boxes (posU_, posV_, size) of two patches.
/// TMC2 equivalent: pcc::computeIOU (PCCPatchSegmenter.cpp) on Rect(u1, v1, sizeU, sizeV).
/// Same as TMC2: exact pixel extent of the patches (not the rounded widthInPixel_ and heightInPixel_), strict threshold.
//TODO(lf) use only area and/or PPblock scale or OMDS scale ?
float PatchPacking::computeIoU(const uvgvpcc_enc::Patch& currentPatch, const uvgvpcc_enc::Patch& previousPatch) {
    // Compute the intersection of the space in the 3D world, from the point of view of the projection plan (both patch have the same
    // projection axis).

    // Calculate the edges of the current patch
    const size_t currentRight = currentPatch.posU_ + currentPatch.exactWidthInPixel_;
    const size_t currentBottom = currentPatch.posV_ + currentPatch.exactHeightInPixel_;

    // Calculate the edges of the previous patch
    const size_t previousRight = previousPatch.posU_ + previousPatch.exactWidthInPixel_;
    const size_t previousBottom = previousPatch.posV_ + previousPatch.exactHeightInPixel_;

    // Calculate the edges of the intersection rectangle
    const size_t intersectLeft = std::max(currentPatch.posU_, previousPatch.posU_);
    const size_t intersectRight = std::min(currentRight, previousRight);

    const size_t intersectTop = std::max(currentPatch.posV_, previousPatch.posV_);  // Y axis pointing to the bottom
    const size_t intersectBottom = std::min(currentBottom, previousBottom);         // Y axis pointing to the bottom

    // Calculate the width and height of the intersection rectangle
    const int intersectWidth = static_cast<int>(intersectRight) - static_cast<int>(intersectLeft);
    const int intersectHeight = static_cast<int>(intersectBottom) - static_cast<int>(intersectTop);  // Y axis pointing to the bottom

    if (intersectWidth <= 0 ||
        intersectHeight <= 0) {  // TODO(lf)early retun possible by dividing in vertical and horizaontl the cde (so two return 0.F)
        return 0.F;
    }

    // If width and height are positive, compute the intersection area.
    const size_t intersectionArea = static_cast<size_t>(intersectWidth) * static_cast<size_t>(intersectHeight);
    const size_t unionArea = currentPatch.area_ + previousPatch.area_ - intersectionArea;
    const float iou =
        static_cast<float>(intersectionArea) / static_cast<float>(unionArea);  // intersection over union
    return iou;
}

/// Greedy matching of the patches of two consecutive frames: for each previous patch still part of a chain, the
/// unmatched current patch with the same PPI and the largest IoU is matched if the IoU is greater than gpaTresholdIoU.
/// With constrainedPatchPacking, a second pass matches the previous patches outside the chains with the patches left, the same way.
/// TMC2 equivalent: PCCEncoder::generateGlobalPatches (PCCEncoder.cpp) for the chains; the matching loop of
/// PCCEncoder::spatialConsistencyPackFlexible for the second pass. Differences from TMC2: TMC2 matches every previous patch in one pass
/// in constrainedPack; here the chains are matched first, so that they keep the union patch positions.
/// Differences from TMC2: the threshold is the gpaTresholdIoU parameter, TMC2 hard-codes 0.2F. Previous patches are
/// visited in the previous frame list order, TMC2 visits the tracks in first-frame patch order. No level-of-detail check.
void PatchPacking::patchMatchingBetweenTwoFrames(const std::shared_ptr<uvgvpcc_enc::FrameContext>& currentFrame,
                                                 const std::shared_ptr<uvgvpcc_enc::FrameContext>& previousFrame) {
    // The IoU is computed in float: the threshold is compared in float too.
    const float iouThreshold = static_cast<float>(p_->gpaTresholdIoU);
    int id = 0;

    // main loop.
    for (auto& patch : *previousFrame->patchList) {
        id++;
        if (!patch.isChained_) {
            continue;
        }

        float maxIou = 0.0F;
        int bestIdx = -1;
        int cId = 0;
        for (auto& cpatch : *currentFrame->patchList) {  // my comment : current patch
            if (patch.patchPpi_ == cpatch.patchPpi_ && cpatch.bestMatchIdx == uvgvpcc_enc::INVALID_PATCH_INDEX) {
                const float iou = computeIoU(patch, cpatch);
                if (iou > maxIou) {
                    maxIou = iou;
                    bestIdx = cId;
                }
            }
            cId++;
        }

        if (maxIou > iouThreshold) {
            (*currentFrame->patchList)[bestIdx].bestMatchIdx = id - 1;  // best previous frame patch index
            (*currentFrame->patchList)[bestIdx].isChained_ = true;
        }
    }
    if (!p_->constrainedPatchPacking) {
        return;
    }
    // The patches of the previous frame outside the chains are matched with the remaining patches, as the frame-to-frame matching of
    // TMC2 constrainedPack: these matches are used for the packing positions and the inter patch signalling, not for the union patches.
    id = 0;
    for (auto& patch : *previousFrame->patchList) {
        id++;
        if (patch.isChained_) {
            continue;
        }
        float maxIou = 0.0F;
        int bestIdx = -1;
        int cId = 0;
        for (auto& cpatch : *currentFrame->patchList) {
            if (patch.patchPpi_ == cpatch.patchPpi_ && cpatch.bestMatchIdx == uvgvpcc_enc::INVALID_PATCH_INDEX) {
                const float iou = computeIoU(patch, cpatch);
                if (iou > maxIou) {
                    maxIou = iou;
                    bestIdx = cId;
                }
            }
            cId++;
        }
        if (maxIou > iouThreshold) {
            (*currentFrame->patchList)[bestIdx].bestMatchIdx = id - 1;
        }
    }
}

/// Inter packing of a GOF: chains of matched patches spanning the whole GOF form union patches, packed once; every frame
/// places its chain patches at the union position, first in its patch list, then packs its other patches intra.
/// TMC2 equivalent: PCCEncoder::performDataAdaptiveGPAMethod (PCCEncoder.cpp) with generateGlobalPatches,
/// unionPatchGenerationAndPacking, performGPAPacking and updatePatchInformation.
/// Differences from TMC2: the sub-context is the fixed GOF (no adaptive termination). A union patch is the full bounding
/// rectangle, TMC2 uses the union of the block occupancies. Unions are packed in largest-dimension order, TMC2 in track
/// order. Patches not in a full chain are packed intra; as in TMC2, they are still coded as inter patches when they are matched with a
/// patch of the previous frame (atlas_context::create_atlas_tile_data_unit).
void PatchPacking::gofPatchPacking(const std::shared_ptr<uvgvpcc_enc::GOF>& gof) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH PACKING", "Inter pack patches of GOF " + std::to_string(gof->gofId) + ".\n");

    auto& firstFrame = gof->frames[0];
    if (gof->nbFrames == 1) {
        // No inter packing if the GOF is composed of a single frame
        // Basic intra packing method

        std::span<uvgvpcc_enc::Patch> patchList(*firstFrame->patchList);
        uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH PACKING",
                                                         "Intra pack patches of frame " + std::to_string(firstFrame->frameId) +
                                                             " as it is the only frame within the GOF " + std::to_string(gof->gofId) + ".\n");
        frameIntraPatchPacking(firstFrame, &patchList);
        return;
    }

    // Set all patches of the first frame as matched
    // Assign a value different than uvgvpcc_enc::INVALID_PATCH_INDEX
    for (uvgvpcc_enc::Patch& patch : *firstFrame->patchList) {
        patch.bestMatchIdx = 0;
        patch.isChained_ = true;
    }

    for (auto& frame : gof->frames) {
        for (size_t patchIdx = 0; patchIdx < frame->patchList->size(); ++patchIdx) {
            (*frame->patchList)[patchIdx].matchingIndex_ = patchIdx;
        }
    }

    // Iterate over all frames and compute the patch IoU between each of them to match the patches if possible
    for (size_t frameId = 1; frameId < gof->nbFrames; ++frameId) {
        patchMatchingBetweenTwoFrames(gof->frames[frameId], gof->frames[frameId - 1]);
    }

    // Iterate over the patches of the last frame of the gof and build the unionPatches. //
    std::vector<uvgvpcc_enc::Patch> unionPatches;
    unionPatches.reserve(64);  // High expectation

    // unionPatches are just used to find the best place for each matched patch. Like a blank patch. They do not
    // carry any other information than a bounding box, an area, an ID, the axis swap, and a position on the OM.
    auto& lastFrame = gof->frames[gof->nbFrames - 1];
    for (size_t lastPatchIdx = 0; lastPatchIdx < lastFrame->patchList->size(); ++lastPatchIdx) {
        if (!(*lastFrame->patchList)[lastPatchIdx].isChained_) {
            continue;
        }

        // This patch from the last frame of the GOF is matched. It means that there is a 'chain' of matched patches going through all frames.
        // A new union patch can be created. Add a new union patch
        unionPatches.emplace_back();
        const size_t unionPatchIdx = unionPatches.size() - 1;
        auto& unionPatch = unionPatches[unionPatchIdx];
        unionPatch.patchIndex_ = unionPatchIdx;

        // Iterate over all frames of the GOF, starting from the last, and update the union patch info by retrieving the one matched patch in
        // each frame. This looks like browsing a link list. to do, maybe storing pointer between patches is more efficient than the patch
        // index.
        size_t matchedPatchIdx = lastPatchIdx;
        for (auto frame = gof->frames.rbegin(); frame != gof->frames.rend(); ++frame) {
            auto& currentPatch = (*(*frame)->patchList)[matchedPatchIdx];
            currentPatch.isLinkToAMegaPatch = true;
            currentPatch.unionPatchReferenceIdx = unionPatchIdx;
            unionPatch.widthInPixel_ = std::max(unionPatch.widthInPixel_, currentPatch.widthInPixel_);
            unionPatch.heightInPixel_ = std::max(unionPatch.heightInPixel_, currentPatch.heightInPixel_);
            matchedPatchIdx = currentPatch.bestMatchIdx;
        }

        unionPatch.widthInPPBlk_ = unionPatch.widthInPixel_ / p_->patchPackingBlockSize; 
        unionPatch.heightInPPBlk_ = unionPatch.heightInPixel_ / p_->patchPackingBlockSize;

    }

    size_t nbUnionPatch = unionPatches.size();

    // Sort the union patches by size
    std::sort(unionPatches.begin(), unionPatches.end(), [](const uvgvpcc_enc::Patch& patchA, const uvgvpcc_enc::Patch& patchB) {
        return uvgvpcc_enc::isPackedBefore(patchA.widthInPPBlk_, patchA.heightInPPBlk_, patchA.patchIndex_,
                                           patchB.widthInPPBlk_, patchB.heightInPPBlk_, patchB.patchIndex_);
    });

    // Pack the union patches (use the first frame of the GOF as support) //
    // This is a "mock" step. A true patch packing will still be applied to the first frame.

    std::span<uvgvpcc_enc::Patch> unionPatchList(unionPatches);

    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH PACKING",
                                                     "Intra pack patches of the union patches of GOF " + std::to_string(gof->gofId) + ".\n");
    frameIntraPatchPacking(firstFrame, &unionPatchList, nullptr, true);

    assert(firstFrame->mapHeight >= 1);

    // TODO(lf): limitHeightOccupancyMap should be in occBlk not in pixels and should be GOF param

    // Update default occupancy map size for each frame //
    // This is usefull if during the patch packing of the union patches the height of the occupancy map has been modified (if it is greater
    // then the minimum height parameter). TODO(lf): this step might be useless once this param is at GOF level

    // TODO(lf): both in intra and inter patch packing, it is optimal to update the limitHeightOccupancyMap at each frame. Thus, some resizing
    // of the occupancy map might be done once. Only the occupancy map from frame before the max occupancy map height will have to be resized.
    // This will be easier once the limitHeightOccupancyMap is a GOF parameter.

    // Reset the occupancy map of the first frame //
    // Not done by default in the function frameIntraPatchPacking(...) as the resize operation do not write the '0' in the non
    // resized portion of the vector.




    // Reorder the patches in each frame patch list so that the first ones are the matched ones (and that they respect the order of the union
    // patches). This is needed as this order is also the packing order, which is used by the decoder. TODO(lf) : verify
    for (auto& frame : gof->frames) {
        std::vector<uvgvpcc_enc::Patch> newOrder;
        newOrder.reserve(frame->patchList->size());
        for (const auto& unionPatch : unionPatches) {
            if(unionPatch.isDiscarded) {
                for (auto& patch : *frame->patchList) {
                    if (patch.unionPatchReferenceIdx == unionPatch.patchIndex_) {
                        patch.unionPatchReferenceIdx = INVALID_PATCH_INDEX;
                        patch.isLinkToAMegaPatch = false;
                        break;
                    }
                }
            } else {
                for (auto& patch : *frame->patchList) {
                    if (patch.unionPatchReferenceIdx == unionPatch.patchIndex_) {
                        // newOrder.push_back(patch);
                        newOrder.push_back(std::move(patch));
                        break;
                    }
                }
            }

        }


        // Now all matched patches has been pushed, push the non-matched patches, that are already sorted by size.
        for (auto& patch : *frame->patchList) {
            if (!patch.isLinkToAMegaPatch) {
                // newOrder.push_back(patch);
                newOrder.push_back(std::move(patch));
            }
        }

        *frame->patchList = std::move(newOrder);
    }  // TODO(lf): use only index, and made two list of index to the patchList, for matched and non matched -> nop, indeed save at which
       // index we jump from matched to non matched. Then, give to the inter and intra packing function a section of the vector
    // TODO(lf)the previus sorting can be done in place !!!! by sorting only a section of the vector, the first one, with the matched patch.


    nbUnionPatch = 0;
    for(auto& unionPatch : unionPatches ) {
        if(!unionPatch.isDiscarded) ++nbUnionPatch;
    }

    // Undo the sorting of the union matches so that their patch id (which is also the unionPatchReferenceIdx for the patch link to it)
    // corresponds to its location in the unionPatches vector.
    std::sort(unionPatches.begin(), unionPatches.end(),
              [](const uvgvpcc_enc::Patch& patchA, const uvgvpcc_enc::Patch& patchB) { return patchA.patchIndex_ < patchB.patchIndex_; });


    const size_t ppBlkSize = p_->patchPackingBlockSize;
    const size_t gridWidth = p_->mapWidth / ppBlkSize;
    std::vector<uint8_t> packingGrid;

    // Iterate over each frame and pack first the matched patches (using the union patch position), and then the non-matched patches (using
    // default patch packing method)
    for (auto& frame : gof->frames) {
        if (p_->dynamicMapHeight) {
            frame->mapHeight = firstFrame->mapHeight;
            frame->mapHeightDS = firstFrame->mapHeightDS;  // Use the properly rounded DS value
        } else {
            assert(frame->mapHeight == p_->minimumMapHeight);
            assert(frame->mapHeightDS == p_->minimumMapHeight / p_->occupancyMapDSResolution);
        }

        const size_t gridHeight = (frame->mapHeight + ppBlkSize - 1) / ppBlkSize;
        packingGrid.assign(gridWidth * gridHeight, 0);

        std::span<uvgvpcc_enc::Patch> matchedPatches((*frame->patchList).begin(),
                                                     (*frame->patchList).begin() + static_cast<std::ptrdiff_t>(nbUnionPatch));
        std::span<uvgvpcc_enc::Patch> nonMatchedPatches((*frame->patchList).begin() + static_cast<std::ptrdiff_t>(nbUnionPatch),
                                                        (*frame->patchList).end());

        frameInterPatchPacking(unionPatches, frame, &matchedPatches, packingGrid);

        uvgutils::Logger::log<uvgutils::LogLevel::TRACE>(
            "PATCH PACKING", "Intra pack patches of the non-matched patches of frame " + std::to_string(frame->frameId) + ".\n");
        frameIntraPatchPacking(frame, &nonMatchedPatches, &packingGrid, false, nullptr);
    }              


}

/// Causal packing of a frame without inter patch packing (LD): its patches are matched with the patches of the previous frame of the GOF,
/// already packed, then packed intra, a matched patch first trying the position and orientation of its patch in the previous frame.
/// TMC2 equivalent: PCCEncoder::spatialConsistencyPackFlexible (constrainedPack 1, globalPatchAllocation 0).
/// Differences from TMC2: as in the GOF packing, the patches are packed in their size order, the matched ones are not packed first.
void PatchPacking::frameConstrainedPatchPacking(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
                                                const std::shared_ptr<uvgvpcc_enc::FrameContext>& previousFrame) {
    auto& patchList = *frame->patchList;
    for (size_t patchIdx = 0; patchIdx < patchList.size(); ++patchIdx) {
        patchList[patchIdx].matchingIndex_ = patchIdx;
    }
    if (previousFrame == nullptr) {
        frameIntraPatchPacking(frame);
        return;
    }
    // No chain here: every patch of the previous frame is matched by the second pass of the matching.
    patchMatchingBetweenTwoFrames(frame, previousFrame);
    const auto& previousList = *previousFrame->patchList;
    std::vector<const uvgvpcc_enc::Patch*> previousPatchOfMatchingIdx(previousList.size(), nullptr);
    for (const auto& previous : previousList) {
        if (!previous.isDiscarded) {
            previousPatchOfMatchingIdx[previous.matchingIndex_] = &previous;
        }
    }
    frameIntraPatchPacking(frame, nullptr, nullptr, false, &previousPatchOfMatchingIdx);
}
