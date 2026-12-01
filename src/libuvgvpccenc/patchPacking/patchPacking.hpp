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


#pragma once

#include <span>

#include "utils/types.hpp"

/// Patch packing: intra packing per frame, and inter (GOF) packing with patch matching and union patches.
/// TMC2 equivalent: packing stage of PCCEncoder (PCCEncoder.cpp): packFlexible, spatialConsistencyPackFlexible and the
/// global patch allocation (performDataAdaptiveGPAMethod).
class PatchPacking {
   public:
    static void frameIntraPatchPacking(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame);

    static void gofPatchPacking(const std::shared_ptr<uvgvpcc_enc::GOF>& gof);
    static void frameConstrainedPatchPacking(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
                                             const std::shared_ptr<uvgvpcc_enc::FrameContext>& previousFrame);

   private:
    /// What a placed patch marks in the packing grid: its occupied blocks, or its whole bounding rectangle (union patches).
    enum class GridMark { PatchBlocks, FullRectangle };
    static void packPatches(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame, std::span<uvgvpcc_enc::Patch> patchList,
                            std::vector<uint8_t>& packingGrid, GridMark gridMark,
                            const std::vector<const uvgvpcc_enc::Patch*>* previousPatchOfMatchingIdx);
    static void placeChainPatches(const std::vector<uvgvpcc_enc::Patch>& unionPatches,
                                  const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame, std::span<uvgvpcc_enc::Patch> chainPatches,
                                  std::vector<uint8_t>& packingGrid);
    static std::vector<uvgvpcc_enc::Patch> buildUnionPatches(const std::shared_ptr<uvgvpcc_enc::GOF>& gof);
    static std::vector<size_t> packUnionPatches(const std::shared_ptr<uvgvpcc_enc::GOF>& gof, std::vector<uvgvpcc_enc::Patch>& unionPatches);
    static void orderPatchListsForPacking(const std::shared_ptr<uvgvpcc_enc::GOF>& gof, const std::vector<uvgvpcc_enc::Patch>& unionPatches,
                                          const std::vector<size_t>& unionPackingOrder);
    static size_t packingGridCellCount(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame);
    static bool findPatchLocation(size_t gridWidth, size_t gridHeight, size_t& maxPatchHeightBlk,
                                  uvgvpcc_enc::Patch& patch, const std::vector<uint8_t>& packingGrid);
    static bool checkLocation(size_t gridWidth, size_t gridHeight, size_t posOMu, size_t posOMv,
                              size_t patchWidthBlk, size_t patchHeightBlk, size_t& maxPatchHeightBlk,
                              uvgvpcc_enc::Patch& patch, const std::vector<uint8_t>& packingGrid);

    static bool checkFitPatch(size_t patchPosX, size_t patchPosY, size_t patchWidthBlk,
                              size_t patchHeightBlk, size_t gridWidth, size_t gridHeight,
                              const std::vector<uint8_t>& packingGrid);

    static void writePatchOccupancy(const uvgvpcc_enc::Patch& patch,
                                    std::vector<uint8_t>& packingGrid,
                                    size_t gridWidth);

    static void patchMatchingBetweenTwoFrames(const std::shared_ptr<uvgvpcc_enc::FrameContext>& currentFrame,
                                              const std::shared_ptr<uvgvpcc_enc::FrameContext>& previousFrame);
    static float computeIoU(const uvgvpcc_enc::Patch& patchA, const uvgvpcc_enc::Patch& patchB);
};