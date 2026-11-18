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
 * list of conditions and the following disclaimer.
 *
 * * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * * Neither the name of Tampere University, ITU/ISO/IEC nor the names of its
 * contributors may be used to endorse or promote products derived from
 * this software without specific prior written permission.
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

/// \file Entry point for the patch segmentation process which create the frame patch list.

#include "patchGeneration.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include <bit>

#include <robin_hood.h>
#include "utils/constants.hpp"
#include "utils/fileExport.hpp"
#include "utils/parameters.hpp"
#include "utilsPatchGeneration.hpp"
#include "uvgutils/log.hpp"
#include "uvgutils/utils.hpp"
#include "utils/types.hpp"
#include "utils/statsCollector.hpp"

using namespace uvgvpcc_enc;

namespace {

/// Return true if a resampled (L1 or L2) point lies within squared distance PSmaxAllowedDist2RawPointsDetection of the seed candidate.
/// TMC2 equivalent: seed test `rawPointsDistance[i] > maxAllowedDist2RawPointsDetection` in PCCPatchSegmenter3::segmentPatches
/// (PCCPatchSegmenter.cpp).
/// Differences from TMC2: integer-offset search in a hash set of the resampled positions instead of a kd-tree nearest-neighbour search
/// on the resampled point cloud.
template<typename keyType>
inline bool findNeighborSeed(const uvgutils::VectorN<typeGeometryInput, 3>& ptSeed,
                             const robin_hood::unordered_set<keyType>& resamplePointSetLocation1D) {

    const size_t adjacentRange = adjacentPointsSearchFlatOffsets[p_->PSmaxAllowedDist2RawPointsDetection];
    const size_t gbd = p_->geoBitDepthInput;
    const size_t gbd2 = p_->geoBitDepthInput * 2;
    const int maxVal = (1U << gbd) - 1;
    
    for(size_t i = 0; i < adjacentRange; ++i) {
        const auto& shift = adjacentPointsSearchFlat[i];
        
        const int x = static_cast<int>(ptSeed[0]) + shift[0];
        const int y = static_cast<int>(ptSeed[1]) + shift[1];
        const int z = static_cast<int>(ptSeed[2]) + shift[2];

        if (x < 0 || x > maxVal || y < 0 || y > maxVal || z < 0 || z > maxVal) continue;
        
        const size_t adjLoc1D = location1DFromCoordinates<keyType>(x,y,z,gbd,gbd2);
        if (resamplePointSetLocation1D.contains(adjLoc1D)) {
            return true;
        }
    }
    return false;
}

/// Grow one connected component from a seed point over the unassigned points of the same PPI, and compute its 2D bounding box.
/// TMC2 equivalent: connected component extraction loop in PCCPatchSegmenter3::segmentPatches (PCCPatchSegmenter.cpp).
/// Differences from TMC2: neighbours are the integer offsets within squared distance PSMaxPropagationDistance (breadth-first) instead of
/// the maxNNCountPatchSegmentation nearest neighbours of PCCPatchSegmenter3::computeAdjacencyInfo (depth-first); the points are marked
/// as in a patch even if the component is later discarded by PSminPointCountPerCC, whereas TMC2 keeps them as raw points.
template <typename keyType>
inline void createConnectedComponent(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame, const size_t& seedIndex,
                                     std::vector<bool>& pointIsInAPatch, ConnectedComponent& cc,
                                     robin_hood::unordered_map<keyType, size_t>& mapLocation1D,
                                     const uvgutils::VectorN<typeGeometryInput, 3>& ptSeed,
                                     std::vector<size_t>& fifo) {
    cc.points.push_back(seedIndex);
    pointIsInAPatch[seedIndex] = true;
    const size_t gbd = p_->geoBitDepthInput;
    const size_t gbd2 = p_->geoBitDepthInput * 2;    
    mapLocation1D.erase(location1DFromPoint<keyType>(ptSeed,gbd,gbd2));

    const size_t uAxis = cc.tangentAxis;    // 0, 1 or 2
    const size_t vAxis = cc.bitangentAxis;  // 0, 1 or 2
    cc.minU = ptSeed[uAxis];
    cc.minV = ptSeed[vAxis];
    cc.maxU = ptSeed[uAxis];
    cc.maxV = ptSeed[vAxis];
    
    fifo.clear();
    fifo.emplace_back(seedIndex);

    const size_t adjacentRange = adjacentPointsSearchFlatOffsets[p_->PSMaxPropagationDistance];
    const int maxVal = (1U << gbd) - 1;
    size_t fifoReadIndex = 0;
    while (fifoReadIndex < fifo.size()) {
        const size_t idx = fifo[fifoReadIndex++];
        const auto& pt = frame->pointsGeometry[idx];

        for(size_t i = 0; i < adjacentRange; ++i) {
            const auto& shift = adjacentPointsSearchFlat[i];
            const int x = static_cast<int>(pt[0]) + shift[0];
            const int y = static_cast<int>(pt[1]) + shift[1];
            const int z = static_cast<int>(pt[2]) + shift[2];

            if (x < 0 || x > maxVal || y < 0 || y > maxVal || z < 0 || z > maxVal) continue;

            const keyType adjLoc1D = location1DFromCoordinates<keyType>(x,y,z,gbd,gbd2);
            auto it = mapLocation1D.find(adjLoc1D);
            if (it != mapLocation1D.end()) {
                const size_t adjPtIndex = it->second;
                mapLocation1D.erase(it);
                cc.points.push_back(adjPtIndex);
                pointIsInAPatch[adjPtIndex] = true;
                fifo.emplace_back(adjPtIndex);
                
                const uvgutils::VectorN<typeGeometryInput, 3> adjPt = {
                    static_cast<typeGeometryInput>(x),
                    static_cast<typeGeometryInput>(y),
                    static_cast<typeGeometryInput>(z)
                };
                const typeGeometryInput adjU = adjPt[uAxis];
                const typeGeometryInput adjV = adjPt[vAxis];

                cc.minU = std::min(cc.minU, adjU);
                cc.minV = std::min(cc.minV, adjV);
                cc.maxU = std::max(cc.maxU, adjU);
                cc.maxV = std::max(cc.maxV, adjV);
            }
        }
    }
}
/// LPS: grow one connected component over the recycled points of a patch (same PPI), with the PSMaxPropagationDistance neighbourhood.
/// TMC2 equivalent: none (LPS recursion; TMC2 re-segments the raw points in the next iteration of PCCPatchSegmenter3::segmentPatches).
template <typename keyType>
inline void pointBasedConnectedComponentCreation(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
                                                 typename robin_hood::unordered_map<keyType, size_t>::iterator seedIt,
                                                 ConnectedComponent& cc,
                                                 robin_hood::unordered_map<keyType, size_t>& recycledPoints,
                                                 std::vector<size_t>& fifo) {
    const size_t seedIndex = seedIt->second;
    const uvgutils::VectorN<typeGeometryInput, 3>& ptSeed = frame->pointsGeometry[seedIndex];

    cc.points.push_back(seedIndex);
    cc.updateBoundingBox(ptSeed);
    recycledPoints.erase(seedIt);

    fifo.clear();
    fifo.emplace_back(seedIndex);

    const size_t gbd = p_->geoBitDepthInput;
    const size_t gbd2 = p_->geoBitDepthInput * 2;
    const size_t adjacentRange = adjacentPointsSearchFlatOffsets[p_->PSMaxPropagationDistance];
    const int maxVal = (1U << gbd) - 1;
    size_t fifoReadIndex = 0;

    while (fifoReadIndex < fifo.size()) {
        const size_t idx = fifo[fifoReadIndex++];
        const auto& pt = frame->pointsGeometry[idx];

        for (size_t i = 0; i < adjacentRange; ++i) {
            const auto& shift = adjacentPointsSearchFlat[i];
            const int x = static_cast<int>(pt[0]) + shift[0];
            const int y = static_cast<int>(pt[1]) + shift[1];
            const int z = static_cast<int>(pt[2]) + shift[2];

            if (x < 0 || x > maxVal || y < 0 || y > maxVal || z < 0 || z > maxVal) continue;

            const keyType adjLoc1D = location1DFromCoordinates<keyType>(x, y, z, gbd, gbd2);
            auto it = recycledPoints.find(adjLoc1D);
            if (it != recycledPoints.end()) {
                const size_t adjPtIndex = it->second;
                recycledPoints.erase(it);
                cc.points.push_back(adjPtIndex);
                fifo.emplace_back(adjPtIndex);
                cc.updateBoundingBox({
                    static_cast<typeGeometryInput>(x),
                    static_cast<typeGeometryInput>(y),
                    static_cast<typeGeometryInput>(z)
                });
            }
        }
    }
}

/// Normal axis of a PPI: 0 (x) for PPI 0/3, 1 (y) for PPI 1/4, 2 (z) for PPI 2/5.
template <PPI Ppi>
constexpr size_t getPatchNormalAxis() {
    assert(isProjectionPlane(Ppi));
    if constexpr (Ppi == PPI::ppi0 || Ppi == PPI::ppi3) return 0;
    if constexpr (Ppi == PPI::ppi1 || Ppi == PPI::ppi4) return 1;
    return 2;
}

/// Tangent (u) axis of a PPI: 0 (x) for PPI 2/5, 2 (z) otherwise.
template <PPI Ppi>
constexpr size_t getPatchTangentAxis() {
    assert(isProjectionPlane(Ppi));
    if constexpr (Ppi == PPI::ppi2 || Ppi == PPI::ppi5) return 0;
    return 2;
}

/// Bitangent (v) axis of a PPI: 0 (x) for PPI 1/4, 1 (y) otherwise.
template <PPI Ppi>
constexpr size_t getPatchBitangentAxis() {
    assert(isProjectionPlane(Ppi));
    if constexpr (Ppi == PPI::ppi1 || Ppi == PPI::ppi4) return 0;
    return 1;
}

/// Projection mode of a PPI as in TMC2: 0 for PPI 0/1/2, 1 for PPI 3/4/5. The patch projection mode is this value flipped when swapPPI
/// is true, so that the near layer is the outer surface of the object (see swapPPI in parameters.hpp).
template <PPI Ppi>
constexpr bool getPatchProjectionMode() {
    assert(isProjectionPlane(Ppi));
    if constexpr (Ppi == PPI::ppi0 || Ppi == PPI::ppi1 || Ppi == PPI::ppi2) return 0 ;
    return 1;
}

/// Fill the first layer with one point per pixel (minimum depth for projection mode 0, maximum for mode 1), and compute the per-block
/// depth peaks and the depth extremum of the patch.
/// TMC2 equivalent: depth0 loop and peakPerBlock loop ("filter depth") of PCCPatchSegmenter3::segmentPatches (PCCPatchSegmenter.cpp).
/// Differences from TMC2: the peaks are computed in the same pass, over all the points, on blocks of peakPerBlockBlockSize pixels
/// instead of occupancyResolution pixels.
template <bool ProjectionMode>
inline void setInitialPatchL1(Patch& patch, const ConnectedComponent& cc, std::vector<typeGeometryInput>& peakPerBlock,
                              const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame, int& extremum_D) {
    const size_t widthInPixel = patch.widthInPixel_;
    assert(std::has_single_bit(p_->peakPerBlockBlockSize));
    const size_t ppbShift = std::countr_zero(p_->peakPerBlockBlockSize); // peakPerBlockBlockSize is a power of 2
    const size_t widthInPpBlk = widthInPixel >> ppbShift;

    for (const size_t pointIndex : cc.points) {
        const auto& point = frame->pointsGeometry[pointIndex];
        const typeGeometryInput d = static_cast<typeGeometryInput>(point[patch.normalAxis_]);

        const size_t u = static_cast<size_t>(point[patch.tangentAxis_] - patch.posU_);
        const size_t v = static_cast<size_t>(point[patch.bitangentAxis_] - patch.posV_);
        const size_t p = v * widthInPixel + u;
        
        const size_t uPpBlk = u >> ppbShift;
        const size_t vPpBlk = v >> ppbShift;       
        const size_t pPpBlk = vPpBlk * widthInPpBlk + uPpBlk;

        assert(u < widthInPixel);
        assert(p < patch.depthL1_.size());
        const typeGeometryInput patchD = patch.depthL1_[p];

        if constexpr (ProjectionMode) { // if 0: positive axis --> max search | if 1: negative axis --> min search
            assert(pPpBlk < peakPerBlock.size());
            peakPerBlock[pPpBlk] = std::max(peakPerBlock[pPpBlk], d);
            extremum_D = std::max(static_cast<int>(peakPerBlock[pPpBlk]), extremum_D); // Minimum value because decoder --> d - extremum_D
            if (patchD >= d && patchD != g_infiniteDepth) continue;
        } else {
            assert(pPpBlk < peakPerBlock.size());
            peakPerBlock[pPpBlk] = std::min(peakPerBlock[pPpBlk], d);
            extremum_D = std::min(static_cast<int>(peakPerBlock[pPpBlk]), extremum_D); // Maximum value because decoder --> extremum_D - d
            if (patchD <= d) continue;
        }

        //                                              extrD  --------------------> x axis
        // valid point for L1                             V                     v
        // lf : if 0, then L1 hold the highest  values    |       XX--X--------XX       highest  values
        // lf : if 1, then L1 hold the smallest values            XX--X--------XX   |   smallest values
        //                                                        ^                 ^
        //                                                                        extrD                 

        patch.depthL1_[p] = d;
        patch.depthPointIdxL1_[p] = pointIndex;
    }
}

/// Remove the first layer pixels whose depth does not fit the 8-bit geometry map or is farther than distanceFiltering from the block
/// peak, mark the occupied patch packing blocks, and convert the depths to depths relative to the patch D1 (extremum_D).
/// TMC2 equivalent: depth filter (tmp_a > 32 || tmp_b > tmp_c) of PCCPatchSegmenter3::segmentPatches, plus the relative depth conversion
/// and occupancy setting of PCCPatchSegmenter3::resampledPointcloud (PCCPatchSegmenter.cpp).
/// Differences from TMC2: maxAllowedDepth fixed to 255 instead of (1 << geometryNominal2dBitdepth) - 1; the distance threshold is the
/// distanceFiltering parameter (TMC2 hard-codes 32); peaks on peakPerBlockBlockSize blocks.
template <bool ProjectionMode>
inline void setPatchL1(Patch& patch, const int& extremum_D, const std::vector<typeGeometryInput>& peakPerBlock) {
    const size_t valueOverflowCheck =
        (1U << 8U) - 1 - p_->surfaceThickness;  // lf: In TMC2, 8 corresponds to geometryNominal2dBitdepth, which probably refers to the
                                                // geometry ouput (geometry maps use uint8)

    const size_t ppbShift = std::countr_zero(p_->peakPerBlockBlockSize);
    const size_t ppBlkShift = std::countr_zero(p_->patchPackingBlockSize);
    const size_t widthInPpBlk = patch.widthInPixel_ >> ppbShift;

    for (size_t v = 0; v < patch.heightInPixel_; ++v) {
        const size_t vPpBlkOffset = (v >> ppbShift) * widthInPpBlk;
        const size_t vOccBlkOffset = (v >> ppBlkShift) * patch.widthInPPBlk_;
        const size_t rowPos = v * patch.widthInPixel_;        
        
        for (size_t u = 0; u < patch.widthInPixel_; ++u) {
            const size_t pos = rowPos + u;
            const typeGeometryInput depth = patch.depthL1_[pos];
            if (depth == g_infiniteDepth) {
                continue;
            }

            // check if the current depth value is small enough to be stored in the geometry map (uint8)
            const bool overflow = ProjectionMode ? extremum_D > valueOverflowCheck + depth : depth > valueOverflowCheck + extremum_D;
            if (overflow) {
                patch.depthL1_[pos] = g_infiniteDepth;
                patch.depthPointIdxL1_[pos] = g_infinitePointIndex;
                continue;
            }

            const size_t pPpBlk = vPpBlkOffset + (u >> ppbShift);
            assert(pPpBlk < peakPerBlock.size());
            const int tmp_a = std::abs(depth - peakPerBlock[pPpBlk]);

            // If there is a hole (a missing point) in a patch, and it happens that this patch is long and overlap itself, then this check
            // allows not to put the isolated point.
            if (tmp_a > p_->distanceFiltering) {
                patch.depthL1_[pos] = g_infiniteDepth;
                patch.depthPointIdxL1_[pos] = g_infinitePointIndex;
                // The lowest (minimum depth) point at this position amoung all the points in the patch being at this position (1 or more) is
                // too far away (>32). So, all the remaining points at this position, if they exist, are higher than the lowest points, and so
                // they are also further away than 32.
                continue;
            }

            patch.ppBlockOccupancyMap_[vOccBlkOffset + (u >> ppBlkShift)] = 1U;

            if constexpr (ProjectionMode) {
                patch.depthL1_[pos] = static_cast<int16_t>((static_cast<int16_t>(extremum_D) - patch.depthL1_[pos])); // Turn into relative position
                //                                    axis --------------->     extrD 
                //                                          XX-X-------XX         |
                //                                      d = ^~~~~~~~~~~~~~~~~~~~~~^ 
            } else {
                patch.depthL1_[pos] = static_cast<int16_t>(patch.depthL1_[pos] - static_cast<int16_t>(extremum_D)); // Turn into relative position
                //                                 extrD   ---------------> axis     
                //                                   |      XX-X-------XX         
                //                               d = ^~~~~~~~~~~~~~~~~~~^ 
            }
        }
    }
}

/// Build the second layer (double layer) and decide, for each point of the connected component, whether it is coded, dropped or
/// recycled (put back in the PPI map for the next iteration); coded positions are added to the resampled set used by the seed test.
/// TMC2 equivalent: D1 computation of PCCPatchSegmenter3::segmentPatches, PCCPatchSegmenter3::resampledPointcloud and the raw point
/// selection (distance to the resampled cloud above maxAllowedDist2RawPointsSelection) (PCCPatchSegmenter.cpp).
/// Differences from TMC2: no reconstruction: an uncoded point is dropped when a coded point (the resampled set of this and the previous
/// patches) lies within the squared distance PSmaxAllowedDist2RawPointsDetection, the TMC2 maxAllowedDist2RawPointsDetection test,
/// otherwise recycled; points of filtered L1 pixels are always recycled; no colour similarity test for L2; in single layer, TMC2 without
/// EOM still adds D1 to its resampled cloud, uvg only the first layer.
template <typename keyType, PPI Ppi, bool DoubleLayer>
inline void finalizePatch(const ConnectedComponent& cc, const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame, Patch& patch,
                          robin_hood::unordered_map<keyType, size_t>& mapLocation1D, std::vector<bool>& pointIsInAPatch,
                          const typeGeometryInput& extremum_D, robin_hood::unordered_set<keyType>& resamplePointSetLocation1D) {
    constexpr size_t normalAxis = getPatchNormalAxis<Ppi>();
    constexpr size_t tangentAxis = getPatchTangentAxis<Ppi>();
    constexpr size_t bitangentAxis = getPatchBitangentAxis<Ppi>();
    constexpr bool projectionMode = getPatchProjectionMode<Ppi>();

    patch.sizeD_ = 0;

    if constexpr (DoubleLayer) {
        patch.depthL2_ = patch.depthL1_;            // Deep copy
        patch.depthPointIdxL2_ = patch.depthPointIdxL1_;  // Deep copy
    }

    const size_t gbd = p_->geoBitDepthInput;
    const size_t gbd2 = p_->geoBitDepthInput * 2;

    // Points of the connected component that are not coded in this patch. Their fate is decided once the two layers are final.
    std::vector<size_t> uncodedPoints;

    for (const size_t& pointIndex : cc.points) {
        const auto& point = frame->pointsGeometry[pointIndex];
        const size_t u = static_cast<size_t>(point[tangentAxis] - patch.posU_);
        const size_t v = static_cast<size_t>(point[bitangentAxis] - patch.posV_);
        const size_t p = v * patch.widthInPixel_ + u;
        const typeGeometryInput patchDL1 = patch.depthL1_[p];
        const keyType loc1D = location1DFromPoint<keyType>(point,gbd,gbd2);

        if (patchDL1 == g_infiniteDepth) {
            pointIsInAPatch[pointIndex] = false;
            mapLocation1D.emplace(loc1D, pointIndex);
            // lf: this point has been filtered (tmp_a>32). It will be processed during next iteration. There is no point in L1 here as the
            // filtering process is done on block of pixels.
            continue;
        }

        patch.sizeD_ = std::max<size_t>(patch.sizeD_, static_cast<size_t>(patchDL1));

        const typeGeometryInput d = patch.projectionMode_ ? (extremum_D - point[normalAxis]) : (point[normalAxis] - extremum_D);
        //        ---------------------> axis
        // If 0:   |   XX-X-------XX           " | " is extremum_D
        //     d = ^~~~~~~~~~~~~~~~^    = pt - extremum_D
        // If 1:       XX-X-------XX  |
        //        d =  ^~~~~~~~~~~~~~~^ = extremum_D - pt              

        if (patchDL1 == d) {
            // lf: this point is part of L1
            assert(patch.depthPointIdxL1_[p] == pointIndex);
            resamplePointSetLocation1D.emplace(loc1D);
            continue;
        }

        assert(d > patchDL1);
        const typeGeometryInput deltaD = d - patchDL1;   
        if constexpr (!DoubleLayer) { // Single layer
            uncodedPoints.push_back(pointIndex);
            continue;
        }
                
        // Double layer
        assert(d != patch.depthL2_[p]);
        if (d < patch.depthL2_[p]) {
            // This point is between the two layers, it is discarded.
            //          ------------------> axis
            //                        L2  L1
            //                        v   v
            // If 0:   |   XX-X-------XX--X 
            //                         ^
            //  d_L1 = a / d_L2 = a-2 
            //  d = a-1 --> d > d_L2  
            //         
            //             L1 L2
            //             v  v
            // If 1:       XX-X-------XX--X  | 
            //              ^
            //  d_L1 = a / d_L2 = a-2 
            //  d = a-1 --> d > d_L2  
            //  
            uncodedPoints.push_back(pointIndex);
            continue;
        }
        // [1]
        if (deltaD <= p_->surfaceThickness) { // If the point is inside the surface thickness
            assert(patch.depthL2_[p] != g_infiniteDepth);
            if (patch.depthL2_[p] != patchDL1) { // if the point is not part of the L1 [2]
                const auto overwrittenIdx = patch.depthPointIdxL2_[p];
                const auto& overwrittenPt = frame->pointsGeometry[overwrittenIdx];
                const keyType overwrittenLoc1D = location1DFromPoint<keyType>(overwrittenPt,gbd,gbd2);
                resamplePointSetLocation1D.erase(overwrittenLoc1D);
                // The overwritten point is now between the two layers, it is no longer coded.
                //        L1  L2   |       L1  L2    |       L1    L2
                //  [1]:  v   v    |  [2]: v - v *   |  [3]: v     v
                //        X - X    |       X - X X   |       X - - X
                uncodedPoints.push_back(overwrittenIdx);
            }
            patch.depthL2_[p] = d; // [3]
            patch.depthPointIdxL2_[p] = pointIndex; // [3]
            resamplePointSetLocation1D.emplace(loc1D);
            patch.sizeD_ = std::max<size_t>(patch.sizeD_, static_cast<size_t>(patch.depthL2_[p]));
            continue;
        }
        uncodedPoints.push_back(pointIndex);
    }

    // As in TMC2, an uncoded point is dropped when a coded point (first or second layer of this patch or of a previous one) lies within
    // the squared distance PSmaxAllowedDist2RawPointsDetection: the reconstruction represents it well enough. Otherwise it goes back to
    // the PPI map and seeds a new connected component. With useLosslessPS, every uncoded point goes back.
    // The neighbour search starts at squared distance 1, so a point at the exact position of a coded one is checked first.
    for (const size_t& pointIndex : uncodedPoints) {
        const auto& point = frame->pointsGeometry[pointIndex];
        const keyType loc1D = location1DFromPoint<keyType>(point, gbd, gbd2);
        if (!p_->useLosslessPS && (resamplePointSetLocation1D.contains(loc1D) || findNeighborSeed(point, resamplePointSetLocation1D))) {
            continue;
        }
        pointIsInAPatch[pointIndex] = false;
        mapLocation1D.emplace(loc1D, pointIndex);
    }
}

/// LPS version of finalizePatch: same layers, but no resampled set and no distance test; the recycled points are returned in
/// recycledPointIndices for the recursive connected component creation. The points of filtered first layer pixels are recycled. The
/// other uncoded points follow depth rules (all recycled with useLosslessPS). Single layer: dropped when closer than surfaceThickness
/// to the first layer, recycled otherwise. Double layer: dropped when between the two layers, replaced in the second layer, or beyond the
/// surface thickness by at most PSmaxAllowedDist2RawPointsDetection (a squared distance compared with a depth difference); farther
/// points are recycled.
/// TMC2 equivalent: D1 computation and raw point selection of PCCPatchSegmenter3::segmentPatches (PCCPatchSegmenter.cpp).
template <typename keyType, PPI Ppi, bool DoubleLayer>
inline void finalizePatchLPS(const ConnectedComponent& cc, const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame, Patch& patch,
                          std::vector<size_t>& recycledPointIndices,
                          const typeGeometryInput& extremum_D) {
    constexpr size_t normalAxis = getPatchNormalAxis<Ppi>();
    constexpr size_t tangentAxis = getPatchTangentAxis<Ppi>();
    constexpr size_t bitangentAxis = getPatchBitangentAxis<Ppi>();

    patch.sizeD_ = 0;

    if constexpr (DoubleLayer) {
        patch.depthL2_ = patch.depthL1_;            // Deep copy
        patch.depthPointIdxL2_ = patch.depthPointIdxL1_;  // Deep copy
    }

    for (const size_t& pointIndex : cc.points) {
        const auto& point = frame->pointsGeometry[pointIndex];
        const size_t u = static_cast<size_t>(point[tangentAxis] - patch.posU_);
        const size_t v = static_cast<size_t>(point[bitangentAxis] - patch.posV_);
        const size_t p = v * patch.widthInPixel_ + u;
        const typeGeometryInput patchDL1 = patch.depthL1_[p];

        if (patchDL1 == g_infiniteDepth) {
            // lf: this point has been filtered (tmp_a>32). It will be processed during next iteration. There is no point in L1 here as the
            // filtering process is done on block of pixels.
            recycledPointIndices.push_back(pointIndex);
            continue;
        }
        patch.sizeD_ = std::max<size_t>(patch.sizeD_, static_cast<size_t>(patchDL1));

        const typeGeometryInput d = patch.projectionMode_ ? (extremum_D - point[normalAxis]) : (point[normalAxis] - extremum_D);
        //        ---------------------> axis
        // If 0:   |   XX-X-------XX           " | " is extremum_D
        //     d = ^~~~~~~~~~~~~~~~^    = pt - extremum_D
        // If 1:       XX-X-------XX  |
        //        d =  ^~~~~~~~~~~~~~~^ = extremum_D - pt              

        if (patchDL1 == d) {
            // lf: this point is part of L1
            assert(patch.depthPointIdxL1_[p] == pointIndex);
            continue;
        }

        assert(d > patchDL1);
        const typeGeometryInput deltaD = d - patchDL1;      
        if constexpr (!DoubleLayer) { // Single layer
            if (deltaD >= p_->surfaceThickness || p_->useLosslessPS) {
                recycledPointIndices.push_back(pointIndex);
            }
            continue;
        }
        
        // Double layer
        assert(d != patch.depthL2_[p]);
        if (d < patch.depthL2_[p]) {
            // This point is between the two layers, it is discarded.
            //          ------------------> axis
            //                        L2  L1
            //                        v   v
            // If 0:   |   XX-X-------XX--X 
            //                         ^
            //  d_L1 = a / d_L2 = a-2 
            //  d = a-1 --> d > d_L2  
            //         
            //             L1 L2
            //             v  v
            // If 1:       XX-X-------XX--X  | 
            //              ^
            //  d_L1 = a / d_L2 = a-2 
            //  d = a-1 --> d > d_L2  
            //
            if(p_->useLosslessPS) {
                recycledPointIndices.push_back(pointIndex);
            }

            continue;
        }
        // [1]
        if (deltaD <= p_->surfaceThickness) { // If the point is inside the surface thickness AND not between the two layers
            // The overwritten point is between the two layers, it is discarded.  * is the new point
            //        L1  L2   |       L1  L2    |       L1    L2
            //  [1]:  v   v    |  [2]: v - v *   |  [3]: v     v
            //        X - X    |       X - X X   |       X - - X
            assert(patch.depthL2_[p] != g_infiniteDepth);
            if (patch.depthL2_[p] != patchDL1 && p_->useLosslessPS) { // if the point is not part of the L1 [2]
                // there are two different points at this location in L1 and L2.
                const size_t overwrittendPointIndex = patch.depthPointIdxL2_[p];
                recycledPointIndices.push_back(overwrittendPointIndex);
            }
            patch.depthL2_[p] = d; // [3]
            patch.depthPointIdxL2_[p] = pointIndex; // [3]
            patch.sizeD_ = std::max<size_t>(patch.sizeD_, static_cast<size_t>(patch.depthL2_[p]));
            continue;
        }
        if (deltaD <= p_->PSmaxAllowedDist2RawPointsDetection) {
            // lf: this condition should not exist for LPS
            // Out of range: 5
            // If we are here: 
                // deltaD > p_->surfaceThickness = 4
                // deltaD <= p_->PSmaxAllowedDist2RawPointsDetection = 5 ==> deltaD = 5
                // So, if the point if too close to the surface thickness border, the point is discarded... 
                //      X - - X - X - - - - - - X 
                //      ^     ^   ^
                //      L1    L2| C 
                //      0 1 2 3 4 5 
            if (p_->useLosslessPS) {
                recycledPointIndices.push_back(pointIndex);
            }
            continue;
        }
        recycledPointIndices.push_back(pointIndex);
    }
}

/// Create a patch from a connected component: axes, projection mode, 2D bounding box, D1 (posD_), first and second layers.
/// TMC2 equivalent: patch creation in the connected component loop of PCCPatchSegmenter3::segmentPatches (PCCPatchSegmenter.cpp).
/// Differences from TMC2: width and height are the connected component bounding box rounded up to max(occupancyMapDSResolution,
/// peakPerBlockBlockSize, patchPackingBlockSize) (TMC2: maximum u/v of the D0 points, in occupancyResolution blocks); the projection
/// mode is flipped when swapPPI is true (see swapPPI in parameters.hpp). uvgVPCCenc does not split large patches (TMC2 maxPatchSize,
/// 1024 by default and in the CTC).
template <typename keyType,PPI Ppi>
inline void createPatch(Patch& patch, const ConnectedComponent& cc, const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
                        std::vector<bool>& pointIsInAPatch, robin_hood::unordered_map<keyType, size_t>& mapLocation1D,
                        robin_hood::unordered_set<keyType>& resamplePointSetLocation1D,
                        std::vector<typeGeometryInput>& sharedPeakPerBlock) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION", "Create patch for frame " + std::to_string(frame->frameId) + "\n");
    constexpr size_t normalAxis = getPatchNormalAxis<Ppi>();
    constexpr size_t tangentAxis = getPatchTangentAxis<Ppi>();
    constexpr size_t bitangentAxis = getPatchBitangentAxis<Ppi>();
    constexpr bool projectionMode = getPatchProjectionMode<Ppi>();
    
    const size_t dsRes = p_->occupancyMapDSResolution;
    const size_t width = cc.maxU - cc.minU;
    const size_t height = cc.maxV - cc.minV;
    
    // const size_t ppbRes = dsRes == 1 ? 2 : dsRes; // peak per block filter block size in pixel (resolution)
    const size_t ppbRes = p_->peakPerBlockBlockSize; // peak per block filter block size in pixel (resolution)
    
    patch.normalAxis_ = normalAxis;
    patch.tangentAxis_ = tangentAxis;
    patch.bitangentAxis_ = bitangentAxis;
    patch.projectionMode_ = (projectionMode + p_->swapPPI) % 2; // swap the projection mode value if swapPPI is true
    patch.patchPpi_ = Ppi;
    patch.posU_ = cc.minU;
    patch.posV_ = cc.minV;
    
    const size_t quantizerPatchSize = std::max(dsRes, std::max(ppbRes,p_->patchPackingBlockSize));

    // The patch holds points at minU and at maxU: it is maxU - minU + 1 pixels wide (same for the height).
    patch.widthInPixel_ = uvgutils::roundUp(width + 1, quantizerPatchSize);
    patch.heightInPixel_ = uvgutils::roundUp(height + 1, quantizerPatchSize);

    patch.widthInPPBlk_ = patch.widthInPixel_ / p_->patchPackingBlockSize; 
    patch.heightInPPBlk_ = patch.heightInPixel_ / p_->patchPackingBlockSize;
    
    const size_t widthPeakPerBlockBlk = patch.widthInPixel_ / ppbRes;
    const size_t heightPeakPerBlockBlk = patch.heightInPixel_ / ppbRes;
    
    const size_t patchSize = patch.widthInPixel_ * patch.heightInPixel_;
    patch.ppBlockOccupancyMap_.resize(patch.widthInPPBlk_ * patch.heightInPPBlk_, 0U);
    
    patch.area_ = patchSize;    
    patch.depthL1_.assign(patchSize, g_infiniteDepth);
    patch.depthPointIdxL1_.assign(patchSize, g_infinitePointIndex);
    sharedPeakPerBlock.assign(widthPeakPerBlockBlk * heightPeakPerBlockBlk, !patch.projectionMode_ ? g_infiniteDepth : 0);
        // If projectionMode 0: positive axis --> find max --> init to 0
        //                       ------------------> axis
        //                    min               
        //                     |    XX-X-------XX
        //                     ---------------->^
        // If projectionMode 1: negative axis --> find min --> init to infinite
        //                       ------------------> axis
        //                                           max
        //                          XX-X-------XX     |
        //                          ^<-----------------

    int extremum_D = patch.projectionMode_ ? 0 : g_infiniteDepth; // Was minD but can be a max. So name is now "extremum_D"
    if(patch.projectionMode_){
        setInitialPatchL1<true>(patch, cc, sharedPeakPerBlock, frame, extremum_D);
    } else {
        setInitialPatchL1<false>(patch, cc, sharedPeakPerBlock, frame, extremum_D);
    }

    if (p_->minLevel != 0) {
        extremum_D = patch.projectionMode_ ? static_cast<int>(uvgutils::roundUp(extremum_D, p_->minLevel)) :  static_cast<int>((extremum_D/p_->minLevel)*p_->minLevel);
    }
    patch.posD_ = static_cast<size_t>(extremum_D);

    if(patch.projectionMode_) {
        setPatchL1<true>(patch, extremum_D, sharedPeakPerBlock);
    } else {
        setPatchL1<false>(patch, extremum_D, sharedPeakPerBlock);
    }

    if (p_->doubleLayer) {
        finalizePatch<keyType, Ppi, true>(cc, frame, patch, mapLocation1D, pointIsInAPatch, extremum_D, resamplePointSetLocation1D);
    } else {
        finalizePatch<keyType, Ppi, false>(cc, frame, patch, mapLocation1D, pointIsInAPatch, extremum_D, resamplePointSetLocation1D);
    }
}

/// Create the connected components of one iteration: every unassigned point (first iteration) or every recycled point that passes the
/// seed test (later iterations) starts a component.
/// TMC2 equivalent: connected component extraction in the raw point loop of PCCPatchSegmenter3::segmentPatches (PCCPatchSegmenter.cpp).
/// Differences from TMC2: the points of a PPI with fewer than PSminPointCountPerCC points are discarded upfront; the size filter is
/// applied in patchSegmentation; the seed test is skipped with useLosslessPS.
template <typename keyType, bool FirstIteration>
inline void createConnectedComponents(std::vector<bool>& pointIsInAPatch, std::vector<bool>& pointCanBeASeed,
                                      const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
                                      const robin_hood::unordered_set<keyType>& resamplePointSetLocation1D,
                                      const std::vector<PPI>& pointsPPIs,
                                      std::array<robin_hood::unordered_map<keyType, size_t>, 6>& mapList,
                                      std::vector<ConnectedComponent>& connectedComponents,
                                      std::vector<size_t>& sharedFifo) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION",
                                                     "Create connected components for frame " + std::to_string(frame->frameId) + "\n");
    
    for(size_t ppiCC=0; ppiCC<6; ++ppiCC) {
        if(mapList[ppiCC].size() >= p_->PSminPointCountPerCC) continue;
        for(auto ptPoint: mapList[ppiCC]) {
            pointIsInAPatch[ptPoint.second] = true;
        }
    }
    
    for (size_t seedIndex = 0; seedIndex < pointIsInAPatch.size(); ++seedIndex) {
        if (pointIsInAPatch[seedIndex]) continue;
        if constexpr (!FirstIteration) {
            if (!pointCanBeASeed[seedIndex]) continue;
        }
        // There is no neighboring point of this seed that is in the resample. It is then a correct seed.
        
        const PPI ppiCC = pointsPPIs[seedIndex];
        if(p_->discardInternalVoxels) {
            if(ppiCC == PPI::notAssigned) {
                continue;
            }
        }

        const uvgutils::VectorN<typeGeometryInput, 3>& ptSeed = frame->pointsGeometry[seedIndex];
        if constexpr (!FirstIteration) {
            // Find a correct seed point to start a connected component
            if(!p_->useLosslessPS && findNeighborSeed(ptSeed, resamplePointSetLocation1D)) {
                pointCanBeASeed[seedIndex] = false;
                continue;
            }
        }


        connectedComponents.emplace_back(ppiCC);
        createConnectedComponent<keyType>(frame, seedIndex, pointIsInAPatch, connectedComponents.back(), mapList[toIndex(ppiCC)], ptSeed, sharedFifo);
    }
}
/// LPS: split the recycled points of a patch into connected components.
/// TMC2 equivalent: none (LPS recursion; TMC2 re-segments the raw points in the next iteration of PCCPatchSegmenter3::segmentPatches).
template <typename keyType>
inline void pointBasedConnectedComponentsCreation(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
                                                  const PPI ppi,
                                                  robin_hood::unordered_map<keyType, size_t>& recycledPoints,
                                                  std::vector<ConnectedComponent>& connectedComponents,
                                                  std::vector<size_t>& sharedFifo) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION",
                                                     "Create connected components for frame " + std::to_string(frame->frameId) + "\n");

    while (!recycledPoints.empty()) {
        auto seedIt = recycledPoints.begin();
        connectedComponents.emplace_back(ppi);
        pointBasedConnectedComponentCreation<keyType>(frame, seedIt, connectedComponents.back(), recycledPoints, sharedFifo);
    }
}

/// LPS: false when pointCount points cannot reach the minimum NAP value even in the best case, so they can be discarded early.
// Theoritical maximun NAP value according to the number of recycled points
// In the best case scenario in which the N recycled point produce the maximum NAP value,
//    it can remain smaller than the LPSminNAPValuePerCC, and those points can be early discarded
inline bool canReachMinNAP(const size_t pointCount, const size_t adjustedMinNAP) {
    if (pointCount == 0) {
        return false;
    }
    if (p_->useLosslessPS) {
        return true;
    }
    if (pointCount == 1) {
        return false; // 1 point always gives ccArea == 0
    }
    if (p_->PSMaxPropagationDistance == 1) {
        return (pointCount * pointCount) > (8 * adjustedMinNAP);
    }

    // distance propagation > 1
    // This formula is acurate for d = 2 and d = 3
    // However, it is an approoximation for d > 3    
    return (pointCount * (pointCount - 1)) > (4 * adjustedMinNAP);
}

/// LPS: create a patch from a connected component if it passes the NAP filter, then recurse on the connected components formed by its
/// recycled points.
/// TMC2 equivalent: patch creation of PCCPatchSegmenter3::segmentPatches (PCCPatchSegmenter.cpp); the recursion replaces the TMC2 raw
/// point iterations.
/// Differences from TMC2: the connected component filter is the NAP value (point count x area / perimeter of the bounding box against
/// LPSminNAPValuePerCC x LPSNAPValueFactorGeoBitDepthInput) instead of minPointCountPerCCPatchSegmentation; components with a zero-area
/// bounding box are skipped unless useLosslessPS; other differences as createPatch.
template <typename keyType,PPI Ppi>
inline void patchCreationLPS(std::vector<Patch>& patchList, ConnectedComponent& cc, const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
                        std::vector<typeGeometryInput>& sharedPeakPerBlock,std::vector<size_t>& sharedFifo,std::vector<size_t>& sharedRecycledPointsIndices,
                    const size_t& quantizerPatchSize
        
        
    ) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION", "Create patch for frame " + std::to_string(frame->frameId) + "\n");

    const size_t adjustedMinNAP = p_->LPSminNAPValuePerCC * static_cast<float>(p_->LPSNAPValueFactorGeoBitDepthInput); // adjust the parameter to the input resolution (LPSminNAPValuePerCC is tuned for Voxel 10 sequences)

    // Early stop for very small ccs
    if (!canReachMinNAP(cc.points.size(), adjustedMinNAP)) {
        return;
    }

    // Stop condition set for recursive function
        // Patch point
        // Long patch of thickness 1
    const double ccArea = (cc.maxU-cc.minU)*(cc.maxV-cc.minV);
    if(ccArea == 0 && !p_->useLosslessPS) { // also criterion for checking if maxU = minU or maxV = minV
        return;       // <=> height = 0 or width = 0 
    }

    // Simplified compactness condition
    const double ccPeri = 2.0 * (cc.maxU-cc.minU + cc.maxV-cc.minV);
    if(ccArea * cc.points.size() < ccPeri * adjustedMinNAP) {  // equivalent: (ccArea / ccPeri) * cc.points.size() < p_->LPSminNAPValuePerCC
        return;
    }
    
    patchList.emplace_back();
    auto& patch = patchList.back();
    patch.patchIndex_ = patchList.size();

    constexpr size_t normalAxis = getPatchNormalAxis<Ppi>();
    constexpr size_t tangentAxis = getPatchTangentAxis<Ppi>();
    constexpr size_t bitangentAxis = getPatchBitangentAxis<Ppi>();
    constexpr bool projectionMode = getPatchProjectionMode<Ppi>();

    const size_t width = cc.maxU - cc.minU;
    const size_t height = cc.maxV - cc.minV;

    const size_t ppbRes = p_->peakPerBlockBlockSize; // peak per block filter block size in pixel (resolution)

    patch.normalAxis_ = normalAxis;
    patch.tangentAxis_ = tangentAxis;
    patch.bitangentAxis_ = bitangentAxis;
    patch.projectionMode_ = (projectionMode + p_->swapPPI) % 2; // swap the projection mode value if swapPPI is true
    patch.patchPpi_ = Ppi;
    patch.posU_ = cc.minU;
    patch.posV_ = cc.minV;
    // patch.widthInPPBlk_ = width / dsRes + 1;
    // patch.heightInPPBlk_ = height / dsRes + 1;
    // patch.widthInPixel_ = uvgutils::roundUp(width + 1, dsRes);
    // patch.heightInPixel_ = uvgutils::roundUp(height + 1, dsRes);
    // -----------

    // The patch holds points at minU and at maxU: it is maxU - minU + 1 pixels wide (same for the height).
    patch.widthInPixel_ = uvgutils::roundUp(width + 1, quantizerPatchSize);
    patch.heightInPixel_ = uvgutils::roundUp(height + 1, quantizerPatchSize);
    patch.widthInPPBlk_ = patch.widthInPixel_ / p_->patchPackingBlockSize; 
    patch.heightInPPBlk_ = patch.heightInPixel_ / p_->patchPackingBlockSize;
    const size_t widthPeakPerBlockBlk = patch.widthInPixel_ / ppbRes;
    const size_t heightPeakPerBlockBlk = patch.heightInPixel_ / ppbRes;
    // -----------
    const size_t patchSize = patch.widthInPixel_ * patch.heightInPixel_;
    patch.ppBlockOccupancyMap_.resize(patch.widthInPPBlk_ * patch.heightInPPBlk_, 0U);    

    patch.area_ = patchSize;

    // assert(patch.widthInPPBlk_ == patch.widthInPixel_ / dsRes && patch.heightInPPBlk_ == patch.heightInPixel_ / dsRes);

    patch.depthL1_.assign(patchSize, g_infiniteDepth);
    patch.depthPointIdxL1_.assign(patchSize, g_infinitePointIndex);

    sharedPeakPerBlock.assign(widthPeakPerBlockBlk * heightPeakPerBlockBlk, !patch.projectionMode_ ? g_infiniteDepth : 0);

        // If projectionMode 0: positive axis --> find max --> init to 0
        //                       ------------------> axis
        //                    min               
        //                     |    XX-X-------XX
        //                     ---------------->^
        // If projectionMode 1: negative axis --> find min --> init to infinite
        //                       ------------------> axis
        //                                           max
        //                          XX-X-------XX     |
        //                          ^<-----------------

    int extremum_D = patch.projectionMode_ ? 0 : g_infiniteDepth; // Was minD but can be a max. So name is now "extremum_D"

    if(patch.projectionMode_){
        setInitialPatchL1<true>(patch, cc, sharedPeakPerBlock, frame, extremum_D);
    } else {
        setInitialPatchL1<false>(patch, cc, sharedPeakPerBlock, frame, extremum_D);
    }

    if (p_->minLevel != 0) {
        extremum_D = patch.projectionMode_ ? static_cast<int>(uvgutils::roundUp(extremum_D, p_->minLevel)) :  static_cast<int>((extremum_D/p_->minLevel)*p_->minLevel);
    }
    patch.posD_ = static_cast<size_t>(extremum_D);

    if(patch.projectionMode_) {
        setPatchL1<true>(patch, extremum_D, sharedPeakPerBlock);
    } else {
        setPatchL1<false>(patch, extremum_D, sharedPeakPerBlock);
    }
    
    sharedRecycledPointsIndices.clear();
    if (p_->doubleLayer) {
        finalizePatchLPS<keyType, Ppi, true>(cc, frame, patch, sharedRecycledPointsIndices, extremum_D);
    } else {
        finalizePatchLPS<keyType, Ppi, false>(cc, frame, patch, sharedRecycledPointsIndices, extremum_D);
    }

    // Early stop to avoid creating for very small ccs
    if (!canReachMinNAP(sharedRecycledPointsIndices.size(), adjustedMinNAP)) {
        return;
    }

    robin_hood::unordered_map<keyType, size_t> recycledPoints;
    recycledPoints.reserve(sharedRecycledPointsIndices.size());
    const size_t gbd = p_->geoBitDepthInput;
    const size_t gbd2 = p_->geoBitDepthInput * 2;
    for (const size_t ptIdx : sharedRecycledPointsIndices) {
        const keyType loc1D = location1DFromPoint<keyType>(frame->pointsGeometry[ptIdx], gbd, gbd2);
        recycledPoints.emplace(loc1D, ptIdx);
    }

    // Create the CC of the remaining points
    std::vector<ConnectedComponent> newCCs;
    pointBasedConnectedComponentsCreation<keyType>(frame, Ppi, recycledPoints, newCCs, sharedFifo);
    // Recursive part
    for(ConnectedComponent& cc_rec : newCCs) { // for CC recursive
        patchCreationLPS<keyType, Ppi>(patchList, cc_rec, frame, sharedPeakPerBlock,sharedFifo, sharedRecycledPointsIndices, quantizerPatchSize);
    }
}

/// Count the points that are in no patch layer (statistics only).
void collectLostPoints(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame, const std::vector<uvgvpcc_enc::Patch>& patchList) {
    size_t numberOfLostPointPS = 0;
    std::vector<bool> pointColored(frame->pointsGeometry.size(), false);
    for (const auto& patch : patchList) {
        const auto color = patchColors[patch.patchIndex_ % patchColors.size()];
        for (size_t v = 0; v < patch.heightInPixel_; ++v) {
            for (size_t u = 0; u < patch.widthInPixel_; ++u) {
                const size_t pos = v * patch.widthInPixel_ + u;
                const typeGeometryInput depth = patch.depthL1_[pos];
                if (depth == g_infiniteDepth) {
                    if (p_->doubleLayer) {
                        assert(patch.depthL2_[pos] == g_infiniteDepth);
                    }
                    continue;
                }
                const size_t ptIndexL1 = patch.depthPointIdxL1_[pos];
                pointColored[ptIndexL1] = true;

                if (!p_->doubleLayer) continue;
                const size_t ptIndexL2 = patch.depthPointIdxL2_[pos];
                if (ptIndexL1 == ptIndexL2) continue;
                pointColored[ptIndexL2] = true;
            }
        }
    }
    for (int i = 0; i < frame->pointsGeometry.size(); ++i) {
        if (pointColored[i]) continue;
        // Points that are not within a patch are colored in red
        numberOfLostPointPS++;
    }
    stats.collectData(frame->frameId, DataId::NumberOfLostPoints, numberOfLostPointPS);    
}


}  // Anonymous namespace

/// Reference patch segmentation (useLPS=false): alternate connected component creation and patch creation until no new connected
/// component is created.
/// TMC2 equivalent: PCCPatchSegmenter3::segmentPatches (PCCPatchSegmenter.cpp).
/// Differences from TMC2: no reconstruction, the points to re-segment are chosen by finalizePatch from the coded points; the loop stops
/// when no connected component is created (TMC2: no raw point left, or no component above the size filter).
/// uvgVPCCenc does not split large patches (TMC2 maxPatchSize, 1024 by default and in the CTC). The other TMC2 options of this stage
/// that are off in the lossy CTC (EOM, surface separation, high-gradient separation, patch expansion, point cloud partitioning,
/// additional projection planes) are not implemented.
template<typename keyType>
void PatchGeneration::patchSegmentation(const std::vector<PPI>& pointsPPIs) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION",
                                                     "Patch segmentation of frame " + std::to_string(frame_->frameId) + "\n");

    const size_t pointCount = frame_->pointsGeometry.size();
    
    auto gofPtr = frame_->gof.lock();
    assert(gofPtr);
    const size_t framePos = frame_->frameId % p_->sizeGOF;
    
    std::vector<bool> pointIsInAPatch(pointCount, false);
    std::vector<bool> pointCanBeASeed(pointCount, true);
    std::array<robin_hood::unordered_map<keyType, size_t>, 6> mapList;
    for (auto& map : mapList) {
        map.reserve(65536);
    }

    const size_t gbd = p_->geoBitDepthInput;
    const size_t gbd2 = p_->geoBitDepthInput * 2;    
    for (size_t ptIndex = 0; ptIndex < pointCount; ++ptIndex) {
        const keyType pointLocation1D = location1DFromPoint<keyType>(frame_->pointsGeometry[ptIndex],gbd,gbd2);
        if(p_->discardInternalVoxels) {
            if (pointsPPIs[ptIndex] == PPI::notAssigned) {
                continue;
            }
        } else {
            assert(isProjectionPlane(pointsPPIs[ptIndex]));
        }
        mapList[toIndex(pointsPPIs[ptIndex])].emplace(pointLocation1D, ptIndex);
    }
    
    robin_hood::unordered_set<keyType> resamplePointSetLocation1D;
    resamplePointSetLocation1D.reserve(pointCount);
    
    std::vector<ConnectedComponent> connectedComponents;
    connectedComponents.reserve(256);

    std::vector<size_t> sharedFifo;
    sharedFifo.reserve(65536);
    std::vector<typeGeometryInput> sharedPeakPerBlock;
    sharedPeakPerBlock.reserve(16384); 
    
    // Connected components creation (first iteration)
    createConnectedComponents<keyType,true>(pointIsInAPatch, pointCanBeASeed, frame_, resamplePointSetLocation1D, pointsPPIs, mapList,
        connectedComponents, sharedFifo);
        
    
    auto& patchList = *frame_->patchList;
    patchList.reserve(256);
    
    while (!connectedComponents.empty()) {
        // Patches creation
        for (const ConnectedComponent& cc : connectedComponents) {
            
            if (cc.points.size() < p_->PSminPointCountPerCC) continue;
            patchList.emplace_back();
            auto& patch = patchList.back();
            patch.patchIndex_ = patchList.size();

            switch (cc.ppi) {
                case PPI::ppi0:
                    createPatch<keyType, PPI::ppi0>(patch, cc, frame_, pointIsInAPatch, mapList[0], resamplePointSetLocation1D, sharedPeakPerBlock);
                    break;
                case PPI::ppi1:
                    createPatch<keyType, PPI::ppi1>(patch, cc, frame_, pointIsInAPatch, mapList[1], resamplePointSetLocation1D, sharedPeakPerBlock);
                    break;
                case PPI::ppi2:
                    createPatch<keyType, PPI::ppi2>(patch, cc, frame_, pointIsInAPatch, mapList[2], resamplePointSetLocation1D, sharedPeakPerBlock);
                    break;
                case PPI::ppi3:
                    createPatch<keyType, PPI::ppi3>(patch, cc, frame_, pointIsInAPatch, mapList[3], resamplePointSetLocation1D, sharedPeakPerBlock);
                    break;
                case PPI::ppi4:
                    createPatch<keyType, PPI::ppi4>(patch, cc, frame_, pointIsInAPatch, mapList[4], resamplePointSetLocation1D, sharedPeakPerBlock);
                    break;
                case PPI::ppi5:
                    createPatch<keyType, PPI::ppi5>(patch, cc, frame_, pointIsInAPatch, mapList[5], resamplePointSetLocation1D, sharedPeakPerBlock);
                    break;
                default:
                    assert(false);
                    break;
            }
        }

        // Connected components creation
        connectedComponents.clear();
        createConnectedComponents<keyType,false>(pointIsInAPatch, pointCanBeASeed, frame_, resamplePointSetLocation1D, pointsPPIs,
                                         mapList, connectedComponents, sharedFifo);
    }

    if(p_->exportStatistics){
        size_t numberOfLostPointPS = 0;
        std::vector<uvgutils::VectorN<uint8_t, 3>> attributes(frame_->pointsGeometry.size());
        std::vector<bool> pointColored(frame_->pointsGeometry.size(), false);
        for (const auto& patch : patchList) {
            const auto color = patchColors[patch.patchIndex_ % patchColors.size()];
            for (size_t v = 0; v < patch.heightInPixel_; ++v) {
                for (size_t u = 0; u < patch.widthInPixel_; ++u) {
                    const size_t pos = v * patch.widthInPixel_ + u;
                    const typeGeometryInput depth = patch.depthL1_[pos];
                    if (depth == g_infiniteDepth) {
                        if (p_->doubleLayer) {
                            assert(patch.depthL2_[pos] == g_infiniteDepth);
                        }
                        continue;
                    }
                    const size_t ptIndexL1 = patch.depthPointIdxL1_[pos];
                    attributes[ptIndexL1] = color;
                    pointColored[ptIndexL1] = true;

                    if (!p_->doubleLayer) continue;
                    const size_t ptIndexL2 = patch.depthPointIdxL2_[pos];
                    if (ptIndexL1 == ptIndexL2) continue;
                    attributes[ptIndexL2] = color;
                    pointColored[ptIndexL2] = true;
                }
            }
        }
        for (int i = 0; i < frame_->pointsGeometry.size(); ++i) {
            if (pointColored[i]) continue;
            // Points that are not within a patch are colored in red
            numberOfLostPointPS++;
        }
        // stats.setNumberOfLostPoints(frame->frameId, numberOfLostPointPS);
        stats.collectData(frame_->frameId, DataId::NumberOfLostPoints, numberOfLostPointPS);
    }

    if (p_->exportIntermediateFiles) {
        FileExport::exportPointCloudPatchSegmentationColor(frame_);
        FileExport::exportPointCloudPatchSegmentationBorder(frame_);
        FileExport::exportPointCloudPatchSegmentationBorderBlank(frame_);
    }

}

template void PatchGeneration::patchSegmentation<uint64_t>(
    const std::vector<PPI>&
);


template void PatchGeneration::patchSegmentation<uint32_t>(
    const std::vector<PPI>&
);

template void PatchGeneration::patchSegmentation<uint16_t>(
    const std::vector<PPI>&
);


// TODO(mf): add a filter (proxi) qui ne regarde pas le vrai nombre de point afin de discard les CC n'ayant que très peu de voxels dans eux.

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////// NEW PATCH SEGMENTATION ////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

/// LPS: create the connected components at the voxel level by propagation over the rsVoxels (see patchGeneration.hpp).
/// TMC2 equivalent: none (replaces the point-level connected component extraction of PCCPatchSegmenter3::segmentPatches).
template <typename keyType, bool applyRSOnInternalVoxels>
inline void PatchGeneration::rsVoxelBasedConnectedComponentsCreation(const std::vector<PPI>& voxelsPPIs,
                                      size_t& CCidx, // serve as CCCount at the end of this function
                                      std::vector<size_t>& voxelIdToCCId,
                                      std::vector<size_t>& sharedFifo,
                                      const std::vector<size_t>& parentVoxelIdToVoxelId,std::vector<PPI>& ccToPPI
                                      ) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION",
                                                     "Create connected components for frame " + std::to_string(frame_->frameId) + "\n");

    std::vector<bool> voxelIsInAPatch(voxelsPPIs.size(), false);
    auto& rsVoxAttributeList = *frame_->rsVoxAttributeList;
    std::vector<bool> rsVoxIsInAPatch(rsVoxAttributeList.size(), false);

    PPI ppiCC = PPI::notAssigned;
    auto& voxelsInRSVoxels = *frame_->voxelsInRSVoxels;


    // For loop on the big voxels of Refine Segmentation
    for(size_t seedRSVoxIndex = 0 ; seedRSVoxIndex < rsVoxAttributeList.size() ; seedRSVoxIndex++){
        bool hasBeenMDEV = false;
        // If the big RS voxel is in a patch, we continue
        if(rsVoxIsInAPatch[seedRSVoxIndex] == true) continue;
        // Defaut value for patch detection
        ppiCC = PPI::notAssigned;
        // If the RS voxel is not uniform
        if(rsVoxAttributeList[seedRSVoxIndex].class_ == RSVoxClass::M_DIRECT_EDGE) {
            // Find a voxel inside that is not in a patch
            bool voxFound = false;
            for(size_t voxelIdx : voxelsInRSVoxels[seedRSVoxIndex]) {
                if constexpr (applyRSOnInternalVoxels) {voxelIdx = parentVoxelIdToVoxelId[voxelIdx];}
                // If such a voxel is found, its PPI defines the CCppi
                if(voxelIsInAPatch[voxelIdx] == false && voxFound == false) {
                    ppiCC = voxelsPPIs[voxelIdx];
                    voxelIsInAPatch[voxelIdx] = true;
                    voxelIdToCCId[voxelIdx] = CCidx;
                    voxFound = true;
                    hasBeenMDEV = true;
                }
                if(voxFound == true) {
                    if(voxelIsInAPatch[voxelIdx] == false && voxelsPPIs[voxelIdx] == ppiCC){
                        voxelIsInAPatch[voxelIdx] = true;
                        voxelIdToCCId[voxelIdx] = CCidx;
                    }
                }
            }
            // If such a voxel is not found, in this case, the RS voxel is already in a patch (all of its voxels are in a patch)
            if(voxFound == false) {
                rsVoxIsInAPatch[seedRSVoxIndex] = true;
                continue;
            }
        // The RS voxel is uniform (NE-V, IDE-V or SDE-V): the voxels share the same PPI
        } else {
            // the CCppi is the one of the voxel
            ppiCC = rsVoxAttributeList[seedRSVoxIndex].ppi_;
            // For the voxels inside the RS voxel
            for(auto voxelIdx : voxelsInRSVoxels[seedRSVoxIndex]) {
                if constexpr (applyRSOnInternalVoxels) {voxelIdx = parentVoxelIdToVoxelId[voxelIdx];}
                // the voxel is in a patch
                voxelIsInAPatch[voxelIdx] = true;
                // Attribution to the CC
                voxelIdToCCId[voxelIdx] = CCidx;
            }
            rsVoxIsInAPatch[seedRSVoxIndex] = true;
        }
        sharedFifo.clear();
        sharedFifo.emplace_back(seedRSVoxIndex);
        size_t fifo_idx = 0;
        // While we find new neighbors
        while(fifo_idx < sharedFifo.size()) {
            const size_t idx = sharedFifo[fifo_idx++];
            // For loop on the neighbors of the current RS voxel
            for(size_t adjRSVoxIdx : (*frame_->ADJList4PS)[idx]) {
                // If the neighboring RS voxel is alreado in a patch, continue
                if(rsVoxIsInAPatch[adjRSVoxIdx] == true) continue;
                // If the neighboring RS voxel is MDE-V
                if(rsVoxAttributeList[adjRSVoxIdx].class_ == RSVoxClass::M_DIRECT_EDGE) {
                    bool hasAVoxPPI = false;
                    // For all voxels in the RS voxel
                    for(auto voxelIdx : voxelsInRSVoxels[adjRSVoxIdx]) {
                        if constexpr (applyRSOnInternalVoxels) {voxelIdx = parentVoxelIdToVoxelId[voxelIdx];}
                        // If the voxel's PPI is the same as the CCppi
                        if(voxelsPPIs[voxelIdx] == ppiCC && voxelIsInAPatch[voxelIdx] == false) {
                            // We put the voxel in the CC
                            voxelIsInAPatch[voxelIdx] = true;
                            voxelIdToCCId[voxelIdx] = CCidx;
                            hasAVoxPPI = true;
                        }
                    }
                    if(hasAVoxPPI == true) {
                        sharedFifo.emplace_back(adjRSVoxIdx);
                    }
                // If the neighboring RS voxel is uniform (NE-V, IDE-V or SDE-V)    
                } else {
                    // If the RS voxel's PPI is the same as the CCppi
                    if(rsVoxAttributeList[adjRSVoxIdx].ppi_ == ppiCC) {
                        // The RS voxel is considered in a patch
                        rsVoxIsInAPatch[adjRSVoxIdx] = true;
                        // We put all of its voxel in the patch
                        for(auto voxelIdx : voxelsInRSVoxels[adjRSVoxIdx]) {
                            if constexpr (applyRSOnInternalVoxels) {voxelIdx = parentVoxelIdToVoxelId[voxelIdx];}
                            voxelIsInAPatch[voxelIdx] = true;
                            voxelIdToCCId[voxelIdx] = CCidx;
                        }
                        sharedFifo.emplace_back(adjRSVoxIdx);
                    }
                }
            }
        }
        ccToPPI.push_back(ppiCC);
        ++CCidx;
        if(hasBeenMDEV == true) {
            seedRSVoxIndex--;
        }
    }
}

/// LPS: fill the voxel-level connected components with their points and bounding boxes; with fast SBPA, the internal voxels join the
/// connected component of their parent voxel, or are skipped with discardInternalVoxels.
/// TMC2 equivalent: none (TMC2 builds the connected components directly on points in PCCPatchSegmenter3::segmentPatches).
void PatchGeneration::connectedComponentsFilling(std::vector<ConnectedComponent>& connectedComponents, const std::vector<typeVoxelId>& pointsIdToVoxelId, const std::vector<size_t>& voxelIdToCCId, const std::vector<PPI>& voxelsPPIs, const size_t pointCount, const bool useFastSBPA, const bool useVoxelization, const bool discardInternalVoxels) {
    
    const auto& pointsGeometry = frame_->pointsGeometry;
    auto addPointToCC = [&](const size_t ccId, const size_t pointId) {
        auto& cc = connectedComponents[ccId];
        cc.points.push_back(pointId);
        cc.updateBoundingBox(pointsGeometry[pointId]);
    };    
    
    if(!useFastSBPA) {
        // No distinction between internal and external voxels //
        if(useVoxelization) {
            for(size_t pointId = 0; pointId < pointCount; pointId++) {
                addPointToCC(voxelIdToCCId[pointsIdToVoxelId[pointId]], pointId);
            }
        } else { 
            for(size_t pointId = 0; pointId < pointCount; pointId++) {
                addPointToCC(voxelIdToCCId[pointId], pointId);
            }
        }
        return;
    }
    
    const auto& voxChildIdToVoxParentId = *frame_->voxChildIdToVoxParentId;

    // An internal voxel is put in the same CC as its parent voxel //
    if(!useVoxelization) {
        // Without voxelization //
        if(!discardInternalVoxels) {
            // Internal voxels are kept //
            for(size_t pointId = 0 ; pointId < pointCount ; pointId++) {
                const size_t externalVoxelId = voxChildIdToVoxParentId[pointId];                
                if(externalVoxelId != UNDEFINED_PARENT_VOXEL_ID) {   // If a voxel has a parent, it is an internal voxel
                    addPointToCC(voxelIdToCCId[externalVoxelId], pointId);
                } else {
                    addPointToCC(voxelIdToCCId[pointId], pointId);
                }
            }             
            return;
        }
        
        // Internal voxels are discarded //
        for(size_t pointId = 0 ; pointId < pointCount ; pointId++) {
            if(voxelsPPIs[pointId] != PPI::notAssigned) {                       
                // External voxels only //
                addPointToCC(voxelIdToCCId[pointId], pointId);
            }
        }     
        return;   
    }

    // With voxelization //
    if(!discardInternalVoxels) {
        // Internal voxels are kept //
        for(size_t pointId = 0; pointId < pointCount; pointId++) {
            const size_t voxelId = pointsIdToVoxelId[pointId];
            const size_t externalVoxelId = voxChildIdToVoxParentId[voxelId];
            if(externalVoxelId == UNDEFINED_PARENT_VOXEL_ID) {
                // External voxel //
                addPointToCC(voxelIdToCCId[voxelId], pointId);
            } else {
                // Internal voxel //
                addPointToCC(voxelIdToCCId[externalVoxelId], pointId);
            }
        }
        return;
    }

    // Internal voxels are discarded //
    for(size_t pointId = 0; pointId < pointCount; pointId++) {
        const size_t voxelId = pointsIdToVoxelId[pointId];
        if(voxelsPPIs[voxelId] != PPI::notAssigned) {
            // External voxels only //
            addPointToCC(voxelIdToCCId[voxelId], pointId);
        }
    }
}

/// LPS patch segmentation (useLPS=true): voxel-level connected components, filled with their points, then recursive patch creation
/// with the NAP filter (patchCreationLPS).
/// TMC2 equivalent: none as an algorithm; replaces PCCPatchSegmenter3::segmentPatches (PCCPatchSegmenter.cpp).
template<typename keyType>
void PatchGeneration::patchSegmentationLPS(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,const std::vector<PPI>& voxelsPPIs, const std::vector<typeVoxelId>& pointsIdToVoxelId, const bool useVoxelization) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION",
                                                     "Patch segmentation of frame " + std::to_string(frame_->frameId) + "\n");

    const size_t pointCount = frame_->pointsGeometry.size();
    const size_t voxelCount = voxelsPPIs.size();
    const bool useFastSBPA = p_->useSBPA && !p_->applyRSOnInternalVoxels;
    const bool discardInternalVoxels = p_->discardInternalVoxels;

    std::vector<size_t> sharedFifo;
    sharedFifo.reserve(65536);
    std::vector<typeGeometryInput> sharedPeakPerBlock;
    sharedPeakPerBlock.reserve(16384); 
    std::vector<size_t> sharedRecycledPointsIndices;
    sharedRecycledPointsIndices.reserve(4096);

    // Connected components creation (first iteration)
    std::vector<size_t> voxelIdToCCId(voxelCount,0);
    size_t ccCount = 0;

    auto& parentVoxelIdToVoxelId = *frame->parentVoxelIdToVoxelId;


    // Fast SBPA = external PPI Attribution
        // Voxelization ON
        // Voxelization OFF
    
    // Others (normal-based, slow SBPA)
        // Voxelization ON
        // Voxelization OFF

    // Fast SBPA = external PPI Attribution
    // lf: internal voxels are put in the same patch as their parent

    std::vector<PPI> ccToPPI;
    ccToPPI.reserve(256);


    // Assign a connected component to all voxels //
    if(useFastSBPA) {
        rsVoxelBasedConnectedComponentsCreation<keyType,true>(voxelsPPIs, ccCount, voxelIdToCCId, sharedFifo, parentVoxelIdToVoxelId,ccToPPI);
    } else {
        rsVoxelBasedConnectedComponentsCreation<keyType,false>(voxelsPPIs, ccCount, voxelIdToCCId, sharedFifo, parentVoxelIdToVoxelId,ccToPPI);
    }
    
    std::vector<ConnectedComponent> connectedComponents(ccCount);
    for (size_t i = 0; i < ccCount; ++i) {
        connectedComponents[i].setPPI(ccToPPI[i]);
    }
    // Fill the connected components with their points //
    connectedComponentsFilling(connectedComponents, pointsIdToVoxelId, voxelIdToCCId, voxelsPPIs, pointCount, useFastSBPA, useVoxelization, discardInternalVoxels);

    auto& patchList = *frame_->patchList;
    patchList.reserve(ccCount);

    // Main for loop
    const size_t ppbRes = p_->peakPerBlockBlockSize; // peak per block filter block size in pixel (resolution)
    const size_t dsRes = p_->occupancyMapDSResolution;
    const size_t quantizerPatchSize = std::max(dsRes, std::max(ppbRes,p_->patchPackingBlockSize));

    for(ConnectedComponent& cc : connectedComponents) {
        switch (cc.ppi) {
            case PPI::ppi0:
                patchCreationLPS<keyType, PPI::ppi0>(patchList, cc, frame_, sharedPeakPerBlock, sharedFifo,sharedRecycledPointsIndices, quantizerPatchSize);
                break;
            case PPI::ppi1:
                patchCreationLPS<keyType, PPI::ppi1>(patchList, cc, frame_, sharedPeakPerBlock, sharedFifo,sharedRecycledPointsIndices, quantizerPatchSize);
                break;
            case PPI::ppi2:
                patchCreationLPS<keyType, PPI::ppi2>(patchList, cc, frame_, sharedPeakPerBlock, sharedFifo,sharedRecycledPointsIndices, quantizerPatchSize);
                break;
            case PPI::ppi3:
                patchCreationLPS<keyType, PPI::ppi3>(patchList, cc, frame_, sharedPeakPerBlock, sharedFifo,sharedRecycledPointsIndices, quantizerPatchSize);
                break;
            case PPI::ppi4:
                patchCreationLPS<keyType, PPI::ppi4>(patchList, cc, frame_, sharedPeakPerBlock, sharedFifo,sharedRecycledPointsIndices, quantizerPatchSize);
                break;
            case PPI::ppi5:
                patchCreationLPS<keyType, PPI::ppi5>(patchList, cc, frame_, sharedPeakPerBlock, sharedFifo,sharedRecycledPointsIndices, quantizerPatchSize);
                break;
            default:
                assert(false);
                break;
        }
    }

    if(p_->exportStatistics){
        collectLostPoints(frame_, patchList);
    }

    if (p_->exportIntermediateFiles) {
        FileExport::exportPointCloudPatchSegmentationColor(frame_);
        FileExport::exportPointCloudPatchSegmentationBorder(frame_);
        FileExport::exportPointCloudPatchSegmentationBorderBlank(frame_);
    }
}

template void PatchGeneration::patchSegmentationLPS<uint64_t>(
    const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
    const std::vector<PPI>& voxelsPPIs,
    const std::vector<typeVoxelId>& pointsIdToVoxelId,
    const bool useVoxelization
);
template void PatchGeneration::patchSegmentationLPS<uint32_t>(
    const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
    const std::vector<PPI>& voxelsPPIs,
    const std::vector<typeVoxelId>& pointsIdToVoxelId,
    const bool useVoxelization
);
template void PatchGeneration::patchSegmentationLPS<uint16_t>(
    const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
    const std::vector<PPI>& voxelsPPIs,
    const std::vector<typeVoxelId>& pointsIdToVoxelId,
    const bool useVoxelization
);