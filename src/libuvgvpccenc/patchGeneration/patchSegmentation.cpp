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

template <typename keyType>
inline void pointBasedConnectedComponentCreation(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame, const size_t& seedIndex,
                                     robin_hood::unordered_map<size_t, bool>& pointIsInAPatch, ConnectedComponent& cc,
                                     robin_hood::unordered_map<keyType, size_t>& recycledPoints,
                                     const uvgutils::VectorN<typeGeometryInput, 3>& ptSeed,
                                     std::vector<size_t>& fifo) {
    cc.points.push_back(seedIndex);
    pointIsInAPatch[seedIndex] = true;
    const size_t gbd = p_->geoBitDepthInput;
    const size_t gbd2 = p_->geoBitDepthInput * 2;    
    recycledPoints.erase(location1DFromPoint<keyType>(ptSeed,gbd,gbd2));
    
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
            auto it = recycledPoints.find(adjLoc1D);
            if (it != recycledPoints.end()) {
                const size_t adjPtIndex = it->second;
                recycledPoints.erase(it);
                cc.points.push_back(adjPtIndex);
                pointIsInAPatch[adjPtIndex] = true;
                fifo.emplace_back(adjPtIndex);
            }
        }
    }
}

template <size_t Ppi>
constexpr size_t getPatchNormalAxis() {
    assert(Ppi < 6);
    if constexpr (Ppi == 0 || Ppi == 3) return 0;
    if constexpr (Ppi == 1 || Ppi == 4) return 1;
    return 2;
}

template <size_t Ppi>
constexpr size_t getPatchTangentAxis() {
    assert(Ppi < 6);
    if constexpr (Ppi == 2 || Ppi == 5) return 0;
    return 2;
}

template <size_t Ppi>
constexpr size_t getPatchBitangentAxis() {
    assert(Ppi < 6);
    if constexpr (Ppi == 1 || Ppi == 4) return 0;
    return 1;
}

template <size_t Ppi>
constexpr bool getPatchProjectionMode() {
    assert(Ppi < 6);
    if constexpr (Ppi == 0 || Ppi == 1 || Ppi == 2) return 0 ;
    return 1;
}

template <bool ProjectionMode>
inline void setInitialPatchL1(Patch& patch, const ConnectedComponent& cc, std::vector<typeGeometryInput>& peakPerBlock,
                              const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame, int& extremum_D) {
    const size_t widthInPixel = patch.widthInPixel_;
    const size_t occRes = p_->occupancyMapDSResolution;  // TODO(lf) create an associated log parameter for occupancyMapDSResolution
    const size_t ppbRes = occRes == 1 ? 2 : occRes; // peak per block filter block size in pixel (resolution)
    const size_t widthInPpBlk = widthInPixel / ppbRes; // TODO(lf): should be ppblock

    for (const size_t pointIndex : cc.points) {
        const auto& point = frame->pointsGeometry[pointIndex];
        const typeGeometryInput d = static_cast<typeGeometryInput>(point[patch.normalAxis_]);

        const size_t u = static_cast<size_t>(point[patch.tangentAxis_] - patch.posU_);
        const size_t v = static_cast<size_t>(point[patch.bitangentAxis_] - patch.posV_);
        const size_t p = v * widthInPixel + u;
        
        const size_t uPpBlk = u / ppbRes;
        const size_t vPpBlk = v / ppbRes;        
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
        patch.depthPCidxL1_[p] = pointIndex;
    }
}

// Not used anymore
template <bool ProjectionMode>
inline int getMinD(const std::vector<typeGeometryInput>& peakPerBlock) {
    const size_t minLevel = p_->minLevel;
    if constexpr (ProjectionMode) {
        auto maxIt = std::max_element(peakPerBlock.begin(), peakPerBlock.end());
        const typeGeometryInput maxVal = (maxIt != peakPerBlock.end()) ? *maxIt : 0;
        return static_cast<int>(uvgutils::roundUp(maxVal, minLevel));
    } else {
        auto minIt = std::min_element(peakPerBlock.begin(), peakPerBlock.end());
        const typeGeometryInput minVal = (minIt != peakPerBlock.end()) ? *minIt : g_infiniteDepth;
        return static_cast<int>((minVal / minLevel) * minLevel);
    }
}

template <bool ProjectionMode>
inline void setPatchL1(Patch& patch, const int& extremum_D, const std::vector<typeGeometryInput>& peakPerBlock) {
    const size_t valueOverflowCheck =
        (1U << 8U) - 1 - p_->surfaceThickness;  // lf: In TMC2, 8 corresponds to geometryNominal2dBitdepth, which probably refers to the
                                                // geometry ouput (geometry maps use uint8)
    const size_t occRes = p_->occupancyMapDSResolution;
    const size_t ppbRes = occRes == 1 ? 2 : occRes; // peak per block filter block size in pixel (resolution)
    const size_t widthInPpBlk = patch.widthInPixel_ / ppbRes;

    for (size_t v = 0; v < patch.heightInPixel_; ++v) {
        for (size_t u = 0; u < patch.widthInPixel_; ++u) {
            const size_t pos = v * patch.widthInPixel_ + u;
            const typeGeometryInput depth = patch.depthL1_[pos];
            if (depth == g_infiniteDepth) {
                continue;
            }

            // check if the current depth value is small enough to be stored in the geometry map (uint8)
            const bool overflow = ProjectionMode ? extremum_D > valueOverflowCheck + depth : depth > valueOverflowCheck + extremum_D;
            if (overflow) {
                patch.depthL1_[pos] = g_infiniteDepth;
                patch.depthPCidxL1_[pos] = g_infinitenumber;
                continue;
            }

            const size_t uPpBlk = u / ppbRes;
            const size_t vPpBlk = v / ppbRes;        
            const size_t pPpBlk = vPpBlk * widthInPpBlk + uPpBlk;

            assert(pPpBlk < peakPerBlock.size());
            const int tmp_a = std::abs(depth - peakPerBlock[pPpBlk]);

            // If there is a hole (a missing point) in a patch, and it happens that this patch is long and overlap itself, then this check
            // allows not to put the isolated point.
            if (tmp_a > p_->distanceFiltering) {
                patch.depthL1_[pos] = g_infiniteDepth;
                patch.depthPCidxL1_[pos] = g_infinitenumber;
                // The lowest (minimum depth) point at this position amoung all the points in the patch being at this position (1 or more) is
                // too far away (>32). So, all the remaining points at this position, if they exist, are higher than the lowest points, and so
                // they are also further away than 32.
                continue;
            }

            patch.patchOccupancyMap_[pos] = 1;
            if(p_->exportIntermediateFiles) {
                patch.patchOccupancyMapColor_[pos] = patch.patchIndex_;
            }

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

template <typename keyType, size_t Ppi, bool DoubleLayer>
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
        patch.depthPCidxL2_ = patch.depthPCidxL1_;  // Deep copy
    }

    const size_t gbd = p_->geoBitDepthInput;
    const size_t gbd2 = p_->geoBitDepthInput * 2;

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
            assert(patch.depthPCidxL1_[p] == pointIndex);
            resamplePointSetLocation1D.emplace(loc1D);
            continue;
        }

        assert(d > patchDL1);
        const typeGeometryInput deltaD = d - patchDL1;   
        if constexpr (!DoubleLayer) { // Single layer
            if (deltaD >= p_->surfaceThickness || p_->useLosslessPS) {
                pointIsInAPatch[pointIndex] = false;
                mapLocation1D.emplace(loc1D, pointIndex);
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
            if (p_->useLosslessPS) {
                pointIsInAPatch[pointIndex] = false;
                mapLocation1D.emplace(loc1D, pointIndex);
            }
            continue;
        }
        // [1]
        if (deltaD <= p_->surfaceThickness) { // If the point is inside the surface thickness
            assert(patch.depthL2_[p] != g_infiniteDepth);
            if (patch.depthL2_[p] != patchDL1) { // if the point is not part of the L1 [2]
                const auto overwrittenIdx = patch.depthPCidxL2_[p];
                const auto& overwrittenPt = frame->pointsGeometry[overwrittenIdx];
                const keyType overwrittenLoc1D = location1DFromPoint<keyType>(overwrittenPt,gbd,gbd2);
                resamplePointSetLocation1D.erase(overwrittenLoc1D);
                // The overwritten point is between the two layers, it is discarded.
                //        L1  L2   |       L1  L2    |       L1    L2
                //  [1]:  v   v    |  [2]: v - v *   |  [3]: v     v
                //        X - X    |       X - X X   |       X - - X
                if (p_->useLosslessPS) {
                    pointIsInAPatch[overwrittenIdx] = false;
                    mapLocation1D.emplace(overwrittenLoc1D, overwrittenIdx);
                }
            }
            patch.depthL2_[p] = d; // [3]
            patch.depthPCidxL2_[p] = pointIndex; // [3]
            resamplePointSetLocation1D.emplace(loc1D);
            patch.sizeD_ = std::max<size_t>(patch.sizeD_, static_cast<size_t>(patch.depthL2_[p]));
            continue;
        }
        if (deltaD <= p_->PSmaxAllowedDist2RawPointsDetection) {
            // If we are here: 
                // deltaD > p_->surfaceThickness = 4
                // deltaD <= p_->PSmaxAllowedDist2RawPointsDetection = 5 ==> deltaD = 5
                // So, if the point if too close to the surface thickness border, the point is discarded... 
                //      X - - X - X - - - - - - X 
                //      ^     ^   ^
                //      L1    L2| C 
                //      0 1 2 3 4 5 
            if (p_->useLosslessPS) {
                pointIsInAPatch[pointIndex] = false;
                mapLocation1D.emplace(loc1D, pointIndex);
            }
            continue;
        }

        pointIsInAPatch[pointIndex] = false;
        mapLocation1D.emplace(loc1D, pointIndex);
    }
}

template <typename keyType, size_t Ppi, bool DoubleLayer>
inline void finalizePatchLPS(const ConnectedComponent& cc, const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame, Patch& patch,
                          robin_hood::unordered_map<keyType, size_t>& recycledPoints,
                          const typeGeometryInput& extremum_D) {
    constexpr size_t normalAxis = getPatchNormalAxis<Ppi>();
    constexpr size_t tangentAxis = getPatchTangentAxis<Ppi>();
    constexpr size_t bitangentAxis = getPatchBitangentAxis<Ppi>();
    constexpr bool projectionMode = getPatchProjectionMode<Ppi>();

    size_t CC_Count = 0;
    patch.sizeD_ = 0;

    if constexpr (DoubleLayer) {
        patch.depthL2_ = patch.depthL1_;            // Deep copy
        patch.depthPCidxL2_ = patch.depthPCidxL1_;  // Deep copy
    }

    const size_t gbd = p_->geoBitDepthInput;
    const size_t gbd2 = p_->geoBitDepthInput * 2;

    for (const size_t& pointIndex : cc.points) {
        const auto& point = frame->pointsGeometry[pointIndex];
        const size_t u = static_cast<size_t>(point[tangentAxis] - patch.posU_);
        const size_t v = static_cast<size_t>(point[bitangentAxis] - patch.posV_);
        const size_t p = v * patch.widthInPixel_ + u;
        const typeGeometryInput patchDL1 = patch.depthL1_[p];
        const keyType loc1D = location1DFromPoint<keyType>(point,gbd,gbd2);

        if (patchDL1 == g_infiniteDepth) {
            // lf: this point has been filtered (tmp_a>32). It will be processed during next iteration. There is no point in L1 here as the
            // filtering process is done on block of pixels.
            recycledPoints.emplace(loc1D, pointIndex);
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
            assert(patch.depthPCidxL1_[p] == pointIndex);
            continue;
        }

        assert(d > patchDL1);
        const typeGeometryInput deltaD = d - patchDL1;      
        if constexpr (!DoubleLayer) { // Single layer
            if (deltaD >= p_->surfaceThickness || p_->useLosslessPS) {
                recycledPoints.emplace(loc1D, pointIndex);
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
            if(p_->useLosslessPS) recycledPoints.emplace(loc1D, pointIndex);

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
                const size_t overwrittendPointIndex = patch.depthPCidxL2_[p];
                const size_t overwrittendPointLoc1D = location1DFromPoint<keyType>(frame->pointsGeometry[overwrittendPointIndex],gbd,gbd2);
                recycledPoints.emplace(overwrittendPointLoc1D, overwrittendPointIndex);
            }
            patch.depthL2_[p] = d; // [3]
            patch.depthPCidxL2_[p] = pointIndex; // [3]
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
            if(p_->useLosslessPS) recycledPoints.emplace(loc1D, pointIndex);
            continue;
        }
        recycledPoints.emplace(loc1D, pointIndex);

    }
}

template <typename keyType,size_t Ppi>
inline void createPatch(Patch& patch, const ConnectedComponent& cc, const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
                        std::vector<bool>& pointIsInAPatch, robin_hood::unordered_map<keyType, size_t>& mapLocation1D,
                        robin_hood::unordered_set<keyType>& resamplePointSetLocation1D,
                        std::vector<typeGeometryInput>& sharedPeakPerBlock) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION", "Create patch for frame " + std::to_string(frame->frameId) + "\n");
    constexpr size_t normalAxis = getPatchNormalAxis<Ppi>();
    constexpr size_t tangentAxis = getPatchTangentAxis<Ppi>();
    constexpr size_t bitangentAxis = getPatchBitangentAxis<Ppi>();
    constexpr bool projectionMode = getPatchProjectionMode<Ppi>();
    
    const size_t dsRes = p_->occupancyMapDSResolution; // TODO(lf) TODO(mf) One day, the peak per block filter will not be linked to occ ds but to something else (maybe constant). Temporary fix for om ds == 1 is to set this filter block size to 2x2.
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

    patch.widthInPixel_ = uvgutils::roundUp(width + 1, quantizerPatchSize); // TODO(lf) do we need the plus 1 ?
    patch.heightInPixel_ = uvgutils::roundUp(height + 1, quantizerPatchSize);

    patch.widthInPPBlk_ = patch.widthInPixel_ / p_->patchPackingBlockSize; 
    patch.heightInPPBlk_ = patch.heightInPixel_ / p_->patchPackingBlockSize;
    
    const size_t widthPeakPerBlockBlk = patch.widthInPixel_ / ppbRes;
    const size_t heightPeakPerBlockBlk = patch.heightInPixel_ / ppbRes;
    
    const size_t patchSize = patch.widthInPixel_ * patch.heightInPixel_;
    patch.patchOccupancyMap_.assign(patchSize, 0);
    
    if(p_->exportIntermediateFiles) {
        patch.patchOccupancyMapColor_.assign(patchSize, 0);
    }
    
    patch.area_ = patchSize;    
    patch.depthL1_.assign(patchSize, g_infiniteDepth);
    patch.depthPCidxL1_.assign(patchSize, g_infinitenumber);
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

    extremum_D = patch.projectionMode_ ? static_cast<int>(uvgutils::roundUp(extremum_D, p_->minLevel)) :  static_cast<int>((extremum_D/p_->minLevel)*p_->minLevel);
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

inline void computeCCBoundingBox(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame, ConnectedComponent& cc){
    const size_t uAxis = cc.tangentAxis;    // 0, 1 or 2
    const size_t vAxis = cc.bitangentAxis;  // 0, 1 or 2

    const auto& pt = frame->pointsGeometry[cc.points[0]];

    cc.minU = pt[uAxis];
    cc.minV = pt[vAxis];
    cc.maxU = pt[uAxis];
    cc.maxV = pt[vAxis];

    for(const auto CCPointIdx : cc.points) {
        const typeGeometryInput adjU = frame->pointsGeometry[CCPointIdx][uAxis];
        const typeGeometryInput adjV = frame->pointsGeometry[CCPointIdx][vAxis];

        cc.minU = std::min(cc.minU, adjU);
        cc.minV = std::min(cc.minV, adjV);
        cc.maxU = std::max(cc.maxU, adjU);
        cc.maxV = std::max(cc.maxV, adjV);
    }
}

template <typename keyType, bool FirstIteration>
inline void createConnectedComponents(std::vector<bool>& pointIsInAPatch, std::vector<bool>& pointCanBeASeed,
                                      const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
                                      const robin_hood::unordered_set<keyType>& resamplePointSetLocation1D,
                                      const std::vector<size_t>& pointsPPIs,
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
        
        const size_t ppiCC = pointsPPIs[seedIndex]; // TODO(lf): rename into voxelsPPIs ? or voxelsPPI ?
        if(p_->discardInternalVoxels) {
            if(ppiCC == PPI_NON_ASSIGNED) {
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
        createConnectedComponent<keyType>(frame, seedIndex, pointIsInAPatch, connectedComponents.back(), mapList[ppiCC], ptSeed, sharedFifo);
    }
}

template <typename keyType>
inline void pointBasedConnectedComponentsCreation(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
                                      const size_t ppi,
                                      robin_hood::unordered_map<keyType, size_t>& recycledPoints,
                                      std::vector<ConnectedComponent>& connectedComponents) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION",
                                                     "Create connected components for frame " + std::to_string(frame->frameId) + "\n");

    std::vector<size_t> sharedFifo;
    robin_hood::unordered_map<size_t, bool> pointIsInAPatch;
    for(const auto& pt : recycledPoints) {
        pointIsInAPatch[pt.second] = false; // Tous les indexes sont initialisés à false, ils ne sont pas dans un CC
    }

    for (auto& pair : pointIsInAPatch) { // Peut-être itérer sur la map
        const size_t seedIndex = pair.first;
        if (pointIsInAPatch[seedIndex]) continue;

        const uvgutils::VectorN<typeGeometryInput, 3>& ptSeed = frame->pointsGeometry[seedIndex]; // /!\ ça ne fonctionne plus dans le sous-ensemble

        // There is no neighboring point of this seed that is in the resample. It is then a correct seed.
        connectedComponents.emplace_back(ConnectedComponent(ppi));
        pointBasedConnectedComponentCreation<keyType>(frame, seedIndex, pointIsInAPatch, connectedComponents.back(), recycledPoints, ptSeed, sharedFifo);
    }
}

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

template <typename keyType,size_t Ppi>
inline void patchCreationLPS(std::vector<Patch>& patchList, ConnectedComponent& cc, const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
                        std::vector<typeGeometryInput>& sharedPeakPerBlock,
                    const size_t& quantizerPatchSize
        
        
    ) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION", "Create patch for frame " + std::to_string(frame->frameId) + "\n");


    // adjust the parameter to the input resolution (LPSminNAPValuePerCC is tuned for Voxel 10 sequences)
    const size_t adjustedMinNAP = p_->geoBitDepthInput > 10U ? p_->LPSminNAPValuePerCC << (p_->geoBitDepthInput - 10U) : (p_->geoBitDepthInput < 10U ? p_->LPSminNAPValuePerCC >> (10U - p_->geoBitDepthInput) : p_->LPSminNAPValuePerCC); // TODO(lf): mettre un warning ou info si pas voxel 10 juste pour signaler
    
    // Early stop for very small ccs
    if (!canReachMinNAP(cc.points.size(), adjustedMinNAP)) {
        return;
    }

    computeCCBoundingBox(frame, cc);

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

    patch.widthInPixel_ = uvgutils::roundUp(width + 1, quantizerPatchSize); // TODO(lf) do we need the plus 1 ?
    patch.heightInPixel_ = uvgutils::roundUp(height + 1, quantizerPatchSize);
    patch.widthInPPBlk_ = patch.widthInPixel_ / p_->patchPackingBlockSize; 
    patch.heightInPPBlk_ = patch.heightInPixel_ / p_->patchPackingBlockSize;
    const size_t widthPeakPerBlockBlk = patch.widthInPixel_ / ppbRes;
    const size_t heightPeakPerBlockBlk = patch.heightInPixel_ / ppbRes;
    // -----------
    const size_t patchSize = patch.widthInPixel_ * patch.heightInPixel_;
    patch.patchOccupancyMap_.assign(patchSize, 0);

    if(p_->exportIntermediateFiles) {
        patch.patchOccupancyMapColor_.assign(patchSize, 0);
    }

    patch.area_ = patchSize;

    // assert(patch.widthInPPBlk_ == patch.widthInPixel_ / dsRes && patch.heightInPPBlk_ == patch.heightInPixel_ / dsRes);

    patch.depthL1_.assign(patchSize, g_infiniteDepth);
    patch.depthPCidxL1_.assign(patchSize, g_infinitenumber);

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

    extremum_D = patch.projectionMode_ ? static_cast<int>(uvgutils::roundUp(extremum_D, p_->minLevel)) :  static_cast<int>((extremum_D/p_->minLevel)*p_->minLevel);
    patch.posD_ = static_cast<size_t>(extremum_D);

    if(patch.projectionMode_) {
        setPatchL1<true>(patch, extremum_D, sharedPeakPerBlock);
    } else {
        setPatchL1<false>(patch, extremum_D, sharedPeakPerBlock);
    }
    
    robin_hood::unordered_map<keyType, size_t> recycledPoints;
    if (p_->doubleLayer) {
        finalizePatchLPS<keyType, Ppi, true>(cc, frame, patch, recycledPoints, extremum_D);
    } else {
        finalizePatchLPS<keyType, Ppi, false>(cc, frame, patch, recycledPoints, extremum_D);
    }

    // Early stop to avoid creating for very small ccs
    if (!canReachMinNAP(recycledPoints.size(), adjustedMinNAP)) {
        return;
    }

    // Create the CC of the remaining points
    std::vector<ConnectedComponent> newCCs;
    pointBasedConnectedComponentsCreation<keyType>(frame, Ppi, recycledPoints, newCCs);

    // Recursive part
    for(ConnectedComponent& cc_rec : newCCs) { // for CC recursive
        patchCreationLPS<keyType, Ppi>(patchList, cc_rec, frame, sharedPeakPerBlock,quantizerPatchSize);
    }
}

void collectLostPoints(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame, const std::vector<uvgvpcc_enc::Patch>& patchList) {
    size_t numberOfLostPointPS = 0;
    std::vector<uvgutils::VectorN<uint8_t, 3>> attributes(frame->pointsGeometry.size());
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
                const size_t ptIndexL1 = patch.depthPCidxL1_[pos];
                attributes[ptIndexL1] = color;
                pointColored[ptIndexL1] = true;

                if (!p_->doubleLayer) continue;
                const size_t ptIndexL2 = patch.depthPCidxL2_[pos];
                if (ptIndexL1 == ptIndexL2) continue;
                attributes[ptIndexL2] = color;
                pointColored[ptIndexL2] = true;
            }
        }
    }
    for (int i = 0; i < frame->pointsGeometry.size(); ++i) {
        if (pointColored[i]) continue;
        // Points that are not within a patch are colored in red
        numberOfLostPointPS++;
    }
}


}  // Anonymous namespace

template<typename keyType>
void PatchGeneration::patchSegmentation(const std::vector<size_t>& pointsPPIs) {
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
            if (pointsPPIs[ptIndex] == PPI_NON_ASSIGNED) {
                continue;
            }
        } else {
            assert(pointsPPIs[ptIndex] < 6);
        }
        mapList[pointsPPIs[ptIndex]].emplace(pointLocation1D, ptIndex);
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
                case 0:
                    createPatch<keyType,0>(patch, cc, frame_, pointIsInAPatch, mapList[0], resamplePointSetLocation1D, sharedPeakPerBlock);
                    break;
                case 1:
                    createPatch<keyType,1>(patch, cc, frame_, pointIsInAPatch, mapList[1], resamplePointSetLocation1D, sharedPeakPerBlock);
                    break;
                case 2:
                    createPatch<keyType,2>(patch, cc, frame_, pointIsInAPatch, mapList[2], resamplePointSetLocation1D, sharedPeakPerBlock);
                    break;
                case 3:
                    createPatch<keyType,3>(patch, cc, frame_, pointIsInAPatch, mapList[3], resamplePointSetLocation1D, sharedPeakPerBlock);
                    break;
                case 4:
                    createPatch<keyType,4>(patch, cc, frame_, pointIsInAPatch, mapList[4], resamplePointSetLocation1D, sharedPeakPerBlock);
                    break;
                case 5:
                    createPatch<keyType,5>(patch, cc, frame_, pointIsInAPatch, mapList[5], resamplePointSetLocation1D, sharedPeakPerBlock);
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
                    const size_t ptIndexL1 = patch.depthPCidxL1_[pos];
                    attributes[ptIndexL1] = color;
                    pointColored[ptIndexL1] = true;

                    if (!p_->doubleLayer) continue;
                    const size_t ptIndexL2 = patch.depthPCidxL2_[pos];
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
    const std::vector<size_t>&
);


template void PatchGeneration::patchSegmentation<uint32_t>(
    const std::vector<size_t>&
);

template void PatchGeneration::patchSegmentation<uint16_t>(
    const std::vector<size_t>&
);


// TODO(mf): add a filter (proxi) qui ne regarde pas le vrai nombre de point afin de discard les CC n'ayant que très peu de voxels dans eux.

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////// NEW PATCH SEGMENTATION ////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

template <typename keyType, bool isFastPresetSBPA> // TODO(lf) rename to use applyRSOnInternalVoxels instead
inline void PatchGeneration::rsVoxelBasedConnectedComponentsCreation(const std::vector<size_t>& voxelsPPIs,
                                      size_t& CCidx, // serve as CCCount at the end of this function
                                      std::vector<size_t>& voxelIdToCCId,
                                      std::vector<size_t>& sharedFifo,
                                      const std::vector<size_t>& parentVoxelIndexInPG
                                      ) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION",
                                                     "Create connected components for frame " + std::to_string(frame_->frameId) + "\n");

    std::vector<bool> voxelIsInAPatch(voxelsPPIs.size(), false);
    auto& RSvoxAttributeList = *frame_->RSvoxAttributeList;
    std::vector<bool> voxRSIsInAPatch(RSvoxAttributeList.size(), false);

    size_t ppiCC = PPI_NON_ASSIGNED;
    auto& voxListInRSVoxels = *frame_->voxListInRSVoxels;


    // For loop on the big voxels of Refine Segmentation
    for(size_t seedRSVoxIndex = 0 ; seedRSVoxIndex < RSvoxAttributeList.size() ; seedRSVoxIndex++){
        bool hasBeenMDEV = false;
        // If the big RS voxel is in a patch, we continue
        if(voxRSIsInAPatch[seedRSVoxIndex] == true) continue;
        // Defaut value for patch detection
        ppiCC = PPI_NON_ASSIGNED;
        // If the RS voxel is not uniform
        if(RSvoxAttributeList[seedRSVoxIndex].voxClass_ == VoxClass::M_DIRECT_EDGE) {
            // Find a voxel inside that is not in a patch
            bool voxFound = false;
            for(size_t vox_idx : voxListInRSVoxels[seedRSVoxIndex]) {
                if constexpr (isFastPresetSBPA) {vox_idx = parentVoxelIndexInPG[vox_idx];}
                // If such a voxel is found, its PPI defines the CCppi
                if(voxelIsInAPatch[vox_idx] == false && voxFound == false) {
                    ppiCC = voxelsPPIs[vox_idx];
                    // std::cout << "LF LOG " << ppiCC << std::endl;
                    voxelIsInAPatch[vox_idx] = true;
                    voxelIdToCCId[vox_idx] = CCidx;
                    voxFound = true;
                    hasBeenMDEV = true;
                }
                if(voxFound == true) {
                    if(voxelIsInAPatch[vox_idx] == false && voxelsPPIs[vox_idx] == ppiCC){
                        voxelIsInAPatch[vox_idx] = true;
                        voxelIdToCCId[vox_idx] = CCidx;
                    }
                }
            }
            // If such a voxel is not found, in this case, the RS voxel is already in a patch (all of its voxels are in a patch)
            if(voxFound == false) {
                voxRSIsInAPatch[seedRSVoxIndex] = true;
                continue;
            }
        // The RS voxel is uniform (NE-V, IDE-V or SDE-V): the voxels share the same PPI
        } else {
            // the CCppi is the one of the voxel
            ppiCC = RSvoxAttributeList[seedRSVoxIndex].voxPPI_;
            // For the voxels inside the RS voxel
            for(auto vox_idx : voxListInRSVoxels[seedRSVoxIndex]) {
                if constexpr (isFastPresetSBPA) {vox_idx = parentVoxelIndexInPG[vox_idx];}
                // the voxel is in a patch
                voxelIsInAPatch[vox_idx] = true;
                // Attribution to the CC
                voxelIdToCCId[vox_idx] = CCidx;
            }
            voxRSIsInAPatch[seedRSVoxIndex] = true;
        }
        sharedFifo.clear();
        sharedFifo.emplace_back(seedRSVoxIndex);
        size_t fifo_idx = 0;
        // While we find new neighbors
        while(fifo_idx < sharedFifo.size()) {
            const size_t idx = sharedFifo[fifo_idx++];
            // For loop on the neighbors of the current RS voxel
            for(size_t adjRSVoxidx : (*frame_->ADJList4PS)[idx]) {
                // If the neighboring RS voxel is alreado in a patch, continue
                if(voxRSIsInAPatch[adjRSVoxidx] == true) continue;
                // If the neighboring RS voxel is MDE-V
                if(RSvoxAttributeList[adjRSVoxidx].voxClass_ == VoxClass::M_DIRECT_EDGE) {
                    bool hasAVoxPPI = false;
                    // For all voxels in the RS voxel
                    for(auto vox_idx : voxListInRSVoxels[adjRSVoxidx]) {
                        if constexpr (isFastPresetSBPA) {vox_idx = parentVoxelIndexInPG[vox_idx];}
                        // If the voxel's PPI is the same as the CCppi
                        if(voxelsPPIs[vox_idx] == ppiCC && voxelIsInAPatch[vox_idx] == false) {
                            // We put the voxel in the CC
                            voxelIsInAPatch[vox_idx] = true;
                            voxelIdToCCId[vox_idx] = CCidx;
                            hasAVoxPPI = true;
                        }
                    }
                    if(hasAVoxPPI == true) {
                        sharedFifo.emplace_back(adjRSVoxidx);
                    }
                // If the neighboring RS voxel is uniform (NE-V, IDE-V or SDE-V)    
                } else {
                    // If the RS voxel's PPI is the same as the CCppi
                    if(RSvoxAttributeList[adjRSVoxidx].voxPPI_ == ppiCC) {
                        // The RS voxel is considered in a patch
                        voxRSIsInAPatch[adjRSVoxidx] = true;
                        // We put all of its voxel in the patch
                        for(auto vox_idx : voxListInRSVoxels[adjRSVoxidx]) {
                            if constexpr (isFastPresetSBPA) {vox_idx = parentVoxelIndexInPG[vox_idx];}
                            voxelIsInAPatch[vox_idx] = true;
                            voxelIdToCCId[vox_idx] = CCidx;
                        }
                        sharedFifo.emplace_back(adjRSVoxidx);
                    }
                }
            }
        }
        ++CCidx;
        if(hasBeenMDEV == true) {
            seedRSVoxIndex--;
        }
    }
}

void PatchGeneration::connectedComponentsFilling(std::vector<ConnectedComponent>& connectedComponents, const std::vector<size_t>& pointsIdToVoxelId, const std::vector<size_t>& voxelIdToCCId, const std::vector<size_t>& voxelPPIs, const size_t pointCount, const bool useFastSBPA, const bool useVoxelization, const bool discardInternalVoxels) {
    if(!useFastSBPA) {
        // No distinction between internal and external voxels //
        if(useVoxelization) {
            for(size_t pointId = 0; pointId < pointCount; pointId++) {
                connectedComponents[voxelIdToCCId[pointsIdToVoxelId[pointId]]].points.push_back(pointId);
            }
        } else { 
            for(size_t pointId = 0; pointId < pointCount; pointId++) {
                connectedComponents[voxelIdToCCId[pointId]].points.push_back(pointId);
            }
        }
        return;
    }
    
    const auto& voxChildIdToVoxParentId = *frame_->voxChildIdToVoxParentId;

    // An internal voxel is put in the same CC as its parent voxel //
    if(!useVoxelization) {
        // Without voxelization //
        if(!discardInternalVoxels) {
            // Internal voxels (points) are kept //
            for(size_t pointId = 0 ; pointId < pointCount ; pointId++) {
                const size_t externalVoxelId = voxChildIdToVoxParentId[pointId];                
                if(externalVoxelId != UNDEFINED_PARENT_VOXEL_ID) {   // If a voxel (point) has a parent, it is an internal voxel (point)
                    connectedComponents[voxelIdToCCId[externalVoxelId]].points.push_back(pointId);
                } else {
                    connectedComponents[voxelIdToCCId[pointId]].points.push_back(pointId);
                }
            }             
            return;
        }
        
        // Internal voxels are discarded (points) //
        for(size_t pointId = 0 ; pointId < pointCount ; pointId++) {
            if(voxelPPIs[pointId] != PPI_NON_ASSIGNED) {                       
                // External voxels only //
                connectedComponents[voxelIdToCCId[pointId]].points.push_back(pointId);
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
                connectedComponents[voxelIdToCCId[voxelId]].points.push_back(pointId);
            } else {
                // Internal voxel //
                connectedComponents[voxelIdToCCId[externalVoxelId]].points.push_back(pointId);
            }
        }
        return;
    }

    // Internal voxels are discarded //
    for(size_t pointId = 0; pointId < pointCount; pointId++) {
        const size_t voxelId = pointsIdToVoxelId[pointId];
        if(voxelPPIs[voxelId] != PPI_NON_ASSIGNED) {
            // External voxels only //
            connectedComponents[voxelIdToCCId[voxelId]].points.push_back(pointId);
        }
    }
}

template<typename keyType>
void PatchGeneration::patchSegmentationLPS(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,const std::vector<size_t>& voxelsPPIs, const std::vector<size_t>& pointsIdToVoxelId, const bool useVoxelization) {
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
    

    // Connected components creation (first iteration)
    std::vector<size_t> voxelIdToCCId(voxelCount,0);
    size_t ccCount = 0;

    auto& parentPointsIndexInPG = *frame->parentPointsIndexInPG;


    // Fast SBPA = external PPI Attribution
        // Voxelization ON
        // Voxelization OFF
    
    // Others (normal-based, slow SBPA)
        // Voxelization ON
        // Voxelization OFF

    // Fast SBPA = external PPI Attribution
    // lf: internal points are put in the same patch are their parent

    
    // Assign a connected component to all voxels //
    if(useFastSBPA) {
        rsVoxelBasedConnectedComponentsCreation<keyType,true>(voxelsPPIs, ccCount, voxelIdToCCId, sharedFifo, parentPointsIndexInPG);
    } else {
        rsVoxelBasedConnectedComponentsCreation<keyType,false>(voxelsPPIs, ccCount, voxelIdToCCId, sharedFifo, parentPointsIndexInPG);
    }
    
    std::vector<ConnectedComponent> connectedComponents(ccCount);
    // Fill the connected components with their points //
    connectedComponentsFilling(connectedComponents, pointsIdToVoxelId, voxelIdToCCId, voxelsPPIs, pointCount, useFastSBPA, useVoxelization, discardInternalVoxels);

    auto& patchList = *frame_->patchList;
    patchList.reserve(ccCount);

    // Main for loop
    const size_t ppbRes = p_->peakPerBlockBlockSize; // peak per block filter block size in pixel (resolution)
    const size_t dsRes = p_->occupancyMapDSResolution;
    const size_t quantizerPatchSize = std::max(dsRes, std::max(ppbRes,p_->patchPackingBlockSize));

    for(ConnectedComponent& cc : connectedComponents) {
        
        const size_t ppiCC = useVoxelization
            ? voxelsPPIs[pointsIdToVoxelId[cc.points[0]]]
            : voxelsPPIs[cc.points[0]];

        cc.setPPI(ppiCC);
        switch (ppiCC) {
            case 0:
                patchCreationLPS<keyType,0>(patchList, cc, frame_, sharedPeakPerBlock,quantizerPatchSize);
                break;
            case 1:
                patchCreationLPS<keyType,1>(patchList, cc, frame_, sharedPeakPerBlock,quantizerPatchSize);
                break;
            case 2:
                patchCreationLPS<keyType,2>(patchList, cc, frame_, sharedPeakPerBlock,quantizerPatchSize);
                break;
            case 3:
                patchCreationLPS<keyType,3>(patchList, cc, frame_, sharedPeakPerBlock,quantizerPatchSize);
                break;
            case 4:
                patchCreationLPS<keyType,4>(patchList, cc, frame_, sharedPeakPerBlock,quantizerPatchSize);
                break;
            case 5:
                patchCreationLPS<keyType,5>(patchList, cc, frame_, sharedPeakPerBlock,quantizerPatchSize);
                break;
            default:
                assert(false);
                break;
        }
    }

    if(p_->exportStatistics){ // Only temporary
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
    const std::vector<size_t>& voxelsPPIs,
    const std::vector<size_t>& pointsIdToVoxelId,
    const bool useVoxelization
);
template void PatchGeneration::patchSegmentationLPS<uint32_t>(
    const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
    const std::vector<size_t>& voxelsPPIs,
    const std::vector<size_t>& pointsIdToVoxelId,
    const bool useVoxelization
);
template void PatchGeneration::patchSegmentationLPS<uint16_t>(
    const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
    const std::vector<size_t>& voxelsPPIs,
    const std::vector<size_t>& pointsIdToVoxelId,
    const bool useVoxelization
);