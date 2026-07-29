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

/// \file This file combine both the initial segmentation and the refine segmentation. Assign a PPI (projection plan index) to each point.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#include <robin_hood.h>
#include "utils/fileExport.hpp"
#include "utils/parameters.hpp"
#include "utils/constants.hpp"
#include "uvgutils/utils.hpp"
#include "utilsPatchGeneration.hpp"
#include "uvgutils/log.hpp"
#include "utils/types.hpp"
#include "utils/statsCollector.hpp"
#include "patchGeneration.hpp"

using namespace uvgvpcc_enc;

namespace {

  //////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
 ///////////////////////////////////////// COMMON FUNCTIONS FOR NORMAL-BASED  |  SLICE-BASED //////////////////////////////////////////
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

// TODO(lf): the number of points in the voxel is usefull only for DE-V voxel no ? So why to set the value for all voxels ?
// TODO(lf): use two flags, compute one time the flag for S or M instead of checking it like the other classification

inline void updateVoxelAttribute(VoxelAttribute& voxAttribute, const std::vector<size_t>& voxPoints,
                                               const std::vector<size_t>& pointsPPIs) {
    std::array<size_t, 6>& voxScore = voxAttribute.voxScore_;

    // Single Direct Edge Voxel : One point in the voxel //
    if (voxAttribute.voxClass_ == VoxClass::S_DIRECT_EDGE) {
        voxAttribute.voxPPI_ = pointsPPIs[voxPoints[0]];
        voxScore[voxAttribute.voxPPI_] = 1;
        return;
    }

    // No Edge Voxel or Multiple Direct Edge Voxel //
    for (const size_t& pointIndex : voxPoints) {
        ++voxScore[pointsPPIs[pointIndex]];  // histogram of the ppis inside the voxel
    }

    if (voxScore[pointsPPIs[voxPoints[0]]] == voxPoints.size()) {
        // No Edge Voxel : All points within the voxel have the same PPI //
        voxAttribute.voxClass_ = VoxClass::NO_EDGE;
        voxAttribute.voxPPI_ = pointsPPIs[voxPoints[0]];
        return;
    }

    // Multiple Direct Edge Voxel : Points within the voxel have different PPI //
    voxAttribute.voxClass_ = VoxClass::M_DIRECT_EDGE;

    // The voxel PPI is the most represented PPI among the points inside it //
    const auto& maxScore = std::max_element(voxScore.begin(), voxScore.end());
    voxAttribute.voxPPI_ = static_cast<size_t>(std::distance(voxScore.begin(), maxScore));
}

void computeExtendedScore(std::array<size_t,6>& voxExtendedScore, const std::vector<size_t>& ADJ_List,
                                        const std::vector<VoxelAttribute>& voxAttributeList) {
    std::fill(voxExtendedScore.begin(), voxExtendedScore.end(), 0);
    for (const auto& voxelIndex : ADJ_List) {
        for (size_t k = 0; k < p_->projectionPlaneCount; ++k) {
            voxExtendedScore[k] += voxAttributeList[voxelIndex].voxScore_[k];
        }
    }
}

// TODO(lf)warning : adjacent (old name) voxel contain the voxel itself!
void updateAdjacentVoxelsClass(std::vector<VoxelAttribute>& voxAttributeList, const std::array<size_t,6>& voxExtendedScore,
                                             const std::vector<size_t>& IDEV_List) {
    // Common and effective way to find the index of the maximum element in a C++ container
    const auto& maxScoreSmooth = std::max_element(voxExtendedScore.begin(), voxExtendedScore.end());
    const size_t ppiOfScoreSmooth = std::distance(voxExtendedScore.begin(), maxScoreSmooth);

    for (const auto& voxelIndex : IDEV_List) {
        VoxelAttribute& adjVoxAttribute = voxAttributeList[voxelIndex];
        if (adjVoxAttribute.voxClass_ == VoxClass::NO_EDGE && adjVoxAttribute.voxPPI_ != ppiOfScoreSmooth) {
            adjVoxAttribute.voxClass_ = VoxClass::INDIRECT_EDGE;
        }
    }
}

inline bool checkNEV(const VoxClass voxClass, const size_t voxPPI, const std::array<size_t,6>& voxExtendedScore) {
    // TODO(lf): why not to check if S_DIRECT_EDGE ?

    if (voxClass == VoxClass::M_DIRECT_EDGE) {  // TMC2 : VoxClass::S_DIRECT_EDGE or VoxClass::INDIRECT_EDGE
        return false;
    }

    // TODO(lf): instead, use bool comparison (if 0 it is false). Might be faster
    // if validNumOfScores == 1, then there are 5 (if 6 projection planes) planes with a score of 0, meaning that all adjacent voxels share
    // the same PPI.
    size_t const validNumOfScores = p_->projectionPlaneCount - std::count(voxExtendedScore.begin(), voxExtendedScore.end(), 0);
    if (validNumOfScores != 1) {
        // Adjacent voxels does not share the same PPI //
        return false;
    }

    // If voxExtendedScore[voxPPI] == 0 -> The current voxel PPI is not present among the PPIs of the neighbor voxels //

    return voxExtendedScore[voxPPI] != 0;

    // TODO(lf)verify but it seems like if true is returned, then the current voxel is a N-EV
    // TODO(lf): we can probably skip the score update and give the right classification (set edge NEV) -> NOP because we have to wait for the
    // current iteration to finnish before to update the state of all voxels why don't we call setUpdatedFlag on this one ?
}

template<typename keyType>
void voxelizationRSWithBitArray(const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& inputPointsGeometry,
                                            std::vector<bool>& occFlagArray, robin_hood::unordered_map<keyType, size_t>& voxelIdxMap,
                                            std::vector<keyType>& filledVoxels, std::vector<std::vector<size_t>>& pointListInVoxels) {
    const size_t voxelizationShift = p_->geoBitDepthShiftRS - p_->geoBitDepthShiftVoxel;  // i.e. : 2 - 1 = 1 (meaning 2x2x2 voxel dimension)
    const size_t gbdrs = p_->geoBitDepthInput - p_->geoBitDepthShiftRS;
    const size_t gbdrs2 = gbdrs * 2;        

    // TODO(lf): this is a simple heuristic from longdress (10->9->8). At least round up to the power of 2
    // (as it will already be done by the reserve function)
    const size_t estimatedVoxelCount = 3U * (inputPointsGeometry.size() >> (voxelizationShift * 3U));
    voxelIdxMap.reserve(estimatedVoxelCount);
    filledVoxels.reserve(estimatedVoxelCount);
    pointListInVoxels.reserve(estimatedVoxelCount);

    const size_t estimatedPointsPerVoxel = 4;  // TODO(lf): verify and make it dependent on the chosen geoBitDepth

    // TODO(lf): the "reserve" of the pointListInVoxels is probably inneficient. As for each vector inside the vector, we call reserve. Would
    // it be better to reserve the main vector with constant sized (already allocated) smaller vectors and then call resize(0) on each of them
    // before to add the first point ?

    size_t vox_id = 0;
    for (size_t point_idx = 0; point_idx < inputPointsGeometry.size(); ++point_idx) {
        const uvgutils::VectorN<typeGeometryInput, 3>& inputPoint = inputPointsGeometry[point_idx];

        const int vx = inputPoint[0] >> voxelizationShift;
        const int vy = inputPoint[1] >> voxelizationShift;
        const int vz = inputPoint[2] >> voxelizationShift;
        const keyType pos_1D = location1DFromCoordinates<keyType>(vx, vy, vz, gbdrs, gbdrs2);

        if (!occFlagArray[pos_1D]) {
            occFlagArray[pos_1D] = true;
            voxelIdxMap.emplace(pos_1D, vox_id++);
            filledVoxels.emplace_back(pos_1D);
            pointListInVoxels.emplace_back().reserve(estimatedPointsPerVoxel);
            pointListInVoxels.back().push_back(point_idx);
        } else {
            const size_t filled_v_idx = voxelIdxMap.at(pos_1D);
            pointListInVoxels[filled_v_idx].push_back(point_idx);
        }
    }
}
///// End of common functions

  //////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
 ///////////////////////////////////////////////////// FUNCTIONS FOR NORMAL-BASED /////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

// TODO(lf): special algorithm trajectory for S_DIRECT_EDGE_VOXEL
inline void refinePointsPPIs(std::vector<size_t>& pointsPPIs, const std::vector<uvgutils::VectorN<double, 3>>& pointsNormals,
                                           const std::vector<size_t>& pointsIndices, const double weight,
                                           const std::array<size_t,6>& voxExtendedScore) {
    std::array<double,6> weightedScoreSmooth{0};
    for (size_t k = 0; k < p_->projectionPlaneCount; ++k) {
        weightedScoreSmooth[k] = weight * static_cast<double>(voxExtendedScore[k]);
    }

    // For each point in the current voxel //
    for (const auto& pointIndex : pointsIndices) {
        const auto& normal = pointsNormals[pointIndex];
        double scoreMax = weightedScoreSmooth[0] + dotProduct(normal, p_->projectionPlaneOrientations[0]);
        size_t PPIscoreMax = 0;
        for (size_t k = 1; k < p_->projectionPlaneCount; ++k) {
            double const score = weightedScoreSmooth[k] + dotProduct(normal, p_->projectionPlaneOrientations[k]);
            if (score > scoreMax) {
                scoreMax = score;
                PPIscoreMax = k;
            }
        }
        pointsPPIs[pointIndex] = PPIscoreMax;
    }
}

// NOLINTNEXTLINE(readability-function-cognitive-complexity)
template<typename keyType>
void fillNeighborAndAdjacentLists(std::vector<keyType>& filledVoxels, std::vector<bool>& occFlagArray,
                                    robin_hood::unordered_map<keyType, size_t>& voxelIdxMap,
                                    std::vector<std::vector<size_t>>& ADJ_List, std::vector<std::vector<size_t>>& IDEV_List,
                                    std::vector<std::vector<size_t>>& pointListInVoxels, std::vector<double>& voxWeightList) {
    const typeGeometryInput gridMaxAxisValue = (1U << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) - 1;
    // TODO(lf): verify this above minus 1 is correct and that it is done everywhere it is needed
    for (size_t v_idx = 0; v_idx < filledVoxels.size(); ++v_idx) {
        const size_t cur_pos_1D = filledVoxels[v_idx];
        // find valid 3D search range centered on cur_pos_1D //
        size_t num_nn_points = 0;  // The number of points within neighboring voxels

        // Inverse of this operation : const size_t pos_1D = x + (y << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) + (z <<
        // ((p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2)); For  (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)==8, it is 00000000 00000000 00000000 00000000
        // 00000000 00000000 00000000 11111111
        const size_t bitMask = (1U << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) - 1;
        const typeGeometryInput z = cur_pos_1D >> ((p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2);
        const typeGeometryInput y = (cur_pos_1D >> (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) & bitMask;
        const typeGeometryInput x = cur_pos_1D & bitMask;

        const uvgutils::VectorN<typeGeometryInput, 3> currentPoint = {x, y, z};

        // TODO(lf): find a way to directly add cur_pos_1D and pointAdjLocation1D, and then check if it is a valid point without extracting
        // the x y and z values

        const size_t distanceSearch = p_->refineSegmentationMaxNNVoxelDistanceLUT;
        for (size_t dist = 0; dist < distanceSearch; ++dist) {  // dist is squared distance
            for (const auto& shift : adjacentPointsSearch[dist]) {
                uvgutils::VectorN<typeGeometryInput, 3> pointAdj;
                // TODO(lf): to discuss and verify : pointAdj need to be in signed type as the shift can generate negative values.
                // However, such negative values, in usigned type, will be higher than the max treshold (the max boundary of the
                // grid). By using this bit overflow, we divide by two the number of check (we don't check if the shifted point is
                // higher than 0)
                pointAdj[0] = currentPoint[0] + shift[0];
                pointAdj[1] = currentPoint[1] + shift[1];
                pointAdj[2] = currentPoint[2] + shift[2];
                // check if valid 3D coordinate (not outside the grid) //
                if (pointAdj[0] > gridMaxAxisValue || pointAdj[1] > gridMaxAxisValue || pointAdj[2] > gridMaxAxisValue) {
                    continue;
                }
                const keyType pointAdjLocation1D = pointAdj[0] + (pointAdj[1] << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) +
                                                  (pointAdj[2] << ((p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2));

                if (occFlagArray[pointAdjLocation1D]) {
                    const size_t neighbor_v_idx = voxelIdxMap.at(pointAdjLocation1D);
                    ADJ_List[v_idx].push_back(
                        neighbor_v_idx);  // TODO(lf): do a big check everywhere because here adjacent and neighbor are inverted

                    const size_t IDEV_range = 3;  // TODO(lf)justifiy thise value, and make it dependent on the geobitdepth
                    if (dist <= IDEV_range) {
                        IDEV_List[v_idx].push_back(neighbor_v_idx);
                    }
                    num_nn_points += pointListInVoxels[neighbor_v_idx].size();
                }
            }
        }
        voxWeightList[v_idx] = p_->refineSegmentationLambda / static_cast<double>(num_nn_points);  // NOLINT(clang-analyzer-core.DivideZero)
    }
}

template<typename keyType>
void computeExtendedScoreOnTheGo(std::vector<uint8_t>& hasBeenComputed, const size_t voxelIndex, std::array<size_t,6>& voxExtendedScore, const std::vector<VoxelAttribute>& voxAttributeList,
                                                           std::vector<std::vector<size_t>>& ADJ_List, const std::vector<keyType>& filledVoxels, const std::vector<bool>& occFlagArray, std::vector<std::vector<size_t>>& IDEV_List,
                                                           const size_t bitMask, const size_t gridMaxAxisValue, const robin_hood::unordered_map<keyType,size_t>& voxelIdxMap, const std::vector<std::vector<size_t>>& pointListInVoxels, 
                                                           std::vector<double>& voxWeightList) {
    if(hasBeenComputed[voxelIndex] == 1){
        computeExtendedScore(voxExtendedScore, ADJ_List[voxelIndex], voxAttributeList);
    } else {
        hasBeenComputed[voxelIndex] = 1;
    
        size_t num_nn_points = 0;
        size_t cur_pos_1D = filledVoxels[voxelIndex];
        const typeGeometryInput z = cur_pos_1D >> ((p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2);
        const typeGeometryInput y = (cur_pos_1D >> (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) & bitMask;
        const typeGeometryInput x = cur_pos_1D & bitMask;
    
        const uvgutils::VectorN<typeGeometryInput, 3> currentPoint = {x, y, z};
    
        for (size_t dist = 0; dist < p_->refineSegmentationMaxNNVoxelDistanceLUT ; ++dist) {  // dist is squared distance
            for (const auto& shift : adjacentPointsSearch[dist]) {
                uvgutils::VectorN<typeGeometryInput, 3> pointAdj;
                // TODO(lf): to discuss and verify : pointAdj need to be in signed type as the shift can generate negative values.
                // However, such negative values, in usigned type, will be higher than the max treshold (the max boundary of the
                // grid). By using this bit overflow, we divide by two the number of check (we don't check if the shifted point is
                // higher than 0)
                pointAdj[0] = currentPoint[0] + shift[0];
                pointAdj[1] = currentPoint[1] + shift[1];
                pointAdj[2] = currentPoint[2] + shift[2];
    
                // check if valid 3D coordinate (not outside the grid) //
                if (pointAdj[0] > gridMaxAxisValue || pointAdj[1] > gridMaxAxisValue || pointAdj[2] > gridMaxAxisValue) {
                    continue;
                }
    
                const size_t pointAdjLocation1D = pointAdj[0] + (pointAdj[1] << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) +
                                                    (pointAdj[2] << ((p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2));
    
                if (occFlagArray[pointAdjLocation1D]) {
                    const size_t neighbor_v_idx = voxelIdxMap.at(pointAdjLocation1D);
                    // TODO(lf): do a big check everywhere because here adjacent and neighbor are inverted
                    ADJ_List[voxelIndex].push_back(neighbor_v_idx);
    
                    // Extended score computation
                    for (size_t k = 0; k < p_->projectionPlaneCount; ++k) {
                        voxExtendedScore[k] += voxAttributeList[neighbor_v_idx].voxScore_[k];
                    }
    
                    const size_t IDEV_range = p_->refineSegmentationIDEVDist; //old:3 // TODO(lf)justifiy this value, and make it dependent on the geobitdepth
                    if (dist <= IDEV_range) {
                        IDEV_List[voxelIndex].push_back(neighbor_v_idx);
                    }
    
                    num_nn_points += pointListInVoxels[neighbor_v_idx].size();
                }
            }
        }
        voxWeightList[voxelIndex] = p_->refineSegmentationLambda / static_cast<double>(num_nn_points);
    }
}
///// End of Normal-based functions

  //////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
 ///////////////////////////////////////////////////// FUNCTIONS FOR SLICE-BASED //////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

inline void refinePointsPPIs_NewRS(std::vector<size_t>& pointsPPIs, const std::vector<size_t>& pointsPPIs_origin, const std::vector<size_t>& pointsIndices,
                                         const std::vector<bool>& normalExists,
                                         const std::array<size_t,6>& voxExtendedScore, const size_t nnPointCount){ // Spécifique au Slicing
    std::array<double,6> weightedScoreSmooth{0};
    for (size_t k = 0; k < p_->projectionPlaneCount; ++k) {
        weightedScoreSmooth[k] = p_->refineSegmentationLambda * static_cast<double>(voxExtendedScore[k]); 
    }
    // For each point in the current voxel //
    for (const auto& pointIndex : pointsIndices) {
        const auto& dotProductList = normalsDotProducts[pointsPPIs_origin[pointIndex]];
        const bool normalBool = normalExists[pointIndex];
        // Here the new calculation method
        // If normalBool = false : the right member=0
        double scoreMax2 = weightedScoreSmooth[0] + static_cast<double>(normalBool) * static_cast<double>(dotProductList[0])  *  static_cast<double>(nnPointCount);
        size_t PPIscoreMax = 0;
        for (size_t k = 1; k < p_->projectionPlaneCount; ++k) {
            const double score2 = weightedScoreSmooth[k] + static_cast<double>(normalBool) * static_cast<double>(dotProductList[k])  *  static_cast<double>(nnPointCount);
            if (score2 > scoreMax2) {
                scoreMax2 = score2;
                PPIscoreMax = k;
            }
        }
        pointsPPIs[pointIndex] = PPIscoreMax;
    }
}

// NOLINTNEXTLINE(readability-function-cognitive-complexity)
template<typename keyType>
void fillNeighborAndAdjacentLists_NewRS(std::vector<keyType>& filledVoxels, std::vector<bool>& occFlagArray,
                                                robin_hood::unordered_map<keyType, size_t>& voxelIdxMap,
                                                std::vector<std::vector<size_t>>& ADJ_List, std::vector<std::vector<size_t>>& IDEV_List,
                                                std::vector<std::vector<size_t>>& pointListInVoxels, std::vector<size_t>& nnPointCountList) { //  Spécifique au slicing
    const typeGeometryInput gridMaxAxisValue = (1U << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) - 1;
    // TODO(lf): verify this above minus 1 is correct and that it is done everywhere it is needed
    for (size_t v_idx = 0; v_idx < filledVoxels.size(); ++v_idx) {

        const size_t cur_pos_1D = filledVoxels[v_idx];
        // find valid 3D search range centered on cur_pos_1D //
        size_t num_nn_points = 0;  // The number of points within neighboring voxels

        // Inverse of this operation : const size_t pos_1D = x + (y << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) + (z <<
        // ((p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2)); For  (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)==8, it is 00000000 00000000 00000000 00000000
        // 00000000 00000000 00000000 11111111
        const size_t bitMask = (1U << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) - 1;
        const typeGeometryInput z = cur_pos_1D >> ((p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2);
        const typeGeometryInput y = (cur_pos_1D >> (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) & bitMask;
        const typeGeometryInput x = cur_pos_1D & bitMask;

        const uvgutils::VectorN<typeGeometryInput, 3> currentPoint = {x, y, z};

        // TODO(lf): find a way to directly add cur_pos_1D and pointAdjLocation1D, and then check if it is a valid point without extracting
        // the x y and z values

        const size_t distanceSearch = p_->refineSegmentationMaxNNVoxelDistanceLUT;
        for (size_t dist = 0; dist < distanceSearch; ++dist) {  // dist is squared distance
            for (const auto& shift : adjacentPointsSearch[dist]) {
                uvgutils::VectorN<typeGeometryInput, 3> pointAdj;
                // TODO(lf): to discuss and verify : pointAdj need to be in signed type as the shift can generate negative values.
                // However, such negative values, in usigned type, will be higher than the max treshold (the max boundary of the
                // grid). By using this bit overflow, we divide by two the number of check (we don't check if the shifted point is
                // higher than 0)
                pointAdj[0] = currentPoint[0] + shift[0];
                pointAdj[1] = currentPoint[1] + shift[1];
                pointAdj[2] = currentPoint[2] + shift[2];

                // check if valid 3D coordinate (not outside the grid) //
                if (pointAdj[0] > gridMaxAxisValue || pointAdj[1] > gridMaxAxisValue || pointAdj[2] > gridMaxAxisValue) {
                    continue;
                }

                const size_t pointAdjLocation1D = pointAdj[0] + (pointAdj[1] << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) +
                                                  (pointAdj[2] << ((p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2));

                if (occFlagArray[pointAdjLocation1D]) {
                    const size_t neighbor_v_idx = voxelIdxMap.at(pointAdjLocation1D);
                    ADJ_List[v_idx].push_back(
                        neighbor_v_idx);  // TODO(lf): do a big check everywhere because here adjacent and neighbor are inverted

                    // const size_t IDEV_range = p_->refineSegmentationIDEVDist;  // TODO(lf)justifiy thise value, and make it dependent on the geobitdepth
                    const size_t IDEV_range = 1;  // TODO(lf)justifiy thise value, and make it dependent on the geobitdepth
                    if (dist <= IDEV_range) {
                        IDEV_List[v_idx].push_back(neighbor_v_idx);
                    }

                    num_nn_points += pointListInVoxels[neighbor_v_idx].size();
                }
            }
        }
        nnPointCountList[v_idx] = num_nn_points;
    }
}

template<typename keyType, bool idevIsAdj>
void computeExtendedScoreOnTheGo_NewRS(std::vector<uint8_t>& hasBeenComputed, const size_t voxelIndex, std::array<size_t,6>& voxExtendedScore, const std::vector<VoxelAttribute>& voxAttributeList,
                                                           std::vector<std::vector<size_t>>& ADJ_List, const std::vector<keyType>& filledVoxels, const std::vector<bool>& occFlagArray, std::vector<std::vector<size_t>>& IDEV_List,
                                                           const size_t bitMask, const size_t gridMaxAxisValue, const robin_hood::unordered_map<keyType,size_t>& voxelIdxMap, const std::vector<std::vector<size_t>>& pointListInVoxels, 
                                                           std::vector<size_t>& nnPointCountList) {
    if(hasBeenComputed[voxelIndex] == 1){
        computeExtendedScore(voxExtendedScore, ADJ_List[voxelIndex], voxAttributeList);
    } else {
        hasBeenComputed[voxelIndex] = 1;
    
        size_t num_nn_points = 0;
        size_t cur_pos_1D = filledVoxels[voxelIndex];
        const typeGeometryInput z = cur_pos_1D >> ((p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2);
        const typeGeometryInput y = (cur_pos_1D >> (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) & bitMask;
        const typeGeometryInput x = cur_pos_1D & bitMask;
    
        const uvgutils::VectorN<typeGeometryInput, 3> currentPoint = {x, y, z};
    
        for (size_t dist = 0; dist < p_->refineSegmentationMaxNNVoxelDistanceLUT ; ++dist) {  // dist is squared distance
            for (const auto& shift : adjacentPointsSearch[dist]) {
                uvgutils::VectorN<typeGeometryInput, 3> pointAdj;
                // TODO(lf): to discuss and verify : pointAdj need to be in signed type as the shift can generate negative values.
                // However, such negative values, in usigned type, will be higher than the max treshold (the max boundary of the
                // grid). By using this bit overflow, we divide by two the number of check (we don't check if the shifted point is
                // higher than 0)
                pointAdj[0] = currentPoint[0] + shift[0];
                pointAdj[1] = currentPoint[1] + shift[1];
                pointAdj[2] = currentPoint[2] + shift[2];
    
                // check if valid 3D coordinate (not outside the grid) //
                if (pointAdj[0] > gridMaxAxisValue || pointAdj[1] > gridMaxAxisValue || pointAdj[2] > gridMaxAxisValue) {
                    continue;
                }
    
                const size_t pointAdjLocation1D = pointAdj[0] + (pointAdj[1] << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) +
                                                    (pointAdj[2] << ((p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2));
    
                if (occFlagArray[pointAdjLocation1D]) {
                    const size_t neighbor_v_idx = voxelIdxMap.at(pointAdjLocation1D);
                    // TODO(lf): do a big check everywhere because here adjacent and neighbor are inverted
                    ADJ_List[voxelIndex].push_back(neighbor_v_idx);
    
                    // Extended score computation
                    for (size_t k = 0; k < p_->projectionPlaneCount; ++k) {
                        voxExtendedScore[k] += voxAttributeList[neighbor_v_idx].voxScore_[k];
                    }
    
                    // const size_t IDEV_range = p_->slicingRefineSegmentationIDEVDist; //old:3 // TODO(lf)justifiy this value, and make it dependent on the geobitdepth
                    if constexpr (!idevIsAdj){
                        const size_t IDEV_range = p_->slicingRefineSegmentationIDEVDist; //old:3 // TODO(lf)justifiy this value, and make it dependent on the geobitdepth
                        if (dist <= IDEV_range) {
                            IDEV_List[voxelIndex].push_back(neighbor_v_idx);
                        }
                    }
                    num_nn_points += pointListInVoxels[neighbor_v_idx].size();
                }
            }
        }
        nnPointCountList[voxelIndex] = num_nn_points;
    }
}

// NOLINTNEXTLINE(readability-function-cognitive-complexity)
template<typename keyType>
void fillNeighborAndAdjacentLists_NewRS_NewPS(std::vector<keyType>& filledVoxels, std::vector<bool>& occFlagArray,
                                                robin_hood::unordered_map<keyType, size_t>& voxelIdxMap,
                                                std::vector<std::vector<size_t>>& ADJ_List, std::vector<std::vector<size_t>>& IDEV_List, std::vector<std::vector<size_t>>& ADJPSList,
                                                std::vector<std::vector<size_t>>& pointListInVoxels, std::vector<size_t>& nnPointCountList) { //  Spécifique au slicing
    const typeGeometryInput gridMaxAxisValue = (1U << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) - 1;
    // TODO(lf): verify this above minus 1 is correct and that it is done everywhere it is needed
    for (size_t v_idx = 0; v_idx < filledVoxels.size(); ++v_idx) {

        const size_t cur_pos_1D = filledVoxels[v_idx];
        // find valid 3D search range centered on cur_pos_1D //
        size_t num_nn_points = 0;  // The number of points within neighboring voxels

        // Inverse of this operation : const size_t pos_1D = x + (y << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) + (z <<
        // ((p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2)); For  (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)==8, it is 00000000 00000000 00000000 00000000
        // 00000000 00000000 00000000 11111111
        const size_t bitMask = (1U << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) - 1;
        const typeGeometryInput z = cur_pos_1D >> ((p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2);
        const typeGeometryInput y = (cur_pos_1D >> (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) & bitMask;
        const typeGeometryInput x = cur_pos_1D & bitMask;

        const uvgutils::VectorN<typeGeometryInput, 3> currentPoint = {x, y, z};

        // TODO(lf): find a way to directly add cur_pos_1D and pointAdjLocation1D, and then check if it is a valid point without extracting
        // the x y and z values

        const size_t distanceSearch = p_->refineSegmentationMaxNNVoxelDistanceLUT;
        for (size_t dist = 0; dist < distanceSearch; ++dist) {  // dist is squared distance
            for (const auto& shift : adjacentPointsSearch[dist]) {
                uvgutils::VectorN<typeGeometryInput, 3> pointAdj;
                // TODO(lf): to discuss and verify : pointAdj need to be in signed type as the shift can generate negative values.
                // However, such negative values, in usigned type, will be higher than the max treshold (the max boundary of the
                // grid). By using this bit overflow, we divide by two the number of check (we don't check if the shifted point is
                // higher than 0)
                pointAdj[0] = currentPoint[0] + shift[0];
                pointAdj[1] = currentPoint[1] + shift[1];
                pointAdj[2] = currentPoint[2] + shift[2];

                // check if valid 3D coordinate (not outside the grid) //
                if (pointAdj[0] > gridMaxAxisValue || pointAdj[1] > gridMaxAxisValue || pointAdj[2] > gridMaxAxisValue) {
                    continue;
                }

                const size_t pointAdjLocation1D = pointAdj[0] + (pointAdj[1] << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) +
                                                  (pointAdj[2] << ((p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2));

                if (occFlagArray[pointAdjLocation1D]) {
                    const size_t neighbor_v_idx = voxelIdxMap.at(pointAdjLocation1D);
                    ADJ_List[v_idx].push_back(
                        neighbor_v_idx);  // TODO(lf): do a big check everywhere because here adjacent and neighbor are inverted

                    const size_t IDEV_range = p_->refineSegmentationIDEVDist;  // TODO(lf)justifiy thise value, and make it dependent on the geobitdepth
                    if (dist <= IDEV_range) {
                        IDEV_List[v_idx].push_back(neighbor_v_idx);
                    }

                    if(dist == 0) {
                        ADJPSList[v_idx].push_back(neighbor_v_idx);
                    }

                    num_nn_points += pointListInVoxels[neighbor_v_idx].size();
                }
            }
        }
        nnPointCountList[v_idx] = num_nn_points;
    }
}


///// End of Slice-based functions

} // end anonymous namespace

// TODO(lf): check if the initial segmentation can be done inside the precomputation of the refineSegmentation
// TODO(lf): use auto& : ... everywhere instead of for loop (and try avoiding using pointCount or size())
void PatchGeneration::initialSegmentation(std::vector<size_t>& pointsPPIs,
                                       const std::vector<uvgutils::VectorN<double, 3>>& pointsNormals,
                                       const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                       const size_t& frameId) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION", "Initial segmentation of frame " + std::to_string(frameId) + "\n");
    for (size_t ptIndex = 0; ptIndex < pointsPPIs.size(); ++ptIndex) {
        const uvgutils::VectorN<double, 3>& pointNormal = pointsNormals[ptIndex];

        size_t ppi = 0;  // TODO(lf): check if we don't call too many time array element in other for loops and use temp value like here
        double bestScore = dotProduct(pointNormal, p_->projectionPlaneOrientations[0]);
        for (size_t ppIndex = 1; ppIndex < p_->projectionPlaneCount; ++ppIndex) {
            const double score = dotProduct(pointNormal, p_->projectionPlaneOrientations[ppIndex]);
            if (score > bestScore) {
                bestScore = score;
                ppi = ppIndex;
            }
        }
        pointsPPIs[ptIndex] = ppi;
    }

    if (p_->exportIntermediateFiles) {
        FileExport::exportPointCloudInitialSegmentation(frame_, pointsGeometry, pointsPPIs);
    }
}

/*
== Refine segmentation doc ==

Ref : V-PCC codec / TMC2 description -> ISO/IEC JTC 1/SC 29/WG 7 N00100

All point in the input point cloud (which can be voxelized) has a PPI (Plane Projection Index) when the refine segmentation occurs.
The point cloud is segmented by a grid. Each point inside a grid cell is associated with the center of the grid cell.
This grid-based segmentation can be seen as a voxelization or a point cloud down-scalling. A grid cell can be call a voxel.

The whole grid is composed of filled voxels and empty voxels, wether there is or not points inside.
Nearly all cells of the grid are empty.

Filled voxels are classified into three groups nammed DE-V, N-EV and IDE-V.

We call a voxel containing points which have the same PPI an Uppi-V (uniform PPI distribution). We can say that the PPI of this voxel is the
one of the points inside it. Most of the filled voxels are Uppi-V.

If an Uppi-V is only surrounded (Nearest Neighbors) by voxels that are all Uppi-V and if they all share the same PPI, then it is classified as
NE-V (No edge-voxel). Thus, a NE-V is not located at a patch border. It will not be took into consideration during the iterative process of
the refine segmentation. This leads to an important performance gain.

If an Uppi-V has a PPI which is not uniform compared to the surrounded voxels, it is denoted as IDE-V (Indirect Edge Voxel).
IDE-V voxels are located near patch border.

DE-V (Direct Edge Voxel) are voxels with PPI variations amoung their points. They can be either a single-point (S-DE) or multi-points (M-DE)
in a voxel. The former is usually isolated points, and the latter indicates the presence of a point cloud surface.

 */

// TODO(lf): in the whole refine segmentation, be consistent between talking about grid cell or voxel
// TODO(lf): use two flags, compute one time the flag for S or M instead of checking it like the other classification
// TODO(lf): the refine segmentation voxelization (voxel dim etc..) should depend on geometry bit, not on the max range
template<typename keyType>
void PatchGeneration::refineSegmentation(std::vector<size_t>& pointsPPIs,
                                      const std::vector<uvgutils::VectorN<double, 3>>& pointsNormals, 
                                      const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                      const size_t& frameId) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION", "Refine segmentation of frame " + std::to_string(frameId) + "\n");
    const size_t gbdrs = (p_->geoBitDepthInput - p_->geoBitDepthShiftRS);
    const size_t gbdrs2 = (p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2;
    const size_t gridSize = 1U << gbdrs;
    const int maxVal = gridSize - 1;
    
    // One boolean for each voxel of the grid, indicating if a voxel is filled or not //
    std::vector<bool> occFlagArray(gridSize * gridSize * gridSize, false);

    robin_hood::unordered_map<keyType, size_t> voxelIdxMap;  // location1D -> index in voxel list (filledVoxels)

    std::vector<keyType> filledVoxels;                    // list of location1D
    std::vector<std::vector<size_t>> pointListInVoxels;  // for each voxel, the list of the index of the points inside

    voxelizationRSWithBitArray<keyType>(pointsGeometry, occFlagArray, voxelIdxMap, filledVoxels, pointListInVoxels);

    const size_t voxelCount = filledVoxels.size();

    if(p_->exportStatistics){
        stats.collectData(frame_->frameId, DataId::NumberOfVoxelsRS, voxelCount);
    }

    // The 1st classification is made here (+ score computation)
    std::vector<VoxelAttribute> voxAttributeList(voxelCount, VoxelAttribute());
    for (size_t v_idx = 0; v_idx < filledVoxels.size(); ++v_idx) {
        // Iterate through all voxels to set score, classification and voxel PPI //
        // First classification : NE-V or DE-V (SDE-V or MDE-V) //
        VoxelAttribute& voxAttribute = voxAttributeList[v_idx];
        if (pointListInVoxels[v_idx].size() == 1) {
            // Single Direct Edge Voxel : One point in the voxel //
            voxAttribute.voxClass_ = VoxClass::S_DIRECT_EDGE;
        }
        updateVoxelAttribute(voxAttribute, pointListInVoxels[v_idx], pointsPPIs);
    }

    std::vector<std::vector<size_t>> ADJ_List(voxelCount);   // large    // This is voxNeighborsList // 
    std::vector<std::vector<size_t>> IDEV_List(voxelCount);  // small    // This is voxAdjacentsList //

    std::vector<double> voxWeightList(voxelCount);

    // TODO(lf): find a way to break the refine segmentation iteration before reaching the number of iteration parameter (if number of updated
    // voxel lower than something for example)

    // TODO(lf): in the for loop over all voxel, we access a lot of list to get the related voxel element. Why not TODO(lf)a structure voxel
    // with everything at the same memory location and so reduce memory call ?

    std::array<size_t, 6> voxExtendedScore{0};
    std::vector<uint8_t> hasBeenComputed(voxelCount, 0);

    const size_t bitMask = (1U << gbdrs) - 1;
    const size_t distanceSearch = p_->refineSegmentationMaxNNVoxelDistanceLUT;

    for (size_t iter = 0; iter < p_->refineSegmentationIterationCount; ++iter) {
        for (size_t voxelIndex = 0; voxelIndex < voxelCount; ++voxelIndex) {
            // TODO(lf): should we use a stack of voxel index instead of a for loop with a lot of if(true) ?
            const VoxClass& voxClass = voxAttributeList[voxelIndex].voxClass_;
            if (voxClass == VoxClass::NO_EDGE) {
                if(p_->exportStatistics){
                    stats.collectData(frame_->frameId, DataId::SkippedVoxels, iter);
                }
                continue;  // This voxel has been marked as NE-V before the current iteration //
            }
            
            voxExtendedScore.fill(0);
            computeExtendedScoreOnTheGo<keyType>(hasBeenComputed, voxelIndex, voxExtendedScore, voxAttributeList,
                                              ADJ_List, filledVoxels, occFlagArray, IDEV_List, bitMask, gridSize,
                                              voxelIdxMap, pointListInVoxels, voxWeightList);
            updateAdjacentVoxelsClass(voxAttributeList, voxExtendedScore, IDEV_List[voxelIndex]);
            if (checkNEV(voxClass, voxAttributeList[voxelIndex].voxPPI_, voxExtendedScore)) {
                continue;  // The current iteration found that this voxel is NE-V //
            }

            // The voxel is not NE-V, so it is D-EV or IDE-V and its points PPI can be refined //
            if(p_->exportStatistics){
                std::vector<size_t> previousPointsPPI = pointsPPIs;
                refinePointsPPIs(pointsPPIs,  pointsNormals, pointListInVoxels[voxelIndex], voxWeightList[voxelIndex], voxExtendedScore);
                voxAttributeList[voxelIndex].updateFlag_ = true;
                for(size_t i = 0 ; i < pointsPPIs.size() ; ++i){
                    if(previousPointsPPI[i] != pointsPPIs[i]){
                        stats.collectData(frame_->frameId, DataId::PpiChange, iter);
                    }
                }
            }
            else{
                refinePointsPPIs(pointsPPIs, pointsNormals, pointListInVoxels[voxelIndex], voxWeightList[voxelIndex], voxExtendedScore);
                voxAttributeList[voxelIndex].updateFlag_ = true;
            }
            
            if(p_->exportStatistics){
                for(size_t i = 0 ; i < pointListInVoxels[voxelIndex].size() ; ++i){
                    stats.collectData(frame_->frameId, DataId::ScoreComputations, iter);
                }
                switch (voxAttributeList[voxelIndex].voxClass_){
                    case VoxClass::NO_EDGE:       stats.collectData(frame_->frameId, DataId::NoEdge_R,       iter); break;
                    case VoxClass::INDIRECT_EDGE: stats.collectData(frame_->frameId, DataId::IndirectEdge_R, iter); break;
                    case VoxClass::S_DIRECT_EDGE: stats.collectData(frame_->frameId, DataId::SingleEdge_R,   iter); break;
                    case VoxClass::M_DIRECT_EDGE: stats.collectData(frame_->frameId, DataId::MultiEdge_R,    iter); break;
                }
            }
        }

        // Update voxel classification and scores if points PPI inside have changed during the iteration //
        for (size_t voxelIndex = 0; voxelIndex < voxelCount; ++voxelIndex) {
            // TODO(lf): it might be faster to use a stack of index instead of using a flag
            if (!voxAttributeList[voxelIndex].updateFlag_) {
                continue;
            }
            voxAttributeList[voxelIndex].updateFlag_ = false;
            std::fill(voxAttributeList[voxelIndex].voxScore_.begin(), voxAttributeList[voxelIndex].voxScore_.end(), 0);
            updateVoxelAttribute(voxAttributeList[voxelIndex], pointListInVoxels[voxelIndex], pointsPPIs);
        }

        // Compute de number of changes of classification
        if(p_->exportStatistics){
            for(auto& voxel : voxAttributeList){
                VoxClass VC = voxel.voxClass_;
                switch (VC) {
                    case VoxClass::NO_EDGE:       stats.collectData(frame_->frameId, DataId::NoEdge,       iter); break;
                    case VoxClass::INDIRECT_EDGE: stats.collectData(frame_->frameId, DataId::IndirectEdge, iter); break;
                    case VoxClass::S_DIRECT_EDGE: stats.collectData(frame_->frameId, DataId::SingleEdge,   iter); break;
                    case VoxClass::M_DIRECT_EDGE: stats.collectData(frame_->frameId, DataId::MultiEdge,    iter); break;
                }
            }
        }
    }

    if (p_->exportIntermediateFiles) {
        FileExport::exportPointCloudRefineSegmentation(frame_, pointsGeometry, pointsPPIs);
    }
}


template void PatchGeneration::refineSegmentation<uint16_t>(std::vector<size_t>& pointsPPIs,
                                      const std::vector<uvgutils::VectorN<double, 3>>& pointsNormals,
                                      const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                      const size_t& frameId);

template void PatchGeneration::refineSegmentation<uint32_t>(std::vector<size_t>& pointsPPIs,
                                      const std::vector<uvgutils::VectorN<double, 3>>& pointsNormals,
                                      const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                      const size_t& frameId);

template void PatchGeneration::refineSegmentation<uint64_t>(std::vector<size_t>& pointsPPIs,
                                      const std::vector<uvgutils::VectorN<double, 3>>& pointsNormals,
                                      const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                      const size_t& frameId); 


///////////////////////////////////////////
///// REFINE SEGMENTATION FOR SLICING /////
///////////////////////////////////////////

template<typename keyType>
void PatchGeneration::refineSegmentation_NewRS(std::vector<size_t>& pointsPPIs,
                                      const std::vector<bool>& normalExists,
                                      const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                      const size_t& frameId) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION", "Refine segmentation of frame " + std::to_string(frameId) + "\n");
    const size_t gbdrs = (p_->geoBitDepthInput - p_->geoBitDepthShiftRS);
    const size_t gbdrs2 = (p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2;
    const size_t gridSize = 1U << gbdrs;
    const int maxVal = gridSize - 1;
    
    // One boolean for each voxel of the grid, indicating if a voxel is filled or not //
    std::vector<bool> occFlagArray(gridSize * gridSize * gridSize, false);

    robin_hood::unordered_map<keyType, size_t> voxelIdxMap;  // location1D -> index in voxel list (filledVoxels)

    std::vector<keyType> filledVoxels;                    // list of location1D
    std::vector<std::vector<size_t>> pointListInVoxels;  // for each voxel, the list of the index of the points inside

    voxelizationRSWithBitArray<keyType>(pointsGeometry, occFlagArray, voxelIdxMap, filledVoxels, pointListInVoxels);

    const size_t voxelCount = filledVoxels.size();

    if(p_->exportStatistics){
        stats.collectData(frame_->frameId, DataId::NumberOfVoxelsRS, voxelCount);
    }

    // The 1st classification is made here (+ score computation)
    std::vector<VoxelAttribute> voxAttributeList(voxelCount, VoxelAttribute()); 
    for (size_t v_idx = 0; v_idx < voxelCount; ++v_idx) {
        // Iterate through all voxels to set score, classification and voxel PPI
        // First classification : NE-V or DE-V (SDE-V or MDE-V)
        VoxelAttribute& voxAttribute = voxAttributeList[v_idx];
        if (pointListInVoxels[v_idx].size() == 1) {
            // Single Direct Edge Voxel : One point in the voxel
            voxAttribute.voxClass_ = VoxClass::S_DIRECT_EDGE;
        }
        updateVoxelAttribute(voxAttribute, pointListInVoxels[v_idx], pointsPPIs);
    }

    const std::vector<size_t> pointsPPIs_O = pointsPPIs;
    std::vector<std::vector<size_t>> ADJ_List(voxelCount);   // large    // This is voxNeighborsList
    std::vector<std::vector<size_t>> IDEV_List;  // small    // This is voxAdjacentsList
    if(p_->slicingRefineSegmentationIDEVDist < p_->refineSegmentationMaxNNVoxelDistanceLUT - 1){
        //std::cout << "Reserved" << std::endl;
        IDEV_List.resize(voxelCount);
    }

    std::vector<size_t> nnPointCountList(voxelCount);

    // TODO(lf): find a way to break the refine segmentation iteration before reaching the number of iteration parameter (if number of updated
    // voxel lower than something for example)

    // TODO(lf): in the for loop over all voxel, we access a lot of list to get the related voxel element. Why not TODO(lf)a structure voxel
    // with everything at the same memory location and so reduce memory call ?

    std::array<size_t, 6> voxExtendedScore{0};
    std::vector<uint8_t> hasBeenComputed(voxelCount, 0);

    const size_t bitMask = (1U << gbdrs) - 1;
    const size_t distanceSearch = p_->refineSegmentationMaxNNVoxelDistanceLUT;

    for (size_t iter = 0; iter < p_->refineSegmentationIterationCount; ++iter) {
        for (size_t voxelIndex = 0; voxelIndex < voxelCount; ++voxelIndex) {
            // TODO(lf): should we use a stack of voxel index instead of a for loop with a lot of if(true) ?
            const VoxClass& voxClass = voxAttributeList[voxelIndex].voxClass_;
            if (voxClass == VoxClass::NO_EDGE) {
                if(p_->exportStatistics){
                    stats.collectData(frame_->frameId, DataId::SkippedVoxels, iter);
                }
                continue;  // This voxel has been marked as NE-V before the current iteration //
            }
            
            voxExtendedScore.fill(0);
            if(p_->slicingRefineSegmentationIDEVDist >= p_->refineSegmentationMaxNNVoxelDistanceLUT - 1) {
                computeExtendedScoreOnTheGo_NewRS<keyType, true>(hasBeenComputed, voxelIndex, voxExtendedScore, voxAttributeList,
                                              ADJ_List, filledVoxels, occFlagArray, IDEV_List, bitMask, gridSize,
                                              voxelIdxMap, pointListInVoxels, nnPointCountList);

                updateAdjacentVoxelsClass(voxAttributeList, voxExtendedScore, ADJ_List[voxelIndex]);
            } else {
                computeExtendedScoreOnTheGo_NewRS<keyType, false>(hasBeenComputed, voxelIndex, voxExtendedScore, voxAttributeList,
                                                  ADJ_List, filledVoxels, occFlagArray, IDEV_List, bitMask, gridSize,
                                                  voxelIdxMap, pointListInVoxels, nnPointCountList);
    
                updateAdjacentVoxelsClass(voxAttributeList, voxExtendedScore, IDEV_List[voxelIndex]);
            }
            if (checkNEV(voxClass, voxAttributeList[voxelIndex].voxPPI_, voxExtendedScore)) {
                continue;  // The current iteration found that this voxel is NE-V //
            }

            // The voxel is not NE-V, so it is D-EV or IDE-V and its points PPI can be refined //
            if(p_->exportStatistics){
                std::vector<size_t> previousPointsPPI = pointsPPIs;
                refinePointsPPIs_NewRS(pointsPPIs, pointsPPIs_O, pointListInVoxels[voxelIndex], normalExists, voxExtendedScore, nnPointCountList[voxelIndex]);
                voxAttributeList[voxelIndex].updateFlag_ = true;
                for(size_t i = 0 ; i < pointsPPIs.size() ; ++i){
                    if(previousPointsPPI[i] != pointsPPIs[i]){
                        stats.collectData(frame_->frameId, DataId::PpiChange, iter);
                    }
                }
            }
            else{
                refinePointsPPIs_NewRS(pointsPPIs, pointsPPIs_O, pointListInVoxels[voxelIndex], normalExists, voxExtendedScore, nnPointCountList[voxelIndex]);
                voxAttributeList[voxelIndex].updateFlag_ = true;
            }
            
            if(p_->exportStatistics){
                for(size_t i = 0 ; i < pointListInVoxels[voxelIndex].size() ; ++i){
                    stats.collectData(frame_->frameId, DataId::ScoreComputations, iter);
                }
                switch (voxAttributeList[voxelIndex].voxClass_){
                    case VoxClass::NO_EDGE:       stats.collectData(frame_->frameId, DataId::NoEdge_R,       iter); break;
                    case VoxClass::INDIRECT_EDGE: stats.collectData(frame_->frameId, DataId::IndirectEdge_R, iter); break;
                    case VoxClass::S_DIRECT_EDGE: stats.collectData(frame_->frameId, DataId::SingleEdge_R,   iter); break;
                    case VoxClass::M_DIRECT_EDGE: stats.collectData(frame_->frameId, DataId::MultiEdge_R,    iter); break;
                }
            }
        }

        // Update voxel classification and scores if points PPI inside have changed during the iteration //
        for (size_t voxelIndex = 0; voxelIndex < voxelCount; ++voxelIndex) {
            // TODO(lf): it might be faster to use a stack of index instead of using a flag
            if (!voxAttributeList[voxelIndex].updateFlag_) {
                continue;
            }
            voxAttributeList[voxelIndex].updateFlag_ = false;
            std::fill(voxAttributeList[voxelIndex].voxScore_.begin(), voxAttributeList[voxelIndex].voxScore_.end(), 0);
            updateVoxelAttribute(voxAttributeList[voxelIndex], pointListInVoxels[voxelIndex], pointsPPIs);
        }

        // Compute de number of changes of classification
        if(p_->exportStatistics){
            for(auto& voxel : voxAttributeList){
                VoxClass VC = voxel.voxClass_;
                switch (VC) {
                    case VoxClass::NO_EDGE:       stats.collectData(frame_->frameId, DataId::NoEdge,       iter); break;
                    case VoxClass::INDIRECT_EDGE: stats.collectData(frame_->frameId, DataId::IndirectEdge, iter); break;
                    case VoxClass::S_DIRECT_EDGE: stats.collectData(frame_->frameId, DataId::SingleEdge,   iter); break;
                    case VoxClass::M_DIRECT_EDGE: stats.collectData(frame_->frameId, DataId::MultiEdge,    iter); break;
                }
            }
        }
    }

    if (p_->exportIntermediateFiles) {
        FileExport::exportPointCloudRefineSegmentation(frame_, pointsGeometry, pointsPPIs);
    }
}

template void PatchGeneration::refineSegmentation_NewRS<uint16_t>(std::vector<size_t>& pointsPPIs,
                                      const std::vector<bool>& normalExists,
                                      const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                      const size_t& frameId);

template void PatchGeneration::refineSegmentation_NewRS<uint32_t>(std::vector<size_t>& pointsPPIs,
                                      const std::vector<bool>& normalExists,
                                      const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                      const size_t& frameId);

template void PatchGeneration::refineSegmentation_NewRS<uint64_t>(std::vector<size_t>& pointsPPIs,
                                      const std::vector<bool>& normalExists,
                                      const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                      const size_t& frameId);

template<typename keyType>
void PatchGeneration::refineSegmentation_NewRS_NewPS(std::vector<size_t>& pointsPPIs,
                                      const std::vector<bool>& normalExists,
                                      const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                      const size_t& frameId) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION", "Refine segmentation of frame " + std::to_string(frameId) + "\n");
    //std::cout << "REFINE NEW PS" << std::endl;
    const size_t gbdrs = (p_->geoBitDepthInput - p_->geoBitDepthShiftRS);
    const size_t gbdrs2 = (p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2;
    const size_t gridSize = 1U << gbdrs;
    const int maxVal = gridSize - 1;
    
    // One boolean for each voxel of the grid, indicating if a voxel is filled or not //
    std::vector<bool> occFlagArray(gridSize * gridSize * gridSize, false);

    robin_hood::unordered_map<keyType, size_t> voxelIdxMap;  // location1D -> index in voxel list (filledVoxels)

    std::vector<keyType> filledVoxels;                    // list of location1D
    //std::vector<std::vector<size_t>> pointListInVoxels;  // for each voxel, the list of the index of the points inside

    voxelizationRSWithBitArray<keyType>(pointsGeometry, occFlagArray, voxelIdxMap, filledVoxels, voxListInRSVoxels_);

    const size_t voxelCount = filledVoxels.size();

    if(p_->exportStatistics){
        stats.collectData(frame_->frameId, DataId::NumberOfVoxelsRS, voxelCount);
    }

    // The 1st classification is made here (+ score computation)
    //std::vector<VoxelAttribute> voxAttributeList(voxelCount, VoxelAttribute()); 
    RSvoxAttributeList_.resize(voxelCount, VoxelAttribute());

    for (size_t v_idx = 0; v_idx < voxelCount; ++v_idx) {
        // Iterate through all voxels to set score, classification and voxel PPI
        // First classification : NE-V or DE-V (SDE-V or MDE-V)
        VoxelAttribute& voxAttribute = RSvoxAttributeList_[v_idx];
        if (voxListInRSVoxels_[v_idx].size() == 1) {
            // Single Direct Edge Voxel : One point in the voxel
            voxAttribute.voxClass_ = VoxClass::S_DIRECT_EDGE;
        }
        updateVoxelAttribute(voxAttribute, voxListInRSVoxels_[v_idx], pointsPPIs);
    }

    const std::vector<size_t> pointsPPIs_O = pointsPPIs;
    std::vector<std::vector<size_t>> ADJ_List(voxelCount);   // large    // This is voxNeighborsList
    ADJList4PS_.resize(voxelCount);
    std::vector<std::vector<size_t>> IDEV_List(voxelCount);  // small    // This is voxAdjacentsList
    std::vector<size_t> nnPointCountList(voxelCount);

    // TODO(lf): find a way to break the refine segmentation iteration before reaching the number of iteration parameter (if number of updated
    // voxel lower than something for example)

    // TODO(lf): in the for loop over all voxel, we access a lot of list to get the related voxel element. Why not TODO(lf)a structure voxel
    // with everything at the same memory location and so reduce memory call ?

    std::array<size_t, 6> voxExtendedScore{0};
    std::vector<uint8_t> hasBeenComputed(voxelCount, 0);

    const size_t bitMask = (1U << gbdrs) - 1;
    const size_t distanceSearch = p_->refineSegmentationMaxNNVoxelDistanceLUT;

    fillNeighborAndAdjacentLists_NewRS_NewPS<keyType>(filledVoxels, occFlagArray, voxelIdxMap, ADJ_List, IDEV_List, ADJList4PS_, voxListInRSVoxels_, nnPointCountList);

    for (size_t iter = 0; iter < p_->refineSegmentationIterationCount; ++iter) {
        for (size_t voxelIndex = 0; voxelIndex < voxelCount; ++voxelIndex) {
            // TODO(lf): should we use a stack of voxel index instead of a for loop with a lot of if(true) ?
            const VoxClass& voxClass = RSvoxAttributeList_[voxelIndex].voxClass_;
            if (voxClass == VoxClass::NO_EDGE) {
                if(p_->exportStatistics){
                    stats.collectData(frame_->frameId, DataId::SkippedVoxels, iter);
                }
                continue;  // This voxel has been marked as NE-V before the current iteration //
            }
            
            voxExtendedScore.fill(0);
            computeExtendedScore(voxExtendedScore, ADJ_List[voxelIndex], RSvoxAttributeList_);
            updateAdjacentVoxelsClass(RSvoxAttributeList_, voxExtendedScore, IDEV_List[voxelIndex]);
            if (checkNEV(voxClass, RSvoxAttributeList_[voxelIndex].voxPPI_, voxExtendedScore)) {
                continue;  // The current iteration found that this voxel is NE-V //
            }

            // The voxel is not NE-V, so it is D-EV or IDE-V and its points PPI can be refined //
            if(p_->exportStatistics){
                std::vector<size_t> previousPointsPPI = pointsPPIs;
                refinePointsPPIs_NewRS(pointsPPIs, pointsPPIs_O, voxListInRSVoxels_[voxelIndex], normalExists, voxExtendedScore, nnPointCountList[voxelIndex]);
                RSvoxAttributeList_[voxelIndex].updateFlag_ = true;
                for(size_t i = 0 ; i < pointsPPIs.size() ; ++i){
                    if(previousPointsPPI[i] != pointsPPIs[i]){
                        stats.collectData(frame_->frameId, DataId::PpiChange, iter);
                    }
                }
            }
            else{
                refinePointsPPIs_NewRS(pointsPPIs, pointsPPIs_O, voxListInRSVoxels_[voxelIndex], normalExists, voxExtendedScore, nnPointCountList[voxelIndex]);
                RSvoxAttributeList_[voxelIndex].updateFlag_ = true;
            }
            
            if(p_->exportStatistics){
                for(size_t i = 0 ; i < voxListInRSVoxels_[voxelIndex].size() ; ++i){
                    stats.collectData(frame_->frameId, DataId::ScoreComputations, iter);
                }
                switch (RSvoxAttributeList_[voxelIndex].voxClass_){
                    case VoxClass::NO_EDGE:       stats.collectData(frame_->frameId, DataId::NoEdge_R,       iter); break;
                    case VoxClass::INDIRECT_EDGE: stats.collectData(frame_->frameId, DataId::IndirectEdge_R, iter); break;
                    case VoxClass::S_DIRECT_EDGE: stats.collectData(frame_->frameId, DataId::SingleEdge_R,   iter); break;
                    case VoxClass::M_DIRECT_EDGE: stats.collectData(frame_->frameId, DataId::MultiEdge_R,    iter); break;
                }
            }
        }

        // Update voxel classification and scores if points PPI inside have changed during the iteration //
        for (size_t voxelIndex = 0; voxelIndex < voxelCount; ++voxelIndex) {
            // TODO(lf): it might be faster to use a stack of index instead of using a flag
            if (!RSvoxAttributeList_[voxelIndex].updateFlag_) {
                continue;
            }
            RSvoxAttributeList_[voxelIndex].updateFlag_ = false;
            std::fill(RSvoxAttributeList_[voxelIndex].voxScore_.begin(), RSvoxAttributeList_[voxelIndex].voxScore_.end(), 0);
            updateVoxelAttribute(RSvoxAttributeList_[voxelIndex], voxListInRSVoxels_[voxelIndex], pointsPPIs);
        }

        // Compute de number of changes of classification
        if(p_->exportStatistics){
            for(auto& voxel : RSvoxAttributeList_){
                VoxClass VC = voxel.voxClass_;
                switch (VC) {
                    case VoxClass::NO_EDGE:       stats.collectData(frame_->frameId, DataId::NoEdge,       iter); break;
                    case VoxClass::INDIRECT_EDGE: stats.collectData(frame_->frameId, DataId::IndirectEdge, iter); break;
                    case VoxClass::S_DIRECT_EDGE: stats.collectData(frame_->frameId, DataId::SingleEdge,   iter); break;
                    case VoxClass::M_DIRECT_EDGE: stats.collectData(frame_->frameId, DataId::MultiEdge,    iter); break;
                }
            }
        }
    }

    if (p_->exportIntermediateFiles) {
        FileExport::exportPointCloudRefineSegmentation(frame_, pointsGeometry, pointsPPIs);
    }
}

template void PatchGeneration::refineSegmentation_NewRS_NewPS<uint16_t>(std::vector<size_t>& pointsPPIs,
                                      const std::vector<bool>& normalExists,
                                      const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                      const size_t& frameId);

template void PatchGeneration::refineSegmentation_NewRS_NewPS<uint32_t>(std::vector<size_t>& pointsPPIs,
                                      const std::vector<bool>& normalExists,
                                      const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                      const size_t& frameId);

template void PatchGeneration::refineSegmentation_NewRS_NewPS<uint64_t>(std::vector<size_t>& pointsPPIs,
                                      const std::vector<bool>& normalExists,
                                      const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                      const size_t& frameId);