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

#include <robin_hood.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "patchGeneration.hpp"
#include "utils/constants.hpp"
#include "utils/fileExport.hpp"
#include "utils/parameters.hpp"
#include "utils/statsCollector.hpp"
#include "utils/types.hpp"
#include "utilsPatchGeneration.hpp"
#include "uvgutils/log.hpp"
#include "uvgutils/utils.hpp"

using namespace uvgvpcc_enc;

namespace {
// End-offsets for squared distances 0..8 in adjacentPointsSearchFlat (size 122)
constexpr std::array<size_t, 10> rsDistanceFlatBounds = {0, 6, 18, 26, 32, 56, 80, 80, 92, 122};
inline void updateVoxelAttribute(VoxelAttribute& voxAttribute, const std::span<const uint32_t> voxPoints,
                                 const std::vector<size_t>& pointsPPIs) {
    std::array<size_t, 6>& voxScore = voxAttribute.voxScore_;
    // Single Direct Edge Voxel : One point in the voxel //
    if (voxAttribute.voxClass_ == VoxClass::S_DIRECT_EDGE) {
        voxAttribute.voxPPI_ = pointsPPIs[voxPoints[0]];
        voxScore[voxAttribute.voxPPI_] = 1;
        return;
    }
    // No Edge Voxel or Multiple Direct Edge Voxel //
    for (const uint32_t pointIndex : voxPoints) {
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
inline void computeExtendedScore(std::array<size_t, 6>& voxExtendedScore, const std::span<const uint32_t> adjList,
                                 const std::vector<VoxelAttribute>& voxAttributeList) {
    voxExtendedScore.fill(0);
    for (const uint32_t voxelIndex : adjList) {
        const auto& score = voxAttributeList[voxelIndex].voxScore_;
        for (size_t k = 0; k < 6; ++k) {
            voxExtendedScore[k] += score[k];
        }
    }
}
inline void updateAdjacentVoxelsClass(std::vector<VoxelAttribute>& voxAttributeList, const std::array<size_t, 6>& voxExtendedScore,
                                      const std::span<const uint32_t> idevList) {
    const auto& maxScoreSmooth = std::max_element(voxExtendedScore.begin(), voxExtendedScore.end());
    const size_t ppiOfScoreSmooth = static_cast<size_t>(std::distance(voxExtendedScore.begin(), maxScoreSmooth));
    for (const uint32_t voxelIndex : idevList) {
        VoxelAttribute& adjVoxAttribute = voxAttributeList[voxelIndex];
        if (adjVoxAttribute.voxClass_ == VoxClass::NO_EDGE && adjVoxAttribute.voxPPI_ != ppiOfScoreSmooth) {
            adjVoxAttribute.voxClass_ = VoxClass::INDIRECT_EDGE;
        }
    }
}
inline bool checkNEV(const VoxClass voxClass, const size_t voxPPI, const std::array<size_t, 6>& voxExtendedScore) {
    if (voxClass == VoxClass::M_DIRECT_EDGE) {
        return false;
    }
    const size_t validNumOfScores = p_->projectionPlaneCount - std::count(voxExtendedScore.begin(), voxExtendedScore.end(), 0);
    if (validNumOfScores != 1) {
        return false;
    }
    return voxExtendedScore[voxPPI] != 0;
}
template <typename keyType>
void voxelizationRSWithBitArray(const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& inputPointsGeometry,
                                std::vector<bool>& occFlagArray, robin_hood::unordered_flat_map<keyType, uint32_t>& voxelIdxMap,
                                std::vector<keyType>& filledVoxels, FlatCSR& voxListInRSVoxels) {
    const size_t voxelizationShift = p_->geoBitDepthShiftRS - p_->geoBitDepthShiftVoxel;
    const size_t gbdrs = p_->geoBitDepthInput - p_->geoBitDepthShiftRS;
    const size_t gbdrs2 = gbdrs * 2;
    const size_t numPoints = inputPointsGeometry.size();
    const size_t estimatedVoxelCount = std::min(numPoints, std::max<size_t>(1024U, 3U * (numPoints >> (voxelizationShift * 3U))));
    voxelIdxMap.reserve(estimatedVoxelCount);
    filledVoxels.reserve(estimatedVoxelCount);
    // Pass 1: Identify unique RS voxels in exact first-appearance order and count points per RS voxel.
    std::vector<uint32_t> pointToRSVoxel(numPoints);
    std::vector<uint32_t> voxelPointCounts;
    voxelPointCounts.reserve(estimatedVoxelCount);
    uint32_t vox_id = 0;
    keyType lastPos1D = std::numeric_limits<keyType>::max();
    uint32_t lastVoxId = 0;
    for (size_t point_idx = 0; point_idx < numPoints; ++point_idx) {
        const uvgutils::VectorN<typeGeometryInput, 3>& inputPoint = inputPointsGeometry[point_idx];
        const int vx = inputPoint[0] >> voxelizationShift;
        const int vy = inputPoint[1] >> voxelizationShift;
        const int vz = inputPoint[2] >> voxelizationShift;
        const keyType pos_1D = location1DFromCoordinates<keyType>(vx, vy, vz, gbdrs, gbdrs2);
        if (pos_1D == lastPos1D) {
            pointToRSVoxel[point_idx] = lastVoxId;
            ++voxelPointCounts[lastVoxId];
            continue;
        }
        if (!occFlagArray[pos_1D]) {
            occFlagArray[pos_1D] = true;
            voxelIdxMap.emplace(pos_1D, vox_id);
            filledVoxels.emplace_back(pos_1D);
            voxelPointCounts.push_back(1U);
            pointToRSVoxel[point_idx] = vox_id;
            lastPos1D = pos_1D;
            lastVoxId = vox_id;
            ++vox_id;
        } else {
            const uint32_t filled_v_idx = voxelIdxMap.at(pos_1D);
            pointToRSVoxel[point_idx] = filled_v_idx;
            ++voxelPointCounts[filled_v_idx];
            lastPos1D = pos_1D;
            lastVoxId = filled_v_idx;
        }
    }
    // Pass 2: Build CSR offsets and populate flat point indices in exact order.
    const size_t voxelCount = filledVoxels.size();
    voxListInRSVoxels.offsets.resize(voxelCount + 1);
    voxListInRSVoxels.data.resize(numPoints);
    uint32_t runningOffset = 0;
    for (size_t v = 0; v < voxelCount; ++v) {
        voxListInRSVoxels.offsets[v] = runningOffset;
        const uint32_t count = voxelPointCounts[v];
        voxelPointCounts[v] = runningOffset;  // Reuse voxelPointCounts as write cursor
        runningOffset += count;
    }
    voxListInRSVoxels.offsets[voxelCount] = runningOffset;
    for (uint32_t point_idx = 0; point_idx < static_cast<uint32_t>(numPoints); ++point_idx) {
        const uint32_t v = pointToRSVoxel[point_idx];
        voxListInRSVoxels.data[voxelPointCounts[v]++] = point_idx;
    }
}
inline void refinePointsPPIs(std::vector<size_t>& pointsPPIs, const std::vector<uvgutils::VectorN<double, 3>>& pointsNormals,
                             const std::span<const uint32_t> pointsIndices, const double weight,
                             const std::array<size_t, 6>& voxExtendedScore) {
    std::array<double, 6> weightedScoreSmooth{0};
    for (size_t k = 0; k < p_->projectionPlaneCount; ++k) {
        weightedScoreSmooth[k] = weight * static_cast<double>(voxExtendedScore[k]);
    }
    for (const uint32_t pointIndex : pointsIndices) {
        const auto& normal = pointsNormals[pointIndex];
        double scoreMax = weightedScoreSmooth[0] + dotProduct(normal, p_->projectionPlaneOrientations[0]);
        size_t PPIscoreMax = 0;
        for (size_t k = 1; k < p_->projectionPlaneCount; ++k) {
            const double score = weightedScoreSmooth[k] + dotProduct(normal, p_->projectionPlaneOrientations[k]);
            if (score > scoreMax) {
                scoreMax = score;
                PPIscoreMax = k;
            }
        }
        pointsPPIs[pointIndex] = PPIscoreMax;
    }
}
inline void refinePointsPPIs_SBPA(std::vector<size_t>& pointsPPIs, const std::vector<size_t>& pointsPPIs_origin,
                                  const std::span<const uint32_t> pointsIndices, const std::vector<bool>& normalExists,
                                  const std::array<size_t, 6>& voxExtendedScore, const size_t nnPointCount) {
    std::array<double, 6> weightedScoreSmooth{0};
    for (size_t k = 0; k < p_->projectionPlaneCount; ++k) {
        weightedScoreSmooth[k] = p_->SBPARSLambda * static_cast<double>(voxExtendedScore[k]);
    }
    const double nnCountD = static_cast<double>(nnPointCount);
    for (const uint32_t pointIndex : pointsIndices) {
        const auto& dotProductList = normalsDotProducts[pointsPPIs_origin[pointIndex]];
        const double normalWeight = normalExists[pointIndex] ? nnCountD : 0.0;
        double scoreMax2 = weightedScoreSmooth[0] + normalWeight * static_cast<double>(dotProductList[0]);
        size_t PPIscoreMax = 0;
        for (size_t k = 1; k < p_->projectionPlaneCount; ++k) {
            const double score2 = weightedScoreSmooth[k] + normalWeight * static_cast<double>(dotProductList[k]);
            if (score2 > scoreMax2) {
                scoreMax2 = score2;
                PPIscoreMax = k;
            }
        }
        pointsPPIs[pointIndex] = PPIscoreMax;
    }
}
// Unified neighbor and adjacency list builder for both Normal-Based and SBPA Refine Segmentation.
// Builds a single flat neighbor buffer with prefix counts for ADJ_List, IDEV_List, and optionally ADJList4PS.
template <typename keyType, bool isSBPA>
void buildRSNeighborLists(const std::vector<keyType>& filledVoxels, const std::vector<bool>& occFlagArray,
                          const robin_hood::unordered_flat_map<keyType, uint32_t>& voxelIdxMap, std::vector<uint32_t>& flatNeighbors,
                          std::vector<RSVoxelNeighborSpan>& neighborSpans, FlatCSR& ADJList4PS, const FlatCSR& voxListInRSVoxels,
                          std::vector<double>* voxWeightList, std::vector<size_t>* nnPointCountList) {
    const size_t gbdrs = p_->geoBitDepthInput - p_->geoBitDepthShiftRS;
    const size_t gbdrs2 = gbdrs * 2;
    const typeGeometryInput gridMaxAxisValue = static_cast<typeGeometryInput>((1U << gbdrs) - 1U);
    const size_t bitMask = (1U << gbdrs) - 1U;
    const size_t distanceSearch = p_->SBPARSMaxNNVoxelDistanceLUT;
    const size_t idevRange = p_->SBPARSIDEVDist;
    const bool useLPS = p_->useLPS;
    const size_t psRange = useLPS ? p_->LPSRSVoxelDistancePropagation : 0U;
    const size_t maxDist = std::max({distanceSearch, idevRange, psRange});
    // Precompute 1D coordinate offsets for all 122 shifts to fast-path interior voxels
    std::array<ptrdiff_t, 122> shift1DOffsets{};
    for (size_t s = 0; s < 122; ++s) {
        const auto& sh = adjacentPointsSearchFlat[s];
        shift1DOffsets[s] =
            static_cast<ptrdiff_t>(sh[0]) + (static_cast<ptrdiff_t>(sh[1]) << gbdrs) + (static_cast<ptrdiff_t>(sh[2]) << gbdrs2);
    }
    const size_t voxelCount = filledVoxels.size();
    neighborSpans.resize(voxelCount);
    // Estimate average neighbors per RS voxel to allocate flatNeighbors in a single call
    const size_t maxShiftsChecked = rsDistanceFlatBounds[maxDist + 1];
    const size_t estNeighborsPerVoxel = std::min<size_t>(maxShiftsChecked, std::max<size_t>(8U, maxShiftsChecked / 2U));
    flatNeighbors.clear();
    flatNeighbors.reserve(voxelCount * estNeighborsPerVoxel);
    if (useLPS) {
        ADJList4PS.offsets.resize(voxelCount + 1);
        ADJList4PS.data.clear();
        const size_t maxPSShifts = rsDistanceFlatBounds[psRange + 1];
        ADJList4PS.data.reserve(voxelCount * std::min<size_t>(maxPSShifts, std::max<size_t>(6U, maxPSShifts / 2U)));
    }
    constexpr typeGeometryInput margin = 3;
    const typeGeometryInput safeMax = (gridMaxAxisValue >= margin) ? (gridMaxAxisValue - margin) : 0;
    for (size_t v_idx = 0; v_idx < voxelCount; ++v_idx) {
        const size_t cur_pos_1D = filledVoxels[v_idx];
        const typeGeometryInput z = static_cast<typeGeometryInput>(cur_pos_1D >> gbdrs2);
        const typeGeometryInput y = static_cast<typeGeometryInput>((cur_pos_1D >> gbdrs) & bitMask);
        const typeGeometryInput x = static_cast<typeGeometryInput>(cur_pos_1D & bitMask);
        const uint32_t startOffset = static_cast<uint32_t>(flatNeighbors.size());
        if (useLPS) {
            ADJList4PS.offsets[v_idx] = static_cast<uint32_t>(ADJList4PS.data.size());
        }
        size_t num_nn_points = 0;
        uint8_t adjCount = 0;
        uint8_t idevCount = 0;
        uint8_t psCount = 0;
        const bool isInterior = (gridMaxAxisValue >= 2 * margin) && (x >= margin && x <= safeMax) && (y >= margin && y <= safeMax) &&
                                (z >= margin && z <= safeMax);
        for (size_t dist = 0; dist <= maxDist; ++dist) {
            const size_t sBegin = rsDistanceFlatBounds[dist];
            const size_t sEnd = rsDistanceFlatBounds[dist + 1];
            if (isInterior) {
                for (size_t s = sBegin; s < sEnd; ++s) {
                    const size_t pointAdjLocation1D = static_cast<size_t>(static_cast<ptrdiff_t>(cur_pos_1D) + shift1DOffsets[s]);
                    if (occFlagArray[pointAdjLocation1D]) {
                        const uint32_t neighbor_v_idx = voxelIdxMap.at(static_cast<keyType>(pointAdjLocation1D));
                        flatNeighbors.push_back(neighbor_v_idx);
                        if (dist <= distanceSearch) {
                            num_nn_points += voxListInRSVoxels[neighbor_v_idx].size();
                        }
                        if (useLPS && dist <= psRange) {
                            ADJList4PS.data.push_back(neighbor_v_idx);
                        }
                    }
                }
            } else {
                for (size_t s = sBegin; s < sEnd; ++s) {
                    const auto& shift = adjacentPointsSearchFlat[s];
                    const typeGeometryInput px = static_cast<typeGeometryInput>(x + shift[0]);
                    const typeGeometryInput py = static_cast<typeGeometryInput>(y + shift[1]);
                    const typeGeometryInput pz = static_cast<typeGeometryInput>(z + shift[2]);
                    if (px > gridMaxAxisValue || py > gridMaxAxisValue || pz > gridMaxAxisValue) {
                        continue;
                    }
                    const size_t pointAdjLocation1D = static_cast<size_t>(px) + (static_cast<size_t>(py) << gbdrs) + (static_cast<size_t>(pz) << gbdrs2);
                    if (occFlagArray[pointAdjLocation1D]) {
                        const uint32_t neighbor_v_idx = voxelIdxMap.at(static_cast<keyType>(pointAdjLocation1D));
                        flatNeighbors.push_back(neighbor_v_idx);
                        if (dist <= distanceSearch) {
                            num_nn_points += voxListInRSVoxels[neighbor_v_idx].size();
                        }
                        if (useLPS && dist <= psRange) {
                            ADJList4PS.data.push_back(neighbor_v_idx);
                        }
                    }
                }
            }
            const uint8_t currentCount = static_cast<uint8_t>(flatNeighbors.size() - startOffset);
            if (dist == distanceSearch) adjCount = currentCount;
            if (dist == idevRange) idevCount = currentCount;
            if (dist == psRange) psCount = currentCount;
        }
        neighborSpans[v_idx] = {startOffset, adjCount, idevCount, psCount};
        if constexpr (isSBPA) {
            (*nnPointCountList)[v_idx] = num_nn_points;
        } else {
            (*voxWeightList)[v_idx] = p_->SBPARSLambda / static_cast<double>(num_nn_points);
        }
    }
    if (useLPS) {
        ADJList4PS.offsets[voxelCount] = static_cast<uint32_t>(ADJList4PS.data.size());
    }
}
}  // end anonymous namespace

// namespace {

//   //////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//  ///////////////////////////////////////// COMMON FUNCTIONS FOR NORMAL-BASED  |  SLICE-BASED //////////////////////////////////////////
// //////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

// // TODO(lf): the number of points in the voxel is usefull only for DE-V voxel no ? So why to set the value for all voxels ?
// // TODO(lf): use two flags, compute one time the flag for S or M instead of checking it like the other classification

// inline void updateVoxelAttribute(VoxelAttribute& voxAttribute, const std::vector<size_t>& voxPoints,
//                                                const std::vector<size_t>& pointsPPIs) {
//     std::array<size_t, 6>& voxScore = voxAttribute.voxScore_;

//     // Single Direct Edge Voxel : One point in the voxel //
//     if (voxAttribute.voxClass_ == VoxClass::S_DIRECT_EDGE) {
//         voxAttribute.voxPPI_ = pointsPPIs[voxPoints[0]];
//         voxScore[voxAttribute.voxPPI_] = 1;
//         return;
//     }

//     // No Edge Voxel or Multiple Direct Edge Voxel //
//     for (const size_t& pointIndex : voxPoints) {
//         ++voxScore[pointsPPIs[pointIndex]];  // histogram of the ppis inside the voxel
//     }

//     if (voxScore[pointsPPIs[voxPoints[0]]] == voxPoints.size()) {
//         // No Edge Voxel : All points within the voxel have the same PPI //
//         voxAttribute.voxClass_ = VoxClass::NO_EDGE;
//         voxAttribute.voxPPI_ = pointsPPIs[voxPoints[0]];
//         return;
//     }

//     // Multiple Direct Edge Voxel : Points within the voxel have different PPI //
//     voxAttribute.voxClass_ = VoxClass::M_DIRECT_EDGE;

//     // The voxel PPI is the most represented PPI among the points inside it //
//     const auto& maxScore = std::max_element(voxScore.begin(), voxScore.end());
//     voxAttribute.voxPPI_ = static_cast<size_t>(std::distance(voxScore.begin(), maxScore));
// }

// void computeExtendedScore(std::array<size_t,6>& voxExtendedScore, const std::vector<size_t>& ADJ_List,
//                                         const std::vector<VoxelAttribute>& voxAttributeList) {
//     std::fill(voxExtendedScore.begin(), voxExtendedScore.end(), 0);
//     for (const auto& voxelIndex : ADJ_List) {
//         for (size_t k = 0; k < p_->projectionPlaneCount; ++k) {
//             voxExtendedScore[k] += voxAttributeList[voxelIndex].voxScore_[k];
//         }
//     }
// }

// // TODO(lf)warning : adjacent (old name) voxel contain the voxel itself!
// void updateAdjacentVoxelsClass(std::vector<VoxelAttribute>& voxAttributeList, const std::array<size_t,6>& voxExtendedScore,
//                                              const std::vector<size_t>& IDEV_List) {
//     // Common and effective way to find the index of the maximum element in a C++ container
//     const auto& maxScoreSmooth = std::max_element(voxExtendedScore.begin(), voxExtendedScore.end());
//     const size_t ppiOfScoreSmooth = std::distance(voxExtendedScore.begin(), maxScoreSmooth);

//     for (const auto& voxelIndex : IDEV_List) {
//         VoxelAttribute& adjVoxAttribute = voxAttributeList[voxelIndex];
//         if (adjVoxAttribute.voxClass_ == VoxClass::NO_EDGE && adjVoxAttribute.voxPPI_ != ppiOfScoreSmooth) {
//             adjVoxAttribute.voxClass_ = VoxClass::INDIRECT_EDGE;
//         }
//     }
// }

// inline bool checkNEV(const VoxClass voxClass, const size_t voxPPI, const std::array<size_t,6>& voxExtendedScore) {
//     // TODO(lf): why not to check if S_DIRECT_EDGE ?

//     if (voxClass == VoxClass::M_DIRECT_EDGE) {  // TMC2 : VoxClass::S_DIRECT_EDGE or VoxClass::INDIRECT_EDGE
//         return false;
//     }

//     // TODO(lf): instead, use bool comparison (if 0 it is false). Might be faster
//     // if validNumOfScores == 1, then there are 5 (if 6 projection planes) planes with a score of 0, meaning that all adjacent voxels share
//     // the same PPI.
//     size_t const validNumOfScores = p_->projectionPlaneCount - std::count(voxExtendedScore.begin(), voxExtendedScore.end(), 0);
//     if (validNumOfScores != 1) {
//         // Adjacent voxels does not share the same PPI //
//         return false;
//     }

//     // If voxExtendedScore[voxPPI] == 0 -> The current voxel PPI is not present among the PPIs of the neighbor voxels //

//     return voxExtendedScore[voxPPI] != 0;

//     // TODO(lf)verify but it seems like if true is returned, then the current voxel is a N-EV
//     // TODO(lf): we can probably skip the score update and give the right classification (set edge NEV) -> NOP because we have to wait for
//     the
//     // current iteration to finnish before to update the state of all voxels why don't we call setUpdatedFlag on this one ?
// }

// template<typename keyType>
// void voxelizationRSWithBitArray(const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& inputPointsGeometry,
//                                             std::vector<bool>& occFlagArray, robin_hood::unordered_map<keyType, size_t>& voxelIdxMap,
//                                             std::vector<keyType>& filledVoxels, std::vector<std::vector<size_t>>& voxListInRSVoxels) {
//     const size_t voxelizationShift = p_->geoBitDepthShiftRS - p_->geoBitDepthShiftVoxel;  // i.e. : 2 - 1 = 1 (meaning 2x2x2 voxel
//     dimension) const size_t gbdrs = p_->geoBitDepthInput - p_->geoBitDepthShiftRS; const size_t gbdrs2 = gbdrs * 2;

//     // TODO(lf): this is a simple heuristic from longdress (10->9->8). At least round up to the power of 2
//     // (as it will already be done by the reserve function)
//     const size_t estimatedVoxelCount = 3U * (inputPointsGeometry.size() >> (voxelizationShift * 3U));
//     voxelIdxMap.reserve(estimatedVoxelCount);
//     filledVoxels.reserve(estimatedVoxelCount);
//     voxListInRSVoxels.reserve(estimatedVoxelCount);

//     const size_t estimatedPointsPerVoxel = 4;  // TODO(lf): verify and make it dependent on the chosen geoBitDepth

//     // TODO(lf): the "reserve" of the voxListInRSVoxels is probably inneficient. As for each vector inside the vector, we call reserve.
//     Would
//     // it be better to reserve the main vector with constant sized (already allocated) smaller vectors and then call resize(0) on each of
//     them
//     // before to add the first point ?

//     size_t vox_id = 0;
//     for (size_t point_idx = 0; point_idx < inputPointsGeometry.size(); ++point_idx) {
//         const uvgutils::VectorN<typeGeometryInput, 3>& inputPoint = inputPointsGeometry[point_idx];

//         const int vx = inputPoint[0] >> voxelizationShift;
//         const int vy = inputPoint[1] >> voxelizationShift;
//         const int vz = inputPoint[2] >> voxelizationShift;
//         const keyType pos_1D = location1DFromCoordinates<keyType>(vx, vy, vz, gbdrs, gbdrs2);

//         if (!occFlagArray[pos_1D]) {
//             occFlagArray[pos_1D] = true;
//             voxelIdxMap.emplace(pos_1D, vox_id++);
//             filledVoxels.emplace_back(pos_1D);
//             voxListInRSVoxels.emplace_back().reserve(estimatedPointsPerVoxel);
//             voxListInRSVoxels.back().push_back(point_idx);
//         } else {
//             const size_t filled_v_idx = voxelIdxMap.at(pos_1D);
//             voxListInRSVoxels[filled_v_idx].push_back(point_idx);
//         }
//     }
// }
// ///// End of common functions

//   //////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//  ///////////////////////////////////////////////////// FUNCTIONS FOR NORMAL-BASED /////////////////////////////////////////////////////
// //////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

// // TODO(lf): special algorithm trajectory for S_DIRECT_EDGE_VOXEL
// inline void refinePointsPPIs(std::vector<size_t>& pointsPPIs, const std::vector<uvgutils::VectorN<double, 3>>& pointsNormals,
//                                            const std::vector<size_t>& pointsIndices, const double weight,
//                                            const std::array<size_t,6>& voxExtendedScore) {
//     std::array<double,6> weightedScoreSmooth{0};
//     for (size_t k = 0; k < p_->projectionPlaneCount; ++k) {
//         weightedScoreSmooth[k] = weight * static_cast<double>(voxExtendedScore[k]);
//     }

//     // For each point in the current voxel //
//     for (const auto& pointIndex : pointsIndices) {
//         const auto& normal = pointsNormals[pointIndex];
//         double scoreMax = weightedScoreSmooth[0] + dotProduct(normal, p_->projectionPlaneOrientations[0]);
//         size_t PPIscoreMax = 0;
//         for (size_t k = 1; k < p_->projectionPlaneCount; ++k) {
//             double const score = weightedScoreSmooth[k] + dotProduct(normal, p_->projectionPlaneOrientations[k]);
//             if (score > scoreMax) {
//                 scoreMax = score;
//                 PPIscoreMax = k;
//             }
//         }
//         pointsPPIs[pointIndex] = PPIscoreMax;
//     }
// }

// // Fill Neighbor for Normal-Based with LPS
// // NOLINTNEXTLINE(readability-function-cognitive-complexity)
// template<typename keyType>
// void fillNeighborAndAdjacentLists(std::vector<keyType>& filledVoxels, std::vector<bool>& occFlagArray,
//                                                 robin_hood::unordered_map<keyType, size_t>& voxelIdxMap,
//                                                 std::vector<std::vector<size_t>>& ADJ_List, std::vector<std::vector<size_t>>& IDEV_List,
//                                                 std::vector<std::vector<size_t>>& ADJList4PS, std::vector<std::vector<size_t>>&
//                                                 voxListInRSVoxels, std::vector<double>& voxWeightList) { //  Spécifique au slicing
//     const typeGeometryInput gridMaxAxisValue = (1U << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) - 1;
//     // TODO(lf): verify this above minus 1 is correct and that it is done everywhere it is needed
//     for (size_t v_idx = 0; v_idx < filledVoxels.size(); ++v_idx) {

//         const size_t cur_pos_1D = filledVoxels[v_idx];
//         // find valid 3D search range centered on cur_pos_1D //
//         size_t num_nn_points = 0;  // The number of points within neighboring voxels

//         // Inverse of this operation : const size_t pos_1D = x + (y << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) + (z <<
//         // ((p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2)); For  (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)==8, it is 00000000
//         00000000 00000000 00000000
//         // 00000000 00000000 00000000 11111111
//         const size_t bitMask = (1U << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) - 1;
//         const typeGeometryInput z = cur_pos_1D >> ((p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2);
//         const typeGeometryInput y = (cur_pos_1D >> (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) & bitMask;
//         const typeGeometryInput x = cur_pos_1D & bitMask;

//         const uvgutils::VectorN<typeGeometryInput, 3> currentPoint = {x, y, z};

//         // TODO(lf): find a way to directly add cur_pos_1D and pointAdjLocation1D, and then check if it is a valid point without extracting
//         // the x y and z values

//         const size_t distanceSearch = p_->SBPARSMaxNNVoxelDistanceLUT;
//         for (size_t dist = 0; dist <= distanceSearch; ++dist) {  // dist is squared distance
//             for (const auto& shift : adjacentPointsSearch[dist]) {
//                 uvgutils::VectorN<typeGeometryInput, 3> pointAdj;
//                 // TODO(lf): to discuss and verify : pointAdj need to be in signed type as the shift can generate negative values.
//                 // However, such negative values, in usigned type, will be higher than the max treshold (the max boundary of the
//                 // grid). By using this bit overflow, we divide by two the number of check (we don't check if the shifted point is
//                 // higher than 0)
//                 pointAdj[0] = currentPoint[0] + shift[0];
//                 pointAdj[1] = currentPoint[1] + shift[1];
//                 pointAdj[2] = currentPoint[2] + shift[2];

//                 // check if valid 3D coordinate (not outside the grid) //
//                 if (pointAdj[0] > gridMaxAxisValue || pointAdj[1] > gridMaxAxisValue || pointAdj[2] > gridMaxAxisValue) {
//                     continue;
//                 }

//                 const size_t pointAdjLocation1D = pointAdj[0] + (pointAdj[1] << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) +
//                                                   (pointAdj[2] << ((p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2));

//                 if (occFlagArray[pointAdjLocation1D]) {
//                     const size_t neighbor_v_idx = voxelIdxMap.at(pointAdjLocation1D);
//                     ADJ_List[v_idx].push_back(
//                         neighbor_v_idx);  // TODO(lf): do a big check everywhere because here adjacent and neighbor are inverted

//                     const size_t IDEV_range = p_->SBPARSIDEVDist;  // TODO(lf)justifiy thise value, and make it dependent on the
//                     geobitdepth if (dist <= IDEV_range) {
//                         IDEV_List[v_idx].push_back(neighbor_v_idx);
//                     }

//                     // If Lightweight Patch Segmentation is used (LPS)
//                     if(dist <= p_->LPSRSVoxelDistancePropagation && p_->useLPS) {
//                         ADJList4PS[v_idx].push_back(neighbor_v_idx);
//                     }

//                     num_nn_points += voxListInRSVoxels[neighbor_v_idx].size();
//                 }
//             }
//         }
//         voxWeightList[v_idx] = p_->SBPARSLambda / static_cast<double>(num_nn_points);  // NOLINT(clang-analyzer-core.DivideZero)
//     }
// }
// ///// End of Normal-based functions

//   //////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//  ///////////////////////////////////////////////////// FUNCTIONS FOR SLICE-BASED //////////////////////////////////////////////////////
// //////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

// inline void refinePointsPPIs_SBPA(std::vector<size_t>& pointsPPIs, const std::vector<size_t>& pointsPPIs_origin, const std::vector<size_t>&
// pointsIndices,
//                                          const std::vector<bool>& normalExists,
//                                          const std::array<size_t,6>& voxExtendedScore, const size_t nnPointCount){ // Spécifique au Slicing
//     std::array<double,6> weightedScoreSmooth{0};
//     for (size_t k = 0; k < p_->projectionPlaneCount; ++k) {
//         weightedScoreSmooth[k] = p_->SBPARSLambda * static_cast<double>(voxExtendedScore[k]);
//     }
//     // For each point in the current voxel //
//     for (const auto& pointIndex : pointsIndices) {
//         const auto& dotProductList = normalsDotProducts[pointsPPIs_origin[pointIndex]];
//         const bool normalBool = normalExists[pointIndex];
//         // Here the new calculation method
//         // If normalBool = false : the right member=0
//         double scoreMax2 = weightedScoreSmooth[0] + static_cast<double>(normalBool) * static_cast<double>(dotProductList[0])  *
//         static_cast<double>(nnPointCount); size_t PPIscoreMax = 0; for (size_t k = 1; k < p_->projectionPlaneCount; ++k) {
//             const double score2 = weightedScoreSmooth[k] + static_cast<double>(normalBool) * static_cast<double>(dotProductList[k])  *
//             static_cast<double>(nnPointCount); if (score2 > scoreMax2) {
//                 scoreMax2 = score2;
//                 PPIscoreMax = k;
//             }
//         }
//         pointsPPIs[pointIndex] = PPIscoreMax;
//     }
// }

// // NOLINTNEXTLINE(readability-function-cognitive-complexity)
// template<typename keyType>
// void fillNeighborAndAdjacentLists_SBPA(std::vector<keyType>& filledVoxels, std::vector<bool>& occFlagArray,
//                                                 robin_hood::unordered_map<keyType, size_t>& voxelIdxMap,
//                                                 std::vector<std::vector<size_t>>& ADJ_List, std::vector<std::vector<size_t>>& IDEV_List,
//                                                 std::vector<std::vector<size_t>>& ADJList4PS, std::vector<std::vector<size_t>>&
//                                                 voxListInRSVoxels, std::vector<size_t>& nnPointCountList) { //  Spécifique au slicing
//     const typeGeometryInput gridMaxAxisValue = (1U << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) - 1;
//     // TODO(lf): verify this above minus 1 is correct and that it is done everywhere it is needed
//     for (size_t v_idx = 0; v_idx < filledVoxels.size(); ++v_idx) {

//         const size_t cur_pos_1D = filledVoxels[v_idx];
//         // find valid 3D search range centered on cur_pos_1D //
//         size_t num_nn_points = 0;  // The number of points within neighboring voxels

//         // Inverse of this operation : const size_t pos_1D = x + (y << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) + (z <<
//         // ((p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2)); For  (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)==8, it is 00000000
//         00000000 00000000 00000000
//         // 00000000 00000000 00000000 11111111
//         const size_t bitMask = (1U << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) - 1;
//         const typeGeometryInput z = cur_pos_1D >> ((p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2);
//         const typeGeometryInput y = (cur_pos_1D >> (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) & bitMask;
//         const typeGeometryInput x = cur_pos_1D & bitMask;

//         const uvgutils::VectorN<typeGeometryInput, 3> currentPoint = {x, y, z};

//         // TODO(lf): find a way to directly add cur_pos_1D and pointAdjLocation1D, and then check if it is a valid point without extracting
//         // the x y and z values

//         const size_t distanceSearch = p_->SBPARSMaxNNVoxelDistanceLUT;
//         for (size_t dist = 0; dist <= distanceSearch; ++dist) {  // dist is squared distance
//             for (const auto& shift : adjacentPointsSearch[dist]) {
//                 uvgutils::VectorN<typeGeometryInput, 3> pointAdj;
//                 // TODO(lf): to discuss and verify : pointAdj need to be in signed type as the shift can generate negative values.
//                 // However, such negative values, in usigned type, will be higher than the max treshold (the max boundary of the
//                 // grid). By using this bit overflow, we divide by two the number of check (we don't check if the shifted point is
//                 // higher than 0)
//                 pointAdj[0] = currentPoint[0] + shift[0];
//                 pointAdj[1] = currentPoint[1] + shift[1];
//                 pointAdj[2] = currentPoint[2] + shift[2];

//                 // check if valid 3D coordinate (not outside the grid) //
//                 if (pointAdj[0] > gridMaxAxisValue || pointAdj[1] > gridMaxAxisValue || pointAdj[2] > gridMaxAxisValue) {
//                     continue;
//                 }

//                 const size_t pointAdjLocation1D = pointAdj[0] + (pointAdj[1] << (p_->geoBitDepthInput - p_->geoBitDepthShiftRS)) +
//                                                   (pointAdj[2] << ((p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2));

//                 if (occFlagArray[pointAdjLocation1D]) {
//                     const size_t neighbor_v_idx = voxelIdxMap.at(pointAdjLocation1D);
//                     ADJ_List[v_idx].push_back(
//                         neighbor_v_idx);  // TODO(lf): do a big check everywhere because here adjacent and neighbor are inverted

//                     const size_t IDEV_range = p_->SBPARSIDEVDist;  // TODO(lf)justifiy thise value, and make it dependent on the
//                     geobitdepth if (dist <= IDEV_range) {
//                         IDEV_List[v_idx].push_back(neighbor_v_idx);
//                     }

//                     if(dist <= p_->LPSRSVoxelDistancePropagation && p_->useLPS) {
//                         ADJList4PS[v_idx].push_back(neighbor_v_idx);
//                     }

//                     num_nn_points += voxListInRSVoxels[neighbor_v_idx].size();
//                 }
//             }
//         }
//         nnPointCountList[v_idx] = num_nn_points;
//     }
// }

// ///// End of Slice-based functions

// } // end anonymous namespace

// TODO(lf): check if the initial segmentation can be done inside the precomputation of the refineSegmentation
// TODO(lf): use auto& : ... everywhere instead of for loop (and try avoiding using pointCount or size())
void PatchGeneration::initialSegmentation(std::vector<size_t>& pointsPPIs, const std::vector<uvgutils::VectorN<double, 3>>& pointsNormals,
                                          const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry, const size_t& frameId) {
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


The refineSegmentation is compatible with the Lightweight Patch Segmentation algorithm.
It performs exactly the same as the reference Refine Segmentation but now produce data for LPS.

*/

// TODO(lf): in the whole refine segmentation, be consistent between talking about grid cell or voxel
// TODO(lf): use two flags, compute one time the flag for S or M instead of checking it like the other classification
// TODO(lf): the refine segmentation voxelization (voxel dim etc..) should depend on geometry bit, not on the max range
template <typename keyType>
void PatchGeneration::refineSegmentation(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame, std::vector<size_t>& pointsPPIs,
                                         const std::vector<uvgutils::VectorN<double, 3>>& pointsNormals,
                                         const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry, const size_t& frameId) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION", "Refine segmentation of frame " + std::to_string(frameId) + "\n");
    const size_t gbdrs = (p_->geoBitDepthInput - p_->geoBitDepthShiftRS);
    const size_t gbdrs2 = (p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2;
    const size_t gridSize = 1U << gbdrs;
    const int maxVal = gridSize - 1;

    // One boolean for each voxel of the grid, indicating if a voxel is filled or not //
    std::vector<bool> occFlagArray(gridSize * gridSize * gridSize, false);

    robin_hood::unordered_flat_map<keyType, uint32_t> voxelIdxMap;  // location1D -> index in voxel list (filledVoxels)

    std::vector<keyType> filledVoxels;  // list of location1D
    // std::vector<std::vector<size_t>> voxListInRSVoxels;  // for each voxel, the list of the index of the points inside

    auto& voxListInRSVoxels = *frame->voxListInRSVoxels;
    voxelizationRSWithBitArray<keyType>(pointsGeometry, occFlagArray, voxelIdxMap, filledVoxels, voxListInRSVoxels);

    const size_t voxelCount = filledVoxels.size();

    if (p_->exportStatistics) {
        stats.collectData(frame_->frameId, DataId::NumberOfVoxelsRS, voxelCount);
    }

    // The 1st classification is made here (+ score computation)
    auto& RSvoxAttributeList = *frame_->RSvoxAttributeList;
    RSvoxAttributeList.resize(voxelCount, VoxelAttribute());

    for (size_t v_idx = 0; v_idx < filledVoxels.size(); ++v_idx) {
        // Iterate through all voxels to set score, classification and voxel PPI //
        // First classification : NE-V or DE-V (SDE-V or MDE-V) //
        VoxelAttribute& voxAttribute = RSvoxAttributeList[v_idx];
        if (voxListInRSVoxels[v_idx].size() == 1) {
            // Single Direct Edge Voxel : One point in the voxel //
            voxAttribute.voxClass_ = VoxClass::S_DIRECT_EDGE;
        }
        updateVoxelAttribute(voxAttribute, voxListInRSVoxels[v_idx], pointsPPIs);
    }

    // std::vector<std::vector<size_t>> ADJ_List(voxelCount);  // large    // This is voxNeighborsList //
    
    // auto& ADJList4PS = *frame->ADJList4PS;
    // ADJList4PS.resize(voxelCount);

    // std::vector<std::vector<size_t>> IDEV_List(voxelCount);  // small    // This is voxAdjacentsList //
    // std::vector<double> voxWeightList(voxelCount);


    auto& ADJList4PS = *frame->ADJList4PS;
    std::vector<uint32_t> flatNeighbors;
    std::vector<RSVoxelNeighborSpan> neighborSpans;
    std::vector<double> voxWeightList(voxelCount);



    // TODO(lf): find a way to break the refine segmentation iteration before reaching the number of iteration parameter (if number of updated
    // voxel lower than something for example)

    // TODO(lf): in the for loop over all voxel, we access a lot of list to get the related voxel element. Why not TODO(lf)a structure voxel
    // with everything at the same memory location and so reduce memory call ?

    std::array<size_t, 6> voxExtendedScore{0}; //TODO(lf): can be move down ?
    std::vector<uint8_t> hasBeenComputed(voxelCount, 0);

    const size_t bitMask = (1U << gbdrs) - 1;
    const size_t distanceSearch = p_->SBPARSMaxNNVoxelDistanceLUT;

    // fillNeighborAndAdjacentLists<keyType>(filledVoxels, occFlagArray, voxelIdxMap, ADJ_List, IDEV_List, ADJList4PS, voxListInRSVoxels,
                                        //   voxWeightList);
    buildRSNeighborLists<keyType, false>(filledVoxels, occFlagArray, voxelIdxMap, flatNeighbors, neighborSpans,
    ADJList4PS, voxListInRSVoxels, &voxWeightList, nullptr);


    for (size_t iter = 0; iter < p_->SBPARSIterationCount; ++iter) {
        for (size_t voxelIndex = 0; voxelIndex < voxelCount; ++voxelIndex) {
            // TODO(lf): should we use a stack of voxel index instead of a for loop with a lot of if(true) ?
            const VoxClass& voxClass = RSvoxAttributeList[voxelIndex].voxClass_;
            if (voxClass == VoxClass::NO_EDGE) {
                if (p_->exportStatistics) {
                    stats.collectData(frame_->frameId, DataId::SkippedVoxels, iter);
                }
                continue;  // This voxel has been marked as NE-V before the current iteration //
            }

            // voxExtendedScore.fill(0);
            // computeExtendedScore(voxExtendedScore, ADJ_List[voxelIndex], RSvoxAttributeList);
            // updateAdjacentVoxelsClass(RSvoxAttributeList, voxExtendedScore, IDEV_List[voxelIndex]);

            const RSVoxelNeighborSpan span = neighborSpans[voxelIndex];
            const std::span<const uint32_t> adjSpan(flatNeighbors.data() + span.offset, span.adjCount);
            const std::span<const uint32_t> idevSpan(flatNeighbors.data() + span.offset, span.idevCount);
            computeExtendedScore(voxExtendedScore, adjSpan, RSvoxAttributeList);
            updateAdjacentVoxelsClass(RSvoxAttributeList, voxExtendedScore, idevSpan);            

            if (checkNEV(voxClass, RSvoxAttributeList[voxelIndex].voxPPI_, voxExtendedScore)) {
                continue;  // The current iteration found that this voxel is NE-V //
            }

            // The voxel is not NE-V, so it is D-EV or IDE-V and its points PPI can be refined //
            if (p_->exportStatistics) {
                std::vector<size_t> previousPointsPPI = pointsPPIs;
                refinePointsPPIs(pointsPPIs, pointsNormals, voxListInRSVoxels[voxelIndex], voxWeightList[voxelIndex], voxExtendedScore);
                RSvoxAttributeList[voxelIndex].updateFlag_ = true;
                for (size_t i = 0; i < pointsPPIs.size(); ++i) {
                    if (previousPointsPPI[i] != pointsPPIs[i]) {
                        stats.collectData(frame_->frameId, DataId::PpiChange, iter);
                    }
                }
            } else {
                refinePointsPPIs(pointsPPIs, pointsNormals, voxListInRSVoxels[voxelIndex], voxWeightList[voxelIndex], voxExtendedScore);
                RSvoxAttributeList[voxelIndex].updateFlag_ = true;
            }

            if (p_->exportStatistics) {
                for (size_t i = 0; i < voxListInRSVoxels[voxelIndex].size(); ++i) {
                    stats.collectData(frame_->frameId, DataId::ScoreComputations, iter);
                }
                switch (RSvoxAttributeList[voxelIndex].voxClass_) {
                    case VoxClass::NO_EDGE:
                        stats.collectData(frame_->frameId, DataId::NoEdge_R, iter);
                        break;
                    case VoxClass::INDIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::IndirectEdge_R, iter);
                        break;
                    case VoxClass::S_DIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::SingleEdge_R, iter);
                        break;
                    case VoxClass::M_DIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::MultiEdge_R, iter);
                        break;
                }
            }
        }

        // Update voxel classification and scores if points PPI inside have changed during the iteration //
        for (size_t voxelIndex = 0; voxelIndex < voxelCount; ++voxelIndex) {
            // TODO(lf): it might be faster to use a stack of index instead of using a flag
            if (!RSvoxAttributeList[voxelIndex].updateFlag_) {
                continue;
            }
            RSvoxAttributeList[voxelIndex].updateFlag_ = false;
            std::fill(RSvoxAttributeList[voxelIndex].voxScore_.begin(), RSvoxAttributeList[voxelIndex].voxScore_.end(), 0);
            updateVoxelAttribute(RSvoxAttributeList[voxelIndex], voxListInRSVoxels[voxelIndex], pointsPPIs);
        }

        // Compute de number of changes of classification
        if (p_->exportStatistics) {
            for (auto& voxel : RSvoxAttributeList) {
                VoxClass VC = voxel.voxClass_;
                switch (VC) {
                    case VoxClass::NO_EDGE:
                        stats.collectData(frame_->frameId, DataId::NoEdge, iter);
                        break;
                    case VoxClass::INDIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::IndirectEdge, iter);
                        break;
                    case VoxClass::S_DIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::SingleEdge, iter);
                        break;
                    case VoxClass::M_DIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::MultiEdge, iter);
                        break;
                }
            }
        }
    }
    if (p_->exportIntermediateFiles) {
        FileExport::exportPointCloudRefineSegmentation(frame_, pointsGeometry, pointsPPIs);
    }
}

template void PatchGeneration::refineSegmentation<uint16_t>(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
                                                            std::vector<size_t>& pointsPPIs,
                                                            const std::vector<uvgutils::VectorN<double, 3>>& pointsNormals,
                                                            const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                                            const size_t& frameId);

template void PatchGeneration::refineSegmentation<uint32_t>(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
                                                            std::vector<size_t>& pointsPPIs,
                                                            const std::vector<uvgutils::VectorN<double, 3>>& pointsNormals,
                                                            const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                                            const size_t& frameId);

template void PatchGeneration::refineSegmentation<uint64_t>(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
                                                            std::vector<size_t>& pointsPPIs,
                                                            const std::vector<uvgutils::VectorN<double, 3>>& pointsNormals,
                                                            const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                                            const size_t& frameId);

///////////////////////////////////////////
///// REFINE SEGMENTATION FOR SLICING /////
///////////////////////////////////////////

template <typename keyType>
void PatchGeneration::refineSegmentation_SBPA(std::vector<size_t>& pointsPPIs, const std::vector<bool>& normalExists,
                                              const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                              const size_t& frameId) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION", "Refine segmentation of frame " + std::to_string(frameId) + "\n");

    const size_t gbdrs = (p_->geoBitDepthInput - p_->geoBitDepthShiftRS);
    const size_t gbdrs2 = (p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2;
    const size_t gridSize = 1U << gbdrs;
    const int maxVal = gridSize - 1;

    // One boolean for each voxel of the grid, indicating if a voxel is filled or not //
    std::vector<bool> occFlagArray(gridSize * gridSize * gridSize, false);

    robin_hood::unordered_flat_map<keyType, uint32_t> voxelIdxMap;  // location1D -> index in voxel list (filledVoxels)

    std::vector<keyType> filledVoxels;  // list of location1D
    // std::vector<std::vector<size_t>> voxListInRSVoxels;  // for each voxel, the list of the index of the points inside

    auto& voxListInRSVoxels = *frame_->voxListInRSVoxels;
    voxelizationRSWithBitArray<keyType>(pointsGeometry, occFlagArray, voxelIdxMap, filledVoxels, voxListInRSVoxels);

    const size_t voxelCount = filledVoxels.size();

    if (p_->exportStatistics) {
        stats.collectData(frame_->frameId, DataId::NumberOfVoxelsRS, voxelCount);
    }

    // The 1st classification is made here (+ score computation)
    // std::vector<VoxelAttribute> voxAttributeList(voxelCount, VoxelAttribute());
    auto& RSvoxAttributeList = *frame_->RSvoxAttributeList;
    RSvoxAttributeList.resize(voxelCount, VoxelAttribute());

    for (size_t v_idx = 0; v_idx < voxelCount; ++v_idx) {
        // Iterate through all voxels to set score, classification and voxel PPI
        // First classification : NE-V or DE-V (SDE-V or MDE-V)
        VoxelAttribute& voxAttribute = RSvoxAttributeList[v_idx];
        if (voxListInRSVoxels[v_idx].size() == 1) {
            // Single Direct Edge Voxel : One point in the voxel
            voxAttribute.voxClass_ = VoxClass::S_DIRECT_EDGE;
        }
        updateVoxelAttribute(voxAttribute, voxListInRSVoxels[v_idx], pointsPPIs);
    }

    // const std::vector<size_t> pointsPPIs_O = pointsPPIs;
    // std::vector<std::vector<size_t>> ADJ_List(voxelCount);  // large    // This is voxNeighborsList



    const std::vector<size_t> pointsPPIs_O = pointsPPIs;
    auto& ADJList4PS = *frame_->ADJList4PS;
    std::vector<uint32_t> flatNeighbors;
    std::vector<RSVoxelNeighborSpan> neighborSpans;
    std::vector<size_t> nnPointCountList(voxelCount);

    // auto& ADJList4PS = *frame_->ADJList4PS;
    // ADJList4PS.resize(voxelCount);

    // std::vector<std::vector<size_t>> IDEV_List(voxelCount);  // small    // This is voxAdjacentsList
    // std::vector<size_t> nnPointCountList(voxelCount);

    // TODO(lf): find a way to break the refine segmentation iteration before reaching the number of iteration parameter (if number of updated
    // voxel lower than something for example)

    // TODO(lf): in the for loop over all voxel, we access a lot of list to get the related voxel element. Why not TODO(lf)a structure voxel
    // with everything at the same memory location and so reduce memory call ?

    std::array<size_t, 6> voxExtendedScore{0}; //TODO(lf): can be moved down?
    std::vector<uint8_t> hasBeenComputed(voxelCount, 0);

    const size_t bitMask = (1U << gbdrs) - 1;
    const size_t distanceSearch = p_->SBPARSMaxNNVoxelDistanceLUT;

    // fillNeighborAndAdjacentLists_SBPA<keyType>(filledVoxels, occFlagArray, voxelIdxMap, ADJ_List, IDEV_List, ADJList4PS, voxListInRSVoxels,
    //                                            nnPointCountList);


    buildRSNeighborLists<keyType, true>(filledVoxels, occFlagArray, voxelIdxMap, flatNeighbors, neighborSpans,
    ADJList4PS, voxListInRSVoxels, nullptr, &nnPointCountList);



    for (size_t iter = 0; iter < p_->SBPARSIterationCount; ++iter) {
        for (size_t voxelIndex = 0; voxelIndex < voxelCount; ++voxelIndex) {
            // TODO(lf): should we use a stack of voxel index instead of a for loop with a lot of if(true) ?
            const VoxClass& voxClass = RSvoxAttributeList[voxelIndex].voxClass_;
            if (voxClass == VoxClass::NO_EDGE) {
                if (p_->exportStatistics) {
                    stats.collectData(frame_->frameId, DataId::SkippedVoxels, iter);
                }
                continue;  // This voxel has been marked as NE-V before the current iteration //
            }

            // voxExtendedScore.fill(0);
            // computeExtendedScore(voxExtendedScore, ADJ_List[voxelIndex], RSvoxAttributeList);
            // updateAdjacentVoxelsClass(RSvoxAttributeList, voxExtendedScore, IDEV_List[voxelIndex]);
            const RSVoxelNeighborSpan span = neighborSpans[voxelIndex];
            const std::span<const uint32_t> adjSpan(flatNeighbors.data() + span.offset, span.adjCount);
            const std::span<const uint32_t> idevSpan(flatNeighbors.data() + span.offset, span.idevCount);
            computeExtendedScore(voxExtendedScore, adjSpan, RSvoxAttributeList);
            updateAdjacentVoxelsClass(RSvoxAttributeList, voxExtendedScore, idevSpan);



            if (checkNEV(voxClass, RSvoxAttributeList[voxelIndex].voxPPI_, voxExtendedScore)) {
                continue;  // The current iteration found that this voxel is NE-V //
            }

            // The voxel is not NE-V, so it is D-EV or IDE-V and its points PPI can be refined //
            if (p_->exportStatistics) {
                std::vector<size_t> previousPointsPPI = pointsPPIs;
                refinePointsPPIs_SBPA(pointsPPIs, pointsPPIs_O, voxListInRSVoxels[voxelIndex], normalExists, voxExtendedScore,
                                      nnPointCountList[voxelIndex]);
                RSvoxAttributeList[voxelIndex].updateFlag_ = true;
                for (size_t i = 0; i < pointsPPIs.size(); ++i) {
                    if (previousPointsPPI[i] != pointsPPIs[i]) {
                        stats.collectData(frame_->frameId, DataId::PpiChange, iter);
                    }
                }
            } else {
                refinePointsPPIs_SBPA(pointsPPIs, pointsPPIs_O, voxListInRSVoxels[voxelIndex], normalExists, voxExtendedScore,
                                      nnPointCountList[voxelIndex]);
                RSvoxAttributeList[voxelIndex].updateFlag_ = true;
            }

            if (p_->exportStatistics) {
                for (size_t i = 0; i < voxListInRSVoxels[voxelIndex].size(); ++i) {
                    stats.collectData(frame_->frameId, DataId::ScoreComputations, iter);
                }
                switch (RSvoxAttributeList[voxelIndex].voxClass_) {
                    case VoxClass::NO_EDGE:
                        stats.collectData(frame_->frameId, DataId::NoEdge_R, iter);
                        break;
                    case VoxClass::INDIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::IndirectEdge_R, iter);
                        break;
                    case VoxClass::S_DIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::SingleEdge_R, iter);
                        break;
                    case VoxClass::M_DIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::MultiEdge_R, iter);
                        break;
                }
            }
        }

        // Update voxel classification and scores if points PPI inside have changed during the iteration //
        for (size_t voxelIndex = 0; voxelIndex < voxelCount; ++voxelIndex) {
            // TODO(lf): it might be faster to use a stack of index instead of using a flag
            if (!RSvoxAttributeList[voxelIndex].updateFlag_) {
                continue;
            }
            RSvoxAttributeList[voxelIndex].updateFlag_ = false;
            std::fill(RSvoxAttributeList[voxelIndex].voxScore_.begin(), RSvoxAttributeList[voxelIndex].voxScore_.end(), 0);
            updateVoxelAttribute(RSvoxAttributeList[voxelIndex], voxListInRSVoxels[voxelIndex], pointsPPIs);
        }

        // Compute de number of changes of classification
        if (p_->exportStatistics) {
            for (auto& voxel : RSvoxAttributeList) {
                VoxClass VC = voxel.voxClass_;
                switch (VC) {
                    case VoxClass::NO_EDGE:
                        stats.collectData(frame_->frameId, DataId::NoEdge, iter);
                        break;
                    case VoxClass::INDIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::IndirectEdge, iter);
                        break;
                    case VoxClass::S_DIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::SingleEdge, iter);
                        break;
                    case VoxClass::M_DIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::MultiEdge, iter);
                        break;
                }
            }
        }
    }

    if (p_->exportIntermediateFiles) {
        FileExport::exportPointCloudRefineSegmentation(frame_, pointsGeometry, pointsPPIs);
    }
}

template void PatchGeneration::refineSegmentation_SBPA<uint16_t>(std::vector<size_t>& pointsPPIs, const std::vector<bool>& normalExists,
                                                                 const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                                                 const size_t& frameId);

template void PatchGeneration::refineSegmentation_SBPA<uint32_t>(std::vector<size_t>& pointsPPIs, const std::vector<bool>& normalExists,
                                                                 const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                                                 const size_t& frameId);

template void PatchGeneration::refineSegmentation_SBPA<uint64_t>(std::vector<size_t>& pointsPPIs, const std::vector<bool>& normalExists,
                                                                 const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                                                 const size_t& frameId);