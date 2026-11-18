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

/// \file This file combine both the initial segmentation and the refine segmentation. Assign a PPI (projection plan index) to each voxel.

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
/// Recomputes the PPI histogram, the class (S_DIRECT_EDGE, NO_EDGE or M_DIRECT_EDGE) and the PPI (most frequent) of an rsVoxel.
/// TMC2 equivalent: AttributeOfGridCell::updateScores and updateVoxelTypeWithScores (PCCPatchSegmenter.h).
inline void updateRSVoxelAttribute(RSVoxelAttribute& rsVoxAttribute, const std::span<const uint32_t> voxelsInRSVox,
                                 const std::vector<PPI>& voxelsPPIs) {
    auto& rsVoxScore = rsVoxAttribute.score_;
    // Single Direct Edge rsVoxel : One voxel in the rsVoxel //
    if (rsVoxAttribute.class_ == RSVoxClass::S_DIRECT_EDGE) {
        rsVoxAttribute.ppi_ = voxelsPPIs[voxelsInRSVox[0]];
        rsVoxScore[toIndex(rsVoxAttribute.ppi_)] = 1;
        return;
    }
    // No Edge rsVoxel or Multiple Direct Edge rsVoxel //
    for (const uint32_t voxelIndex : voxelsInRSVox) {
        ++rsVoxScore[toIndex(voxelsPPIs[voxelIndex])];  // histogram of the ppis inside the rsVoxel
    }
    if (rsVoxScore[toIndex(voxelsPPIs[voxelsInRSVox[0]])] == voxelsInRSVox.size()) {
        // No Edge rsVoxel : All voxels within the rsVoxel have the same PPI //
        rsVoxAttribute.class_ = RSVoxClass::NO_EDGE;
        rsVoxAttribute.ppi_ = voxelsPPIs[voxelsInRSVox[0]];
        return;
    }
    // Multiple Direct Edge rsVoxel : Voxels within the rsVoxel have different PPI //
    rsVoxAttribute.class_ = RSVoxClass::M_DIRECT_EDGE;
    // The rsVoxel PPI is the most represented PPI among the voxels inside it //
    const auto& maxScore = std::max_element(rsVoxScore.begin(), rsVoxScore.end());
    rsVoxAttribute.ppi_ = toPPI(static_cast<size_t>(std::distance(rsVoxScore.begin(), maxScore)));
}
/// Sums the PPI histograms of the neighbor rsVoxels (smoothing score).
/// TMC2 equivalent: scoreSmooth accumulation in PCCPatchSegmenter3::refineSegmentationGridBased (PCCPatchSegmenter.cpp).
/// Differences from TMC2: the neighbor list does not contain the rsVoxel itself, while the TMC2 radius search returns the cell itself.
/// refineSegmentation_SBPA uses the rsVoxel itself only when it has no neighbor.
inline void computeExtendedScore(std::array<size_t, 6>& rsVoxExtendedScore, const std::span<const uint32_t> adjList,
                                 const std::vector<RSVoxelAttribute>& rsVoxAttributeList) {
    rsVoxExtendedScore.fill(0);
    for (const uint32_t rsVoxIdx : adjList) {
        const auto& score = rsVoxAttributeList[rsVoxIdx].score_;
        for (size_t k = 0; k < 6; ++k) {
            rsVoxExtendedScore[k] += score[k];
        }
    }
}
/// Second classification: a NO_EDGE neighbor whose PPI differs from the dominant PPI of the smoothing score becomes INDIRECT_EDGE.
/// TMC2 equivalent: "2nd voxel classification" loop over adjDEV in PCCPatchSegmenter3::refineSegmentationGridBased.
/// Differences from TMC2: the candidates are the rsVoxels up to the refineSegmentationIDEVDist LUT entry (squared distance
/// refineSegmentationIDEVDist + 1); TMC2 uses the cells at Chebyshev distance <= 1 (voxDim >= 4) or <= 2.
inline void updateAdjacentRSVoxelsClass(std::vector<RSVoxelAttribute>& rsVoxAttributeList, const std::array<size_t, 6>& rsVoxExtendedScore,
                                      const std::span<const uint32_t> idevList) {
    const auto& maxScoreSmooth = std::max_element(rsVoxExtendedScore.begin(), rsVoxExtendedScore.end());
    const PPI ppiOfScoreSmooth = toPPI(static_cast<size_t>(std::distance(rsVoxExtendedScore.begin(), maxScoreSmooth)));
    for (const uint32_t rsVoxIdx : idevList) {
        RSVoxelAttribute& adjRSVoxAttribute = rsVoxAttributeList[rsVoxIdx];
        if (adjRSVoxAttribute.class_ == RSVoxClass::NO_EDGE && adjRSVoxAttribute.ppi_ != ppiOfScoreSmooth) {
            adjRSVoxAttribute.class_ = RSVoxClass::INDIRECT_EDGE;
        }
    }
}
/// Returns true when a non M_DIRECT_EDGE rsVoxel only sees its own PPI in the smoothing score, so its voxels are not refined.
/// TMC2 equivalent: validNumOfScores test in PCCPatchSegmenter3::refineSegmentationGridBased.
inline bool checkNEV(const RSVoxClass rsVoxClass, const PPI rsVoxPPI, const std::array<size_t, 6>& rsVoxExtendedScore) {
    if (rsVoxClass == RSVoxClass::M_DIRECT_EDGE) {
        return false;
    }
    const size_t validNumOfScores = projectionPlaneOrientations.size() - std::count(rsVoxExtendedScore.begin(), rsVoxExtendedScore.end(), 0);
    if (validNumOfScores != 1) {
        return false;
    }
    return rsVoxExtendedScore[toIndex(rsVoxPPI)] != 0;
}
/// Groups the voxels into rsVoxels (grid geoBitDepthShiftRS bits below the input precision) in first-appearance order.
/// TMC2 equivalent: grid construction (gridCenters, gridWithPointIndices) in PCCPatchSegmenter3::refineSegmentationGridBased.
/// Differences from TMC2: the rsVoxel index uses floor division (voxel >> shift), TMC2 rounds to the nearest cell
/// ((pos + voxDim / 2) >> voxDimShift).
template <typename keyType>
void rsVoxelizationWithBitArray(const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& voxelsGeometry,
                                std::vector<bool>& occFlagArray, robin_hood::unordered_flat_map<keyType, uint32_t>& rsVoxIdxMap,
                                std::vector<keyType>& filledRSVoxels, FlatCSR& voxelsInRSVoxels) {
    const size_t rsVoxelizationShift = p_->geoBitDepthShiftRS - p_->geoBitDepthShiftVoxel;
    const size_t gbdrs = p_->geoBitDepthInput - p_->geoBitDepthShiftRS;
    const size_t gbdrs2 = gbdrs * 2;
    const size_t nbVoxels = voxelsGeometry.size();
    const size_t estimatedRSVoxCount = std::min(nbVoxels, std::max<size_t>(1024U, 3U * (nbVoxels >> (rsVoxelizationShift * 3U))));
    rsVoxIdxMap.reserve(estimatedRSVoxCount);
    filledRSVoxels.reserve(estimatedRSVoxCount);
    // Pass 1: Identify unique rsVoxels in exact first-appearance order and count voxels per rsVoxel.
    std::vector<uint32_t> voxelToRSVox(nbVoxels);
    std::vector<uint32_t> rsVoxVoxelCounts;
    rsVoxVoxelCounts.reserve(estimatedRSVoxCount);
    uint32_t rsVoxId = 0;
    keyType lastPos1D = std::numeric_limits<keyType>::max();
    uint32_t lastRSVoxId = 0;
    for (size_t voxelIdx = 0; voxelIdx < nbVoxels; ++voxelIdx) {
        const uvgutils::VectorN<typeGeometryInput, 3>& voxel = voxelsGeometry[voxelIdx];
        const int vx = voxel[0] >> rsVoxelizationShift;
        const int vy = voxel[1] >> rsVoxelizationShift;
        const int vz = voxel[2] >> rsVoxelizationShift;
        const keyType pos_1D = location1DFromCoordinates<keyType>(vx, vy, vz, gbdrs, gbdrs2);
        if (pos_1D == lastPos1D) {
            voxelToRSVox[voxelIdx] = lastRSVoxId;
            ++rsVoxVoxelCounts[lastRSVoxId];
            continue;
        }
        if (!occFlagArray[pos_1D]) {
            occFlagArray[pos_1D] = true;
            rsVoxIdxMap.emplace(pos_1D, rsVoxId);
            filledRSVoxels.emplace_back(pos_1D);
            rsVoxVoxelCounts.push_back(1U);
            voxelToRSVox[voxelIdx] = rsVoxId;
            lastPos1D = pos_1D;
            lastRSVoxId = rsVoxId;
            ++rsVoxId;
        } else {
            const uint32_t filledRSVoxIdx = rsVoxIdxMap.at(pos_1D);
            voxelToRSVox[voxelIdx] = filledRSVoxIdx;
            ++rsVoxVoxelCounts[filledRSVoxIdx];
            lastPos1D = pos_1D;
            lastRSVoxId = filledRSVoxIdx;
        }
    }
    // Pass 2: Build CSR offsets and populate flat voxel indices in exact order.
    const size_t rsVoxCount = filledRSVoxels.size();
    voxelsInRSVoxels.offsets.resize(rsVoxCount + 1);
    voxelsInRSVoxels.data.resize(nbVoxels);
    uint32_t runningOffset = 0;
    for (size_t v = 0; v < rsVoxCount; ++v) {
        voxelsInRSVoxels.offsets[v] = runningOffset;
        const uint32_t count = rsVoxVoxelCounts[v];
        rsVoxVoxelCounts[v] = runningOffset;  // Reuse rsVoxVoxelCounts as write cursor
        runningOffset += count;
    }
    voxelsInRSVoxels.offsets[rsVoxCount] = runningOffset;
    for (uint32_t voxelIdx = 0; voxelIdx < static_cast<uint32_t>(nbVoxels); ++voxelIdx) {
        const uint32_t v = voxelToRSVox[voxelIdx];
        voxelsInRSVoxels.data[rsVoxVoxelCounts[v]++] = voxelIdx;
    }
}
/// Refined PPI of each voxel of an rsVoxel: argmax over the planes of normal . orientation + weight * smoothing score.
/// TMC2 equivalent: per-point score loop in PCCPatchSegmenter3::refineSegmentationGridBased (same formula, first maximum wins).
inline void refineVoxelsPPIs(std::vector<PPI>& voxelsPPIs, const std::vector<uvgutils::VectorN<double, 3>>& voxelsNormals,
                             const std::span<const uint32_t> voxelsIndices, const double weight,
                             const std::array<size_t, 6>& rsVoxExtendedScore) {
    std::array<double, 6> weightedScoreSmooth{0};
    for (size_t k = 0; k < projectionPlaneOrientations.size(); ++k) {
        weightedScoreSmooth[k] = weight * static_cast<double>(rsVoxExtendedScore[k]);
    }
    for (const uint32_t voxelIndex : voxelsIndices) {
        const auto& normal = voxelsNormals[voxelIndex];
        double scoreMax = weightedScoreSmooth[0] + dotProduct(normal, projectionPlaneOrientations[0]);
        size_t PPIscoreMax = 0;
        for (size_t k = 1; k < projectionPlaneOrientations.size(); ++k) {
            const double score = weightedScoreSmooth[k] + dotProduct(normal, projectionPlaneOrientations[k]);
            if (score > scoreMax) {
                scoreMax = score;
                PPIscoreMax = k;
            }
        }
        voxelsPPIs[voxelIndex] = toPPI(PPIscoreMax);
    }
}
/// Refined PPI of each voxel of an rsVoxel for SBPA, with the unit normal of the SBPA PPI instead of an estimated normal.
/// TMC2 equivalent: none (SBPA variant of the per-point score loop of PCCPatchSegmenter3::refineSegmentationGridBased).
inline void refineVoxelsPPIs_SBPA(std::vector<PPI>& voxelsPPIs, const std::vector<PPI>& voxelsPPIs_origin,
                                  const std::span<const uint32_t> voxelsIndices, const std::vector<bool>& voxelsHaveUnitNormal,
                                  const std::array<size_t, 6>& rsVoxExtendedScore, const size_t nnVoxelCount) {
    // Single precision is enough: a score is lambda times a voxel count plus a voxel count times a dot product in {-1, 0, 1}, and the
    // counts stay far below 2^24, the largest integer a float represents exactly.
    const float lambda = static_cast<float>(p_->refineSegmentationLambda);
    std::array<float, 6> weightedScoreSmooth{0};
    for (size_t k = 0; k < projectionPlaneOrientations.size(); ++k) {
        weightedScoreSmooth[k] = lambda * static_cast<float>(rsVoxExtendedScore[k]);
    }
    const float nnCountF = static_cast<float>(nnVoxelCount);
    for (const uint32_t voxelIndex : voxelsIndices) {
        const auto& dotProductList = normalsDotProducts[toIndex(voxelsPPIs_origin[voxelIndex])];
        // The unit normal of SBPA plays the role of the TMC2 normal (see getParentPpi): its dot products are -1, 0 or 1
        const float normalWeight = voxelsHaveUnitNormal[voxelIndex] ? nnCountF : 0.0F;
        float scoreMax2 = weightedScoreSmooth[0] + normalWeight * static_cast<float>(dotProductList[0]);
        size_t PPIscoreMax = 0;
        for (size_t k = 1; k < projectionPlaneOrientations.size(); ++k) {
            const float score2 = weightedScoreSmooth[k] + normalWeight * static_cast<float>(dotProductList[k]);
            if (score2 > scoreMax2) {
                scoreMax2 = score2;
                PPIscoreMax = k;
            }
        }
        voxelsPPIs[voxelIndex] = toPPI(PPIscoreMax);
    }
}
/// Builds, for each rsVoxel, its neighbor rsVoxels (smoothing), IDEV candidates and LPS propagation neighbors, and the weight
/// lambda / number of neighbor voxels.
/// TMC2 equivalent: computeAdjacencyInfoInRadius and the weight / adjDEV pre-processing of PCCPatchSegmenter3::refineSegmentationGridBased.
/// Differences from TMC2: neighbors come from a squared-distance LUT (index d = squared distance d + 1, the rsVoxel itself excluded)
/// up to refineSegmentationMaxNNVoxelDistanceLUT, with no cap on the voxel count; TMC2 uses a radius search with the squared radius
/// searchRadiusRefineSegmentation >> voxDimShift (cell itself included), truncated once maxNNCountRefineSegmentation points are reached.
// Unified neighbor and adjacency list builder for both Normal-Based and SBPA Refine Segmentation.
// Builds a single flat neighbor buffer with prefix counts for ADJ_List, IDEV_List, and optionally ADJList4PS.
template <typename keyType, bool isSBPA>
void buildRSNeighborLists(const std::vector<keyType>& filledRSVoxels, const std::vector<bool>& occFlagArray,
                          const robin_hood::unordered_flat_map<keyType, uint32_t>& rsVoxIdxMap, std::vector<uint32_t>& flatNeighbors,
                          std::vector<RSVoxelNeighborSpan>& neighborSpans, FlatCSR& ADJList4PS, const FlatCSR& voxelsInRSVoxels,
                          std::vector<double>* rsVoxWeightList, std::vector<size_t>* nnVoxelCountList) {
    const size_t gbdrs = p_->geoBitDepthInput - p_->geoBitDepthShiftRS;
    const size_t gbdrs2 = gbdrs * 2;
    const typeGeometryInput gridMaxAxisValue = static_cast<typeGeometryInput>((1U << gbdrs) - 1U);
    const size_t bitMask = (1U << gbdrs) - 1U;
    const size_t distanceSearch = p_->refineSegmentationMaxNNVoxelDistanceLUT;
    const size_t idevRange = p_->refineSegmentationIDEVDist;
    const bool useLPS = p_->useLPS;
    const size_t psRange = useLPS ? p_->LPSRSVoxelDistancePropagation : 0U;
    const size_t maxDist = std::max({distanceSearch, idevRange, psRange});
    // Precompute 1D coordinate offsets for all 122 shifts to fast-path interior rsVoxels
    std::array<ptrdiff_t, 122> shift1DOffsets{};
    for (size_t s = 0; s < 122; ++s) {
        const auto& sh = adjacentPointsSearchFlat[s];
        shift1DOffsets[s] =
            static_cast<ptrdiff_t>(sh[0]) + (static_cast<ptrdiff_t>(sh[1]) << gbdrs) + (static_cast<ptrdiff_t>(sh[2]) << gbdrs2);
    }
    const size_t rsVoxCount = filledRSVoxels.size();
    neighborSpans.resize(rsVoxCount);
    // Estimate average neighbors per rsVoxel to allocate flatNeighbors in a single call
    const size_t maxShiftsChecked = adjacentPointsSearchFlatOffsets[maxDist];
    const size_t estNeighborsPerRSVox = std::min<size_t>(maxShiftsChecked, std::max<size_t>(8U, maxShiftsChecked / 2U));
    flatNeighbors.clear();
    flatNeighbors.reserve(rsVoxCount * estNeighborsPerRSVox);
    if (useLPS) {
        ADJList4PS.offsets.resize(rsVoxCount + 1);
        ADJList4PS.data.clear();
        const size_t maxPSShifts = adjacentPointsSearchFlatOffsets[psRange];
        ADJList4PS.data.reserve(rsVoxCount * std::min<size_t>(maxPSShifts, std::max<size_t>(6U, maxPSShifts / 2U)));
    }
    constexpr typeGeometryInput margin = 3;
    const typeGeometryInput safeMax = (gridMaxAxisValue >= margin) ? (gridMaxAxisValue - margin) : 0;
    for (size_t rsVoxIdx = 0; rsVoxIdx < rsVoxCount; ++rsVoxIdx) {
        const size_t cur_pos_1D = filledRSVoxels[rsVoxIdx];
        const typeGeometryInput z = static_cast<typeGeometryInput>(cur_pos_1D >> gbdrs2);
        const typeGeometryInput y = static_cast<typeGeometryInput>((cur_pos_1D >> gbdrs) & bitMask);
        const typeGeometryInput x = static_cast<typeGeometryInput>(cur_pos_1D & bitMask);
        const uint32_t startOffset = static_cast<uint32_t>(flatNeighbors.size());
        if (useLPS) {
            ADJList4PS.offsets[rsVoxIdx] = static_cast<uint32_t>(ADJList4PS.data.size());
        }
        size_t nbNNVoxels = 0;
        uint8_t adjCount = 0;
        uint8_t idevCount = 0;
        uint8_t psCount = 0;
        const bool isInterior = (gridMaxAxisValue >= 2 * margin) && (x >= margin && x <= safeMax) && (y >= margin && y <= safeMax) &&
                                (z >= margin && z <= safeMax);
        // Neighbours by increasing squared distance: the shifts at squared distance d are [offsets[d - 1], offsets[d]).
        for (size_t dist = 1; dist <= maxDist; ++dist) {
            const size_t sBegin = adjacentPointsSearchFlatOffsets[dist - 1];
            const size_t sEnd = adjacentPointsSearchFlatOffsets[dist];
            if (isInterior) {
                for (size_t s = sBegin; s < sEnd; ++s) {
                    const size_t adjLocation1D = static_cast<size_t>(static_cast<ptrdiff_t>(cur_pos_1D) + shift1DOffsets[s]);
                    if (occFlagArray[adjLocation1D]) {
                        const uint32_t neighborRSVoxIdx = rsVoxIdxMap.at(static_cast<keyType>(adjLocation1D));
                        flatNeighbors.push_back(neighborRSVoxIdx);
                        if (dist <= distanceSearch) {
                            nbNNVoxels += voxelsInRSVoxels[neighborRSVoxIdx].size();
                        }
                        if (useLPS && dist <= psRange) {
                            ADJList4PS.data.push_back(neighborRSVoxIdx);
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
                    const size_t adjLocation1D = static_cast<size_t>(px) + (static_cast<size_t>(py) << gbdrs) + (static_cast<size_t>(pz) << gbdrs2);
                    if (occFlagArray[adjLocation1D]) {
                        const uint32_t neighborRSVoxIdx = rsVoxIdxMap.at(static_cast<keyType>(adjLocation1D));
                        flatNeighbors.push_back(neighborRSVoxIdx);
                        if (dist <= distanceSearch) {
                            nbNNVoxels += voxelsInRSVoxels[neighborRSVoxIdx].size();
                        }
                        if (useLPS && dist <= psRange) {
                            ADJList4PS.data.push_back(neighborRSVoxIdx);
                        }
                    }
                }
            }
            const uint8_t currentCount = static_cast<uint8_t>(flatNeighbors.size() - startOffset);
            if (dist == distanceSearch) adjCount = currentCount;
            if (dist == idevRange) idevCount = currentCount;
            if (dist == psRange) psCount = currentCount;
        }
        neighborSpans[rsVoxIdx] = {startOffset, adjCount, idevCount, psCount};
        if constexpr (isSBPA) {
            (*nnVoxelCountList)[rsVoxIdx] = nbNNVoxels;
        } else {
            // An isolated rsVoxel has no neighbor, hence no smoothing term: its voxels keep the PPI of their normal. Dividing by zero
            // gave an infinite weight, and infinity times a zero score is NaN, so every score compared false and the PPI became 0.
            (*rsVoxWeightList)[rsVoxIdx] = nbNNVoxels == 0 ? 0.0 : p_->refineSegmentationLambda / static_cast<double>(nbNNVoxels);
        }
    }
    if (useLPS) {
        ADJList4PS.offsets[rsVoxCount] = static_cast<uint32_t>(ADJList4PS.data.size());
    }
}
}  // end anonymous namespace

/// Initial PPI of each voxel: the projection plane whose orientation has the largest dot product with the voxel normal.
/// TMC2 equivalent: PCCPatchSegmenter3::initialSegmentation (PCCPatchSegmenter.cpp).
/// uvgVPCCenc does not implement TMC2 enhancedPP (enhanced projection plane weights).
// TODO(lf): check if the initial segmentation can be done inside the precomputation of the refineSegmentation
// TODO(lf): use auto& : ... everywhere instead of for loop (and try avoiding using pointCount or size())
void PatchGeneration::initialSegmentation(std::vector<PPI>& voxelsPPIs, const std::vector<uvgutils::VectorN<double, 3>>& voxelsNormals,
                                          const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& voxelsGeometry, const size_t& frameId) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION", "Initial segmentation of frame " + std::to_string(frameId) + "\n");
    for (size_t voxelIndex = 0; voxelIndex < voxelsPPIs.size(); ++voxelIndex) {
        const uvgutils::VectorN<double, 3>& voxelNormal = voxelsNormals[voxelIndex];

        size_t ppi = 0;  // TODO(lf): check if we don't call too many time array element in other for loops and use temp value like here
        double bestScore = dotProduct(voxelNormal, projectionPlaneOrientations[0]);
        for (size_t ppIndex = 1; ppIndex < projectionPlaneOrientations.size(); ++ppIndex) {
            const double score = dotProduct(voxelNormal, projectionPlaneOrientations[ppIndex]);
            if (score > bestScore) {
                bestScore = score;
                ppi = ppIndex;
            }
        }
        voxelsPPIs[voxelIndex] = toPPI(ppi);
    }

    if (p_->exportIntermediateFiles) {
        FileExport::exportPointCloudInitialSegmentation(frame_, voxelsGeometry, voxelsPPIs);
    }
}

/*
== Refine segmentation doc ==

Ref : V-PCC codec / TMC2 description -> ISO/IEC JTC 1/SC 29/WG 7 N00100

Naming: points, voxels and rsVoxels, see the naming section in patchGeneration.hpp.

All voxels have a PPI (Plane Projection Index) when the refine segmentation occurs.
The voxels are segmented by a grid. Each voxel inside an rsVoxel is associated with the center of the rsVoxel.
This grid-based segmentation can be seen as a second voxelization, coarser than the first one.

The whole grid is composed of filled rsVoxels and empty rsVoxels, whether there are voxels inside or not.
Nearly all rsVoxels of the grid are empty.

Filled rsVoxels are classified into three groups named DE-V, NE-V and IDE-V.

We call an rsVoxel containing voxels which have the same PPI an Uppi-V (uniform PPI distribution). We can say that the PPI of this rsVoxel
is the one of the voxels inside it. Most of the filled rsVoxels are Uppi-V.

If an Uppi-V is only surrounded (Nearest Neighbors) by rsVoxels that are all Uppi-V and if they all share the same PPI, then it is
classified as NE-V (No Edge Voxel). Thus, a NE-V is not located at a patch border. It is not taken into consideration during the
iterative process of the refine segmentation. This leads to an important performance gain.

If an Uppi-V has a PPI which is not uniform compared to the surrounding rsVoxels, it is denoted as IDE-V (Indirect Edge Voxel).
IDE-V rsVoxels are located near patch borders.

DE-V (Direct Edge Voxel) are rsVoxels with PPI variations among their voxels. They can contain either a single voxel (S-DE) or multiple
voxels (M-DE). The former is usually an isolated voxel, and the latter indicates the presence of a surface.


The refineSegmentation is compatible with the Lightweight Patch Segmentation algorithm.
It performs exactly the same as the reference Refine Segmentation but now produce data for LPS.

*/

/// Grid-based refine segmentation of the voxel PPIs, with the edge rsVoxel classification. Also produces the rsVoxel data used by LPS.
/// TMC2 equivalent: PCCPatchSegmenter3::refineSegmentationGridBased (PCCPatchSegmenter.cpp), gridBasedRefineSegmentation = 1.
/// Differences from TMC2: rsVoxel size 2^(geoBitDepthShiftRS - geoBitDepthShiftVoxel) instead of voxelDimensionRefineSegmentation; the
/// rsVoxel index uses floor division instead of rounding (see rsVoxelizationWithBitArray); neighborhood from a squared-distance LUT,
/// without the rsVoxel itself and without the maxNNCountRefineSegmentation cap (see buildRSNeighborLists); IDEV range set by
/// refineSegmentationIDEVDist (see updateAdjacentRSVoxelsClass). Lambda and iteration count: refineSegmentationLambda and
/// refineSegmentationIterationCount (TMC2 lambdaRefineSegmentation and iterationCountRefineSegmentation).
// See refineSegmentation_SBPA for the optimizations tried on the iterations.
// TODO(lf): use two flags, compute one time the flag for S or M instead of checking it like the other classification
// TODO(lf): the refine segmentation voxelization (rsVoxel dim etc..) should depend on geometry bit, not on the max range
template <typename keyType>
void PatchGeneration::refineSegmentation(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame, std::vector<PPI>& voxelsPPIs,
                                         const std::vector<uvgutils::VectorN<double, 3>>& voxelsNormals,
                                         const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& voxelsGeometry, const size_t& frameId) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION", "Refine segmentation of frame " + std::to_string(frameId) + "\n");
    const size_t gbdrs = (p_->geoBitDepthInput - p_->geoBitDepthShiftRS);
    const size_t gbdrs2 = (p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2;
    const size_t gridSize = 1U << gbdrs;
    const int maxVal = gridSize - 1;

    // One boolean for each rsVoxel of the grid, indicating if an rsVoxel is filled or not //
    std::vector<bool> occFlagArray(gridSize * gridSize * gridSize, false);

    robin_hood::unordered_flat_map<keyType, uint32_t> rsVoxIdxMap;  // location1D -> index in rsVoxel list (filledRSVoxels)

    std::vector<keyType> filledRSVoxels;  // list of location1D
    // std::vector<std::vector<size_t>> voxelsInRSVoxels;  // for each rsVoxel, the list of the index of the voxels inside

    auto& voxelsInRSVoxels = *frame->voxelsInRSVoxels;
    rsVoxelizationWithBitArray<keyType>(voxelsGeometry, occFlagArray, rsVoxIdxMap, filledRSVoxels, voxelsInRSVoxels);

    const size_t rsVoxCount = filledRSVoxels.size();

    if (p_->exportStatistics) {
        stats.collectData(frame_->frameId, DataId::NumberOfVoxelsRS, rsVoxCount);
    }

    // The 1st classification is made here (+ score computation)
    auto& rsVoxAttributeList = *frame_->rsVoxAttributeList;
    rsVoxAttributeList.resize(rsVoxCount, RSVoxelAttribute());

    for (size_t rsVoxIdx = 0; rsVoxIdx < filledRSVoxels.size(); ++rsVoxIdx) {
        // Iterate through all rsVoxels to set score, classification and rsVoxel PPI //
        // First classification : NE-V or DE-V (SDE-V or MDE-V) //
        RSVoxelAttribute& rsVoxAttribute = rsVoxAttributeList[rsVoxIdx];
        if (voxelsInRSVoxels[rsVoxIdx].size() == 1) {
            // Single Direct Edge rsVoxel : One voxel in the rsVoxel //
            rsVoxAttribute.class_ = RSVoxClass::S_DIRECT_EDGE;
        }
        updateRSVoxelAttribute(rsVoxAttribute, voxelsInRSVoxels[rsVoxIdx], voxelsPPIs);
    }

    // std::vector<std::vector<size_t>> ADJ_List(rsVoxCount);  // large    // This is rsVoxNeighborsList //
    
    // auto& ADJList4PS = *frame->ADJList4PS;
    // ADJList4PS.resize(rsVoxCount);

    // std::vector<std::vector<size_t>> IDEV_List(rsVoxCount);  // small    // This is rsVoxAdjacentsList //
    // std::vector<double> rsVoxWeightList(rsVoxCount);


    auto& ADJList4PS = *frame->ADJList4PS;
    std::vector<uint32_t> flatNeighbors;
    std::vector<RSVoxelNeighborSpan> neighborSpans;
    std::vector<double> rsVoxWeightList(rsVoxCount);





    std::array<size_t, 6> rsVoxExtendedScore{0}; //TODO(lf): can be move down ?

    const size_t bitMask = (1U << gbdrs) - 1;
    const size_t distanceSearch = p_->refineSegmentationMaxNNVoxelDistanceLUT;

    // fillNeighborAndAdjacentLists<keyType>(filledRSVoxels, occFlagArray, rsVoxIdxMap, ADJ_List, IDEV_List, ADJList4PS, voxelsInRSVoxels,
                                        //   rsVoxWeightList);
    buildRSNeighborLists<keyType, false>(filledRSVoxels, occFlagArray, rsVoxIdxMap, flatNeighbors, neighborSpans,
    ADJList4PS, voxelsInRSVoxels, &rsVoxWeightList, nullptr);


    // rsVoxels whose voxels were refined during the current iteration, in increasing order.
    std::vector<uint32_t> updatedRSVoxels;
    updatedRSVoxels.reserve(rsVoxCount);
    for (size_t iter = 0; iter < p_->refineSegmentationIterationCount; ++iter) {
        for (size_t rsVoxIdx = 0; rsVoxIdx < rsVoxCount; ++rsVoxIdx) {
            const RSVoxClass& rsVoxClass = rsVoxAttributeList[rsVoxIdx].class_;
            if (rsVoxClass == RSVoxClass::NO_EDGE) {
                if (p_->exportStatistics) {
                    stats.collectData(frame_->frameId, DataId::SkippedVoxels, iter);
                }
                continue;  // This rsVoxel has been marked as NE-V before the current iteration //
            }

            // rsVoxExtendedScore.fill(0);
            // computeExtendedScore(rsVoxExtendedScore, ADJ_List[rsVoxIdx], rsVoxAttributeList);
            // updateAdjacentRSVoxelsClass(rsVoxAttributeList, rsVoxExtendedScore, IDEV_List[rsVoxIdx]);

            const RSVoxelNeighborSpan span = neighborSpans[rsVoxIdx];
            const std::span<const uint32_t> adjSpan(flatNeighbors.data() + span.offset, span.adjCount);
            const std::span<const uint32_t> idevSpan(flatNeighbors.data() + span.offset, span.idevCount);
            computeExtendedScore(rsVoxExtendedScore, adjSpan, rsVoxAttributeList);
            updateAdjacentRSVoxelsClass(rsVoxAttributeList, rsVoxExtendedScore, idevSpan);            

            if (checkNEV(rsVoxClass, rsVoxAttributeList[rsVoxIdx].ppi_, rsVoxExtendedScore)) {
                continue;  // The current iteration found that this rsVoxel is NE-V //
            }

            // The rsVoxel is not NE-V, so it is D-EV or IDE-V and its voxels PPI can be refined //
            if (p_->exportStatistics) {
                // The refinement only changes the PPIs of the voxels of this rsVoxel: only they are compared.
                const std::span<const uint32_t> voxelsInRSVox = voxelsInRSVoxels[rsVoxIdx];
                std::vector<PPI> previousVoxelsPPI;
                previousVoxelsPPI.reserve(voxelsInRSVox.size());
                for (const uint32_t voxelIndex : voxelsInRSVox) {
                    previousVoxelsPPI.push_back(voxelsPPIs[voxelIndex]);
                }
                refineVoxelsPPIs(voxelsPPIs, voxelsNormals, voxelsInRSVox, rsVoxWeightList[rsVoxIdx], rsVoxExtendedScore);
                updatedRSVoxels.push_back(static_cast<uint32_t>(rsVoxIdx));
                for (size_t i = 0; i < voxelsInRSVox.size(); ++i) {
                    if (previousVoxelsPPI[i] != voxelsPPIs[voxelsInRSVox[i]]) {
                        stats.collectData(frame_->frameId, DataId::PpiChange, iter);
                    }
                }
            } else {
                refineVoxelsPPIs(voxelsPPIs, voxelsNormals, voxelsInRSVoxels[rsVoxIdx], rsVoxWeightList[rsVoxIdx], rsVoxExtendedScore);
                updatedRSVoxels.push_back(static_cast<uint32_t>(rsVoxIdx));
            }

            if (p_->exportStatistics) {
                for (size_t i = 0; i < voxelsInRSVoxels[rsVoxIdx].size(); ++i) {
                    stats.collectData(frame_->frameId, DataId::ScoreComputations, iter);
                }
                switch (rsVoxAttributeList[rsVoxIdx].class_) {
                    case RSVoxClass::NO_EDGE:
                        stats.collectData(frame_->frameId, DataId::NoEdge_R, iter);
                        break;
                    case RSVoxClass::INDIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::IndirectEdge_R, iter);
                        break;
                    case RSVoxClass::S_DIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::SingleEdge_R, iter);
                        break;
                    case RSVoxClass::M_DIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::MultiEdge_R, iter);
                        break;
                }
            }
        }

        // Update rsVoxel classification and scores if voxels PPI inside have changed during the iteration //
        for (const uint32_t rsVoxIdx : updatedRSVoxels) {
            std::fill(rsVoxAttributeList[rsVoxIdx].score_.begin(), rsVoxAttributeList[rsVoxIdx].score_.end(), 0);
            updateRSVoxelAttribute(rsVoxAttributeList[rsVoxIdx], voxelsInRSVoxels[rsVoxIdx], voxelsPPIs);
        }
        updatedRSVoxels.clear();

        // Compute de number of changes of classification
        if (p_->exportStatistics) {
            for (auto& voxel : rsVoxAttributeList) {
                RSVoxClass VC = voxel.class_;
                switch (VC) {
                    case RSVoxClass::NO_EDGE:
                        stats.collectData(frame_->frameId, DataId::NoEdge, iter);
                        break;
                    case RSVoxClass::INDIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::IndirectEdge, iter);
                        break;
                    case RSVoxClass::S_DIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::SingleEdge, iter);
                        break;
                    case RSVoxClass::M_DIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::MultiEdge, iter);
                        break;
                }
            }
        }
    }
    if (p_->exportIntermediateFiles) {
        FileExport::exportPointCloudRefineSegmentation(frame_, voxelsGeometry, voxelsPPIs);
    }
}

template void PatchGeneration::refineSegmentation<uint16_t>(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
                                                            std::vector<PPI>& voxelsPPIs,
                                                            const std::vector<uvgutils::VectorN<double, 3>>& voxelsNormals,
                                                            const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& voxelsGeometry,
                                                            const size_t& frameId);

template void PatchGeneration::refineSegmentation<uint32_t>(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
                                                            std::vector<PPI>& voxelsPPIs,
                                                            const std::vector<uvgutils::VectorN<double, 3>>& voxelsNormals,
                                                            const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& voxelsGeometry,
                                                            const size_t& frameId);

template void PatchGeneration::refineSegmentation<uint64_t>(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
                                                            std::vector<PPI>& voxelsPPIs,
                                                            const std::vector<uvgutils::VectorN<double, 3>>& voxelsNormals,
                                                            const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& voxelsGeometry,
                                                            const size_t& frameId);

///////////////////////////////////////////
///// REFINE SEGMENTATION FOR SLICING /////
///////////////////////////////////////////

/// Refine segmentation of the SBPA voxel PPIs, without estimated normals.
/// TMC2 equivalent: none (SBPA variant of PCCPatchSegmenter3::refineSegmentationGridBased).
// Tried for both refine segmentations, not kept:
// - Stopping the iterations once one changes nothing (exact): it never happens, some voxels change their PPI up to the last iteration.
// - Stopping once the state alternates between two states (voxels switching between two PPIs, exact by keeping the state of the final
//   parity): it never happens either, the changing voxels drift instead of alternating.
// - Stopping once the number of voxels that changed their PPI in an iteration falls under a threshold (changes the bitstream): the bitstream
//   grows and the encoding is barely faster, the iterations being a small part of the encoding time once spread over the threads.
// - Iterating over the active rsVoxels only: the scan of the inactive rsVoxels is cheap compared with the sums over the neighbors, and an exact
//   list of the active rsVoxels must be updated within the iteration, as the classes of the neighbors change during it.
// Kept: compact rsVoxel attributes (32-bit scores) and the list of the refined rsVoxels instead of a flag on every rsVoxel, which make the
// iterations faster.
template <typename keyType>
void PatchGeneration::refineSegmentation_SBPA(std::vector<PPI>& voxelsPPIs, const std::vector<bool>& voxelsHaveUnitNormal,
                                              const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& voxelsGeometry,
                                              const size_t& frameId) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION", "Refine segmentation of frame " + std::to_string(frameId) + "\n");

    const size_t gbdrs = (p_->geoBitDepthInput - p_->geoBitDepthShiftRS);
    const size_t gbdrs2 = (p_->geoBitDepthInput - p_->geoBitDepthShiftRS) * 2;
    const size_t gridSize = 1U << gbdrs;
    const int maxVal = gridSize - 1;

    // One boolean for each rsVoxel of the grid, indicating if an rsVoxel is filled or not //
    std::vector<bool> occFlagArray(gridSize * gridSize * gridSize, false);

    robin_hood::unordered_flat_map<keyType, uint32_t> rsVoxIdxMap;  // location1D -> index in rsVoxel list (filledRSVoxels)

    std::vector<keyType> filledRSVoxels;  // list of location1D
    // std::vector<std::vector<size_t>> voxelsInRSVoxels;  // for each rsVoxel, the list of the index of the voxels inside

    auto& voxelsInRSVoxels = *frame_->voxelsInRSVoxels;
    rsVoxelizationWithBitArray<keyType>(voxelsGeometry, occFlagArray, rsVoxIdxMap, filledRSVoxels, voxelsInRSVoxels);

    const size_t rsVoxCount = filledRSVoxels.size();

    if (p_->exportStatistics) {
        stats.collectData(frame_->frameId, DataId::NumberOfVoxelsRS, rsVoxCount);
    }

    // The 1st classification is made here (+ score computation)
    // std::vector<RSVoxelAttribute> rsVoxAttributeList(rsVoxCount, RSVoxelAttribute());
    auto& rsVoxAttributeList = *frame_->rsVoxAttributeList;
    rsVoxAttributeList.resize(rsVoxCount, RSVoxelAttribute());

    for (size_t rsVoxIdx = 0; rsVoxIdx < rsVoxCount; ++rsVoxIdx) {
        // Iterate through all rsVoxels to set score, classification and rsVoxel PPI
        // First classification : NE-V or DE-V (SDE-V or MDE-V)
        RSVoxelAttribute& rsVoxAttribute = rsVoxAttributeList[rsVoxIdx];
        if (voxelsInRSVoxels[rsVoxIdx].size() == 1) {
            // Single Direct Edge rsVoxel : One voxel in the rsVoxel
            rsVoxAttribute.class_ = RSVoxClass::S_DIRECT_EDGE;
        }
        updateRSVoxelAttribute(rsVoxAttribute, voxelsInRSVoxels[rsVoxIdx], voxelsPPIs);
    }

    // const std::vector<PPI> voxelsPPIs_O = voxelsPPIs;
    // std::vector<std::vector<size_t>> ADJ_List(rsVoxCount);  // large    // This is rsVoxNeighborsList



    const std::vector<PPI> voxelsPPIs_O = voxelsPPIs;
    auto& ADJList4PS = *frame_->ADJList4PS;
    std::vector<uint32_t> flatNeighbors;
    std::vector<RSVoxelNeighborSpan> neighborSpans;
    std::vector<size_t> nnVoxelCountList(rsVoxCount);

    // auto& ADJList4PS = *frame_->ADJList4PS;
    // ADJList4PS.resize(rsVoxCount);

    // std::vector<std::vector<size_t>> IDEV_List(rsVoxCount);  // small    // This is rsVoxAdjacentsList
    // std::vector<size_t> nnVoxelCountList(rsVoxCount);



    std::array<size_t, 6> rsVoxExtendedScore{0}; //TODO(lf): can be moved down?

    const size_t bitMask = (1U << gbdrs) - 1;
    const size_t distanceSearch = p_->refineSegmentationMaxNNVoxelDistanceLUT;

    // fillNeighborAndAdjacentLists_SBPA<keyType>(filledRSVoxels, occFlagArray, rsVoxIdxMap, ADJ_List, IDEV_List, ADJList4PS, voxelsInRSVoxels,
    //                                            nnVoxelCountList);


    buildRSNeighborLists<keyType, true>(filledRSVoxels, occFlagArray, rsVoxIdxMap, flatNeighbors, neighborSpans,
    ADJList4PS, voxelsInRSVoxels, nullptr, &nnVoxelCountList);



    // rsVoxels whose voxels were refined during the current iteration, in increasing order.
    std::vector<uint32_t> updatedRSVoxels;
    updatedRSVoxels.reserve(rsVoxCount);
    for (size_t iter = 0; iter < p_->refineSegmentationIterationCount; ++iter) {
        for (size_t rsVoxIdx = 0; rsVoxIdx < rsVoxCount; ++rsVoxIdx) {
            const RSVoxClass& rsVoxClass = rsVoxAttributeList[rsVoxIdx].class_;
            if (rsVoxClass == RSVoxClass::NO_EDGE) {
                if (p_->exportStatistics) {
                    stats.collectData(frame_->frameId, DataId::SkippedVoxels, iter);
                }
                continue;  // This rsVoxel has been marked as NE-V before the current iteration //
            }

            // rsVoxExtendedScore.fill(0);
            // computeExtendedScore(rsVoxExtendedScore, ADJ_List[rsVoxIdx], rsVoxAttributeList);
            // updateAdjacentRSVoxelsClass(rsVoxAttributeList, rsVoxExtendedScore, IDEV_List[rsVoxIdx]);
            const RSVoxelNeighborSpan span = neighborSpans[rsVoxIdx];
            const std::span<const uint32_t> adjSpan(flatNeighbors.data() + span.offset, span.adjCount);
            const std::span<const uint32_t> idevSpan(flatNeighbors.data() + span.offset, span.idevCount);
            // TMC2 includes the rsVoxel itself in its neighbourhood: an rsVoxel without any neighbour is smoothed with its own voxels,
            // and keeps its PPIs when they all agree. With an empty neighbourhood, every score would be 0 and its voxels would take the
            // first PPI.
            const bool isolated = adjSpan.empty();
            if (isolated) {
                for (size_t k = 0; k < 6; ++k) {
                    rsVoxExtendedScore[k] = rsVoxAttributeList[rsVoxIdx].score_[k];
                }
            } else {
                computeExtendedScore(rsVoxExtendedScore, adjSpan, rsVoxAttributeList);
            }
            updateAdjacentRSVoxelsClass(rsVoxAttributeList, rsVoxExtendedScore, idevSpan);
            const size_t nnVoxelCount = isolated ? voxelsInRSVoxels[rsVoxIdx].size() : nnVoxelCountList[rsVoxIdx];



            if (checkNEV(rsVoxClass, rsVoxAttributeList[rsVoxIdx].ppi_, rsVoxExtendedScore)) {
                continue;  // The current iteration found that this rsVoxel is NE-V //
            }

            // The rsVoxel is not NE-V, so it is D-EV or IDE-V and its voxels PPI can be refined //
            if (p_->exportStatistics) {
                // The refinement only changes the PPIs of the voxels of this rsVoxel: only they are compared.
                const std::span<const uint32_t> voxelsInRSVox = voxelsInRSVoxels[rsVoxIdx];
                std::vector<PPI> previousVoxelsPPI;
                previousVoxelsPPI.reserve(voxelsInRSVox.size());
                for (const uint32_t voxelIndex : voxelsInRSVox) {
                    previousVoxelsPPI.push_back(voxelsPPIs[voxelIndex]);
                }
                refineVoxelsPPIs_SBPA(voxelsPPIs, voxelsPPIs_O, voxelsInRSVox, voxelsHaveUnitNormal, rsVoxExtendedScore, nnVoxelCount);
                updatedRSVoxels.push_back(static_cast<uint32_t>(rsVoxIdx));
                for (size_t i = 0; i < voxelsInRSVox.size(); ++i) {
                    if (previousVoxelsPPI[i] != voxelsPPIs[voxelsInRSVox[i]]) {
                        stats.collectData(frame_->frameId, DataId::PpiChange, iter);
                    }
                }
            } else {
                refineVoxelsPPIs_SBPA(voxelsPPIs, voxelsPPIs_O, voxelsInRSVoxels[rsVoxIdx], voxelsHaveUnitNormal, rsVoxExtendedScore,
                                      nnVoxelCount);
                updatedRSVoxels.push_back(static_cast<uint32_t>(rsVoxIdx));
            }

            if (p_->exportStatistics) {
                for (size_t i = 0; i < voxelsInRSVoxels[rsVoxIdx].size(); ++i) {
                    stats.collectData(frame_->frameId, DataId::ScoreComputations, iter);
                }
                switch (rsVoxAttributeList[rsVoxIdx].class_) {
                    case RSVoxClass::NO_EDGE:
                        stats.collectData(frame_->frameId, DataId::NoEdge_R, iter);
                        break;
                    case RSVoxClass::INDIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::IndirectEdge_R, iter);
                        break;
                    case RSVoxClass::S_DIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::SingleEdge_R, iter);
                        break;
                    case RSVoxClass::M_DIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::MultiEdge_R, iter);
                        break;
                }
            }
        }

        // Update rsVoxel classification and scores if voxels PPI inside have changed during the iteration //
        for (const uint32_t rsVoxIdx : updatedRSVoxels) {
            std::fill(rsVoxAttributeList[rsVoxIdx].score_.begin(), rsVoxAttributeList[rsVoxIdx].score_.end(), 0);
            updateRSVoxelAttribute(rsVoxAttributeList[rsVoxIdx], voxelsInRSVoxels[rsVoxIdx], voxelsPPIs);
        }
        updatedRSVoxels.clear();

        // Compute de number of changes of classification
        if (p_->exportStatistics) {
            for (auto& voxel : rsVoxAttributeList) {
                RSVoxClass VC = voxel.class_;
                switch (VC) {
                    case RSVoxClass::NO_EDGE:
                        stats.collectData(frame_->frameId, DataId::NoEdge, iter);
                        break;
                    case RSVoxClass::INDIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::IndirectEdge, iter);
                        break;
                    case RSVoxClass::S_DIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::SingleEdge, iter);
                        break;
                    case RSVoxClass::M_DIRECT_EDGE:
                        stats.collectData(frame_->frameId, DataId::MultiEdge, iter);
                        break;
                }
            }
        }
    }

    if (p_->exportIntermediateFiles) {
        FileExport::exportPointCloudRefineSegmentation(frame_, voxelsGeometry, voxelsPPIs);
    }
}

template void PatchGeneration::refineSegmentation_SBPA<uint16_t>(std::vector<PPI>& voxelsPPIs, const std::vector<bool>& voxelsHaveUnitNormal,
                                                                 const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& voxelsGeometry,
                                                                 const size_t& frameId);

template void PatchGeneration::refineSegmentation_SBPA<uint32_t>(std::vector<PPI>& voxelsPPIs, const std::vector<bool>& voxelsHaveUnitNormal,
                                                                 const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& voxelsGeometry,
                                                                 const size_t& frameId);

template void PatchGeneration::refineSegmentation_SBPA<uint64_t>(std::vector<PPI>& voxelsPPIs, const std::vector<bool>& voxelsHaveUnitNormal,
                                                                 const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& voxelsGeometry,
                                                                 const size_t& frameId);