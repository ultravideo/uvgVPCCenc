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

/// \file Entry point for the whole patch generation process.

#include "patchGeneration.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include "kdTree.hpp"
#include "utils/constants.hpp"
#include "utils/parameters.hpp"
#include "utilsPatchGeneration.hpp"
#include "uvgutils/log.hpp"
#include "uvgutils/utils.hpp"
#include "utils/types.hpp"
#include "utils/statsCollector.hpp"

using namespace uvgvpcc_enc;

// lf : This applyVoxelsDataToPoints function is done in the other direction in TMC2 -> Iterating over the input points, computing the related
// voxel coords and finding the voxel PPI through a map(voxelCoord, voxelPPI)
namespace {

/// kNN list of every voxel (query voxel first), shared by the normal computation and the normal orientation.
/// TMC2 equivalent: PCCKdTree::search calls inside PCCNormalsGenerator3::computeNormal and addNeighbors (PCCNormalsGenerator.cpp).
// TODO(lf): nearestNeighborCount should be static
void computePointsNNList(std::vector<std::vector<size_t>>& voxelsNNList,
                                          const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry, const size_t& nnCount) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION", "computePointsNNList.\n");
    if (pointsGeometry.empty()) {
        // The kd-tree adaptor reads the first point to build the tree: an empty frame has no neighbor list to compute.
        return;
    }

    KdTree const kdTree(p_->kdTreeMaxLeafSize, pointsGeometry);

    // Iterate over all points and find their k Nearest Neighbors //
    // const size_t nearestNeighborCount = std::max(normalComputationKnnCount_, normalOrientationKnnCount_);
    voxelsNNList.resize(pointsGeometry.size(), std::vector<size_t>(nnCount));

    for (size_t ptIndex = 0; ptIndex < pointsGeometry.size(); ++ptIndex) {
        kdTree.knn(pointsGeometry[ptIndex], nnCount, voxelsNNList[ptIndex]);
    }
}

/// Gives each point the PPI of its voxel.
/// TMC2 equivalent: PCCPatchSegmenter3::applyVoxelsDataToPoints (PCCPatchSegmenter.cpp), used when gridBasedSegmentation = 1.
inline void applyVoxelsDataToPoints(const std::vector<PPI>& voxelsPPIs, std::vector<PPI>& pointsPPIs,
                                    const std::vector<typeVoxelId>& pointsIdToVoxelId) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION", "Apply voxel data to points.\n");    
    for (size_t pointIndex = 0; pointIndex < pointsIdToVoxelId.size(); ++pointIndex) {
        pointsPPIs[pointIndex] = voxelsPPIs[pointsIdToVoxelId[pointIndex]];
    }
}
}  // anonymous namespace

PatchGeneration::PatchGeneration(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frameInput) : frame_(frameInput) {}

/// Patch generation of one frame: Morton sort, voxelization, PPI attribution (SBPA or normals + initial + refine segmentation) and
/// patch segmentation (LPS or reference), then patch sorting by size.
/// TMC2 equivalent: PCCEncoder::generateSegments / PCCPatchSegmenter3::compute (PCCPatchSegmenter.cpp).
/// Differences from TMC2: the points are sorted in Morton order first; SBPA and LPS have no TMC2 equivalent. uvgVPCCenc does not
/// implement TMC2 enhancedPP (enhanced projection plane weights).
// NOLINTNEXTLINE(performance-unnecessary-value-param) : lf Need copy for shared pointer
void PatchGeneration::generateFramePatches(std::shared_ptr<uvgvpcc_enc::FrameContext> frame) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION",
                                                     "Generate patches for frame " + std::to_string(frame->frameId) + ".\n");

    PatchGeneration patchGenerator(frame);

    if(p_->exportStatistics){
        // First occurence of the StatCollector for each frame
        stats.init(frame->frameId);
        stats.collectData(frame->frameId, DataId::NumberOfPoints, frame->pointsGeometry.size());
    }

    sortPointsInMortonOrder(frame->pointsGeometry, frame->pointsAttribute, p_->geoBitDepthInput);

    // Voxelization //
    assert(p_->geoBitDepthShiftVoxel <= p_->geoBitDepthInput);
    const bool useVoxelization = 0U != p_->geoBitDepthShiftVoxel;

    auto& pointsIdToVoxelId = *frame->pointsIdToVoxelId;
    if (useVoxelization) {
        const size_t gbdVox = p_->geoBitDepthInput - p_->geoBitDepthShiftVoxel;
        voxelization(frame->pointsGeometry, *frame->voxelsGeometry, pointsIdToVoxelId, p_->geoBitDepthInput, gbdVox);
    }
    const auto& voxelsGeometry = useVoxelization ? *frame->voxelsGeometry : frame->pointsGeometry;

    if(p_->exportStatistics){
        stats.collectData(frame->frameId, DataId::NumberOfVoxels, voxelsGeometry.size());
    }

    auto& voxelsPPIs = *frame->voxelsPPIs;
    voxelsPPIs.resize(voxelsGeometry.size(),PPI::notAssigned);
    if (p_->useSBPA) {
        const size_t pointCount = voxelsGeometry.size();
        if(pointCount <= std::numeric_limits<std::uint16_t>::max()) {
            patchGenerator.sliceBasedPPIAttribution<uint16_t>(frame, voxelsGeometry, voxelsPPIs);
        } else if (pointCount <= std::numeric_limits<std::uint32_t>::max()) {
            patchGenerator.sliceBasedPPIAttribution<uint32_t>(frame, voxelsGeometry, voxelsPPIs);
        } else if (pointCount <= std::numeric_limits<std::uint64_t>::max()) {
            patchGenerator.sliceBasedPPIAttribution<uint64_t>(frame, voxelsGeometry, voxelsPPIs);
        } else {
            assert(false);
        }
    } else {
        // kdtree init and knn searches //
        std::vector<std::vector<size_t>> voxelsNNList;
        computePointsNNList(voxelsNNList, voxelsGeometry, std::max(p_->normalComputationKnnCount, p_->normalOrientationKnnCount));

        // Normal computation & orientation //
        std::vector<uvgutils::VectorN<double, 3>> voxelsNormals(voxelsGeometry.size());
        patchGenerator.computeNormals(voxelsNormals, voxelsGeometry, voxelsNNList);
        patchGenerator.orientNormals(voxelsNormals, voxelsGeometry, voxelsNNList);

        // Projection Plane Index Segmentation //
        patchGenerator.initialSegmentation(voxelsPPIs, voxelsNormals, voxelsGeometry, frame->frameId);
        const size_t gbdrs = p_->geoBitDepthInput - p_->geoBitDepthShiftRS;
        if(3*gbdrs <= 16) {
            patchGenerator.refineSegmentation<uint16_t>(frame, voxelsPPIs, voxelsNormals, voxelsGeometry, frame->frameId);
        } else if (3*gbdrs <= 32) {
            patchGenerator.refineSegmentation<uint32_t>(frame, voxelsPPIs, voxelsNormals, voxelsGeometry, frame->frameId);
        } else if (3*gbdrs <= 64) {
            patchGenerator.refineSegmentation<uint64_t>(frame, voxelsPPIs, voxelsNormals, voxelsGeometry, frame->frameId);
        } else {
            assert(false);
        }
    }

    // TODO(lf): Discard the child points (make sure that nothing iterates up to the size of voxelsPPIs)

    // Patch segmentation //
    // keyType is for location1D, which concatenate X, Y and Z coordinates in one number.
    if(p_->useLPS) {
        const size_t gbd3 = 3*p_->geoBitDepthInput;
        if(gbd3 <= 16) {
            patchGenerator.patchSegmentationLPS<uint16_t>(frame, voxelsPPIs, pointsIdToVoxelId, useVoxelization);
        } else if (gbd3 <= 32) {
            patchGenerator.patchSegmentationLPS<uint32_t>(frame, voxelsPPIs, pointsIdToVoxelId, useVoxelization);
        } else if (gbd3 <= 64) {
            patchGenerator.patchSegmentationLPS<uint64_t>(frame, voxelsPPIs, pointsIdToVoxelId, useVoxelization);
        } else {
            assert(false);
        }
    } else {

        // "De-voxelization"
        if (useVoxelization) {
            frame->pointsPPIs->resize(frame->pointsGeometry.size());
            applyVoxelsDataToPoints(voxelsPPIs, *frame->pointsPPIs, pointsIdToVoxelId);
        }
        const auto& pointsPPIs = useVoxelization ? *frame->pointsPPIs : voxelsPPIs;

        const size_t gbd3 = 3*p_->geoBitDepthInput;
        if(gbd3 <= 16) {
            patchGenerator.patchSegmentation<uint16_t>(pointsPPIs);
        } else if (gbd3 <= 32) {
            patchGenerator.patchSegmentation<uint32_t>(pointsPPIs);
        } else if (gbd3 <= 64) {
            patchGenerator.patchSegmentation<uint64_t>(pointsPPIs);
        } else {
            assert(false);
        }
    }

    // Early memory release //
    std::vector<uvgutils::VectorN<typeGeometryInput, 3>>().swap(frame->pointsGeometry);
    std::vector<size_t>().swap(*frame->voxChildIdToVoxParentId);

    std::vector<size_t>().swap(*frame->parentVoxelIdToVoxelId);     
    frame->ADJList4PS->releaseMemory();
    std::vector<RSVoxelAttribute>().swap(*frame->rsVoxAttributeList);
    frame->voxelsInRSVoxels->releaseMemory();

    std::vector<uvgutils::VectorN<typeGeometryInput, 3>>().swap(*frame->voxelsGeometry);
    std::vector<typeVoxelId>().swap(*frame->pointsIdToVoxelId);
    std::vector<PPI>().swap(*frame->voxelsPPIs);
    std::vector<PPI>().swap(*frame->pointsPPIs);



    if(p_->exportStatistics){
        stats.collectData(frame->frameId, DataId::NumberOfPatches, (*frame->patchList).size());
    }

    // Sort patches //
    // Sort patches from the biggest to the smallest //
    // Notice that after this sorting, the patch Id does not correspond to the position of the patch in the frame.patchList
    std::sort((*frame->patchList).begin(), (*frame->patchList).end(), [](const uvgvpcc_enc::Patch& patchA, const uvgvpcc_enc::Patch& patchB) {
        return uvgvpcc_enc::isPackedBefore(patchA.widthInPixel_, patchA.heightInPixel_, patchA.patchIndex_,
                                           patchB.widthInPixel_, patchB.heightInPixel_, patchB.patchIndex_);
    });


    // TODO(lf): try using noexcept to improve performance
}
