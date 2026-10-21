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

// TODO(lf): nearestNeighborCount should be static
void computePointsNNList(std::vector<std::vector<size_t>>& pointsNNList,
                                          const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry, const size_t& nnCount) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION", "computePointsNNList.\n");

    KdTree const kdTree(p_->kdTreeMaxLeafSize, pointsGeometry);

    // Iterate over all points and find their k Nearest Neighbors //
    // const size_t nearestNeighborCount = std::max(normalComputationKnnCount_, normalOrientationKnnCount_);
    pointsNNList.resize(pointsGeometry.size(), std::vector<size_t>(nnCount));

    for (size_t ptIndex = 0; ptIndex < pointsGeometry.size(); ++ptIndex) {
        kdTree.knn(pointsGeometry[ptIndex], nnCount, pointsNNList[ptIndex]);
    }
}

inline void applyVoxelsDataToPoints(const std::vector<size_t>& voxelsPPIs, std::vector<size_t>& pointsPPIs,
                                    const std::vector<size_t>& pointsIdToVoxelId) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION", "Apply voxel data to points.\n");    
    for (size_t pointIndex = 0; pointIndex < pointsIdToVoxelId.size(); ++pointIndex) {
        pointsPPIs[pointIndex] = voxelsPPIs[pointsIdToVoxelId[pointIndex]];
    }
}
}  // anonymous namespace

PatchGeneration::PatchGeneration(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frameInput) : frame_(frameInput) {}

// NOLINTNEXTLINE(performance-unnecessary-value-param) : lf Need copy for shared pointer
void PatchGeneration::generateFramePatches(std::shared_ptr<uvgvpcc_enc::FrameContext> frame) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION",
                                                     "Generate patches for frame " + std::to_string(frame->frameId) + ".\n");

    PatchGeneration patchGenerator(frame);

    // todo(mf): add the condition for export intermediates files
    if(p_->exportStatistics){
        // First occurence of the StatCollector for each frame
        stats.init(frame->frameId);
        stats.collectData(frame->frameId, DataId::NumberOfPoints, frame->pointsGeometry.size());
    }

    // Voxelization //
    assert(p_->geoBitDepthInput >= p_->geoBitDepthInput-p_->geoBitDepthShiftVoxel);
    const bool useVoxelization = 0U != p_->geoBitDepthShiftVoxel;

    auto& pointsIdToVoxelId = *frame->pointsIdToVoxelId;
    if (useVoxelization) {
        const size_t gbdVox = p_->geoBitDepthInput - p_->geoBitDepthShiftVoxel;
        if (3 * gbdVox <= 16) {
            voxelization<uint16_t>(frame->pointsGeometry, *frame->voxelizedPointsGeometry, pointsIdToVoxelId, p_->geoBitDepthInput, gbdVox);
        } else if (3 * gbdVox <= 32) {
            voxelization<uint32_t>(frame->pointsGeometry, *frame->voxelizedPointsGeometry, pointsIdToVoxelId, p_->geoBitDepthInput, gbdVox);
        } else if (3 * gbdVox <= 64) {
            voxelization<uint64_t>(frame->pointsGeometry, *frame->voxelizedPointsGeometry, pointsIdToVoxelId, p_->geoBitDepthInput, gbdVox);
        } else {
            assert(false);
        }
    }
    const auto& voxelizedPointsGeometry = useVoxelization ? *frame->voxelizedPointsGeometry : frame->pointsGeometry;

    if(p_->exportStatistics){
        stats.collectData(frame->frameId, DataId::NumberOfVoxels, voxelizedPointsGeometry.size());
    }

    auto& voxelsPPIs = *frame->voxelsPPIs;
    voxelsPPIs.resize(voxelizedPointsGeometry.size(),PPI_NON_ASSIGNED);
    if (p_->useSBPA) {
        const size_t pointCount = voxelizedPointsGeometry.size();
        if(pointCount <= std::numeric_limits<std::uint16_t>::max()) {
            patchGenerator.sliceBasedPPIAttribution<uint16_t>(frame, voxelizedPointsGeometry, voxelsPPIs);
        } else if (pointCount <= std::numeric_limits<std::uint32_t>::max()) {
            patchGenerator.sliceBasedPPIAttribution<uint32_t>(frame, voxelizedPointsGeometry, voxelsPPIs);
        } else if (pointCount <= std::numeric_limits<std::uint64_t>::max()) {
            patchGenerator.sliceBasedPPIAttribution<uint64_t>(frame, voxelizedPointsGeometry, voxelsPPIs);
        } else {
            assert(false);
        }
    } else {
        // kdtree init and knn searches //
        std::vector<std::vector<size_t>> pointsNNList;
        computePointsNNList(pointsNNList, voxelizedPointsGeometry, std::max(p_->normalComputationKnnCount, p_->normalOrientationKnnCount));

        // Normal computation & orientation //
        std::vector<uvgutils::VectorN<double, 3>> pointsNormal(voxelizedPointsGeometry.size());
        patchGenerator.computeNormals(pointsNormal, voxelizedPointsGeometry, pointsNNList);
        patchGenerator.orientNormals(pointsNormal, voxelizedPointsGeometry, pointsNNList);

        // Projection Plane Index Segmentation //
        patchGenerator.initialSegmentation(voxelsPPIs, pointsNormal, voxelizedPointsGeometry, frame->frameId);
        const size_t gbdrs = p_->geoBitDepthInput - p_->geoBitDepthShiftRS;
        if(3*gbdrs <= 16) {
            patchGenerator.refineSegmentation<uint16_t>(frame, voxelsPPIs, pointsNormal, voxelizedPointsGeometry, frame->frameId);
        } else if (3*gbdrs <= 32) {
            patchGenerator.refineSegmentation<uint32_t>(frame, voxelsPPIs, pointsNormal, voxelizedPointsGeometry, frame->frameId);
        } else if (3*gbdrs <= 64) {
            patchGenerator.refineSegmentation<uint64_t>(frame, voxelsPPIs, pointsNormal, voxelizedPointsGeometry, frame->frameId);
        } else {
            assert(false);
        }
    }

    // TODO(lf): Discard les points enfants ('asurer que rien n'itère à partir de voxelsPPIs size)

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

    std::vector<size_t>().swap(*frame->parentPointsIndexInPG);     
    std::vector<std::vector<size_t>>().swap(*frame->ADJList4PS);    
    std::vector<VoxelAttribute>().swap(*frame->RSvoxAttributeList);    
    std::vector<std::vector<size_t>>().swap(*frame->voxListInRSVoxels);

    std::vector<uvgutils::VectorN<typeGeometryInput, 3>>().swap(*frame->voxelizedPointsGeometry);
    std::vector<size_t>().swap(*frame->pointsIdToVoxelId);
    std::vector<size_t>().swap(*frame->voxelsPPIs);
    std::vector<size_t>().swap(*frame->pointsPPIs);



    if(p_->exportStatistics){
        stats.collectData(frame->frameId, DataId::NumberOfPatches, (*frame->patchList).size());
    }

    // Sort patches //
    // Sort patches from the biggest to the smallest // // TODO(lf): might be better to use area ?
    // Notice that after this sorting, the patch Id does not correspond to the position of the patch in the frame.patchList
    std::sort((*frame->patchList).begin(), (*frame->patchList).end(), [](const uvgvpcc_enc::Patch& patchA, const uvgvpcc_enc::Patch& patchB) {
        return std::max(patchA.widthInPixel_, patchA.heightInPixel_) > std::max(patchB.widthInPixel_, patchB.heightInPixel_);
    });


    // TODO(lf): try using noexcept to improve performance
}
