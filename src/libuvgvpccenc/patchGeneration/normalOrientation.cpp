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

/// \file Entry point for orienting the normals of a point cloud frame.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <queue>
#include <string>
#include <vector>

#include "utils/fileExport.hpp"
#include "utils/parameters.hpp"
#include "utilsPatchGeneration.hpp"
#include "uvgutils/log.hpp"
#include "uvgutils/utils.hpp"
#include "utils/types.hpp"
#include "patchGeneration.hpp"

using namespace uvgvpcc_enc;

/// Edge of the normal orientation spanning tree, weighted by |n_start . n_end|.
/// TMC2 equivalent: PCCNormalsGenerator3::PCCWeightedEdge (PCCNormalsGenerator.h), same ordering.
struct WeightedEdge {
    double weight_;
    size_t start_;  // index in the arrays of orientNormals (normals, voxelsGeometry): a voxel, or a point without voxelization
    size_t end_;

    explicit WeightedEdge(double w, size_t s, size_t e) : weight_(w), start_(s), end_(e) {};

    bool operator<(const WeightedEdge& rhs) const {
        // Ties broken by the voxel indices, as TMC2: the order of the edges of equal weight sets which voxel orients which.
        if (weight_ == rhs.weight_) {
            return start_ == rhs.start_ ? end_ < rhs.end_ : start_ < rhs.start_;
        }
        return weight_ < rhs.weight_;
    }
};

namespace {
/// Pushes the edges toward the unvisited neighbors of a seed voxel and accumulates the normals of its visited neighbors.
/// TMC2 equivalent: PCCNormalsGenerator3::addNeighbors (PCCNormalsGenerator.cpp), call made for a new seed.
/// Differences from TMC2: the query voxel is skipped as the first kNN result, TMC2 skips it by index comparison. No index check is
/// needed here: the voxel positions are unique (voxelization merges duplicates, and the input frames have none), so the kNN search
/// always returns the query voxel first, at distance zero.
void addNeighborsSeed(const std::vector<uvgutils::VectorN<double, 3>>& normals, const size_t currentIdx,
                      const std::vector<std::vector<size_t>>& voxelsNNList, uvgutils::VectorN<double, 3>& accumulatedNormals,
                      size_t& numberOfNormals, const size_t nnCount, const std::vector<bool>& visited,
                      std::priority_queue<WeightedEdge>& edges) {
    // The first kNN result is the query voxel itself (unique positions), already visited at this moment.
    const auto& neighbors = voxelsNNList[currentIdx];
    for (size_t i = 1; i < nnCount; ++i) {
        const size_t index = neighbors[i];
        if (visited[index]) {
            accumulatedNormals += normals[index];
            ++numberOfNormals;
        } else {
            edges.emplace(fabs(dotProduct(normals[currentIdx], normals[index])), currentIdx, index);
        }
    }
}

/// Pushes the edges toward the unvisited neighbors of a voxel during the spanning tree propagation.
/// TMC2 equivalent: PCCNormalsGenerator3::addNeighbors (PCCNormalsGenerator.cpp), call made in the propagation loop.
void addNeighbors(const std::vector<uvgutils::VectorN<double, 3>>& normals, const size_t currentIdx,
                  const std::vector<std::vector<size_t>>& voxelsNNList, const size_t nnCount, const std::vector<bool>& visited,
                  std::priority_queue<WeightedEdge>& edges) {
    // The first kNN result is the query voxel itself (unique positions), already visited when this function is called.
    for (size_t i = 1; i < nnCount; ++i) {
        size_t const index = voxelsNNList[currentIdx][i];
        if (!visited[index]) {
            edges.emplace(fabs(dotProduct(normals[currentIdx], normals[index])), currentIdx, index);
        }
    }
}
}  // anonymous namespace

/// Orients the normals consistently by propagation along a maximum spanning tree (largest |n_i . n_j| first).
/// TMC2 equivalent: PCCNormalsGenerator3::orientNormals (PCCNormalsGenerator.cpp), PCC_NORMALS_GENERATOR_ORIENTATION_SPANNING_TREE
/// (normalOrientation 1).
/// Differences from TMC2: a seed without visited neighbor is always oriented toward the view point (0,0,0), while TMC2 uses the
/// normal of the previous point index for every seed but the first; no final global flip (TMC2 flips all normals when more than half
/// point away from the view point); the voxels are visited in Morton order (TMC2: input point order).
void PatchGeneration::orientNormals(std::vector<uvgutils::VectorN<double, 3>>& normals,
                   const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& voxelsGeometry,
                   const std::vector<std::vector<size_t>>& voxelsNNList) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION",
                                                     "Normal orientation of frame " + std::to_string(frame_->frameId) + "\n");

    std::vector<bool> visited(voxelsGeometry.size());
    std::fill(visited.begin(), visited.end(), false);
    std::priority_queue<WeightedEdge> edges;
    // TODO(lf): may or not be the best data structure for our case. Need some profiling.

    for (size_t ptIndex = 0; ptIndex < voxelsGeometry.size(); ++ptIndex) {
        if (visited[ptIndex]) {
            continue;
        }
        visited[ptIndex] = true;
        size_t numberOfNormals = 0;
        uvgutils::VectorN<double, 3> accumulatedNormals = {0.0, 0.0, 0.0};
        addNeighborsSeed(normals, ptIndex, voxelsNNList, accumulatedNormals, numberOfNormals, p_->normalOrientationKnnCount, visited, edges);

        if (numberOfNormals == 0U) {
            // No already visited surrounding voxels. Serve as seed. Always the first voxel. Can also be other voxels when the whole point
            // cloud is discontinued (the basketball for example)
            const uvgutils::VectorN<double, 3> viewPoint{0, 0, 0};
            accumulatedNormals = (viewPoint - voxelsGeometry[ptIndex]);
        }

        if (dotProduct(normals[ptIndex], accumulatedNormals) < 0.0) {
            normals[ptIndex] = -normals[ptIndex];
        }

        while (!edges.empty()) {
            WeightedEdge const edge = edges.top();
            edges.pop();
            size_t const current = edge.end_;
            if (!visited[current]) {
                visited[current] = true;
                if (dotProduct(normals[edge.start_], normals[current]) < 0.0) {
                    normals[current] = -normals[current];
                }
                addNeighbors(normals, current, voxelsNNList, p_->normalOrientationKnnCount, visited, edges);
            }
        }
    }

    if (p_->exportIntermediateFiles) {
        FileExport::exportPointCloudNormalOrientation(frame_, voxelsGeometry, normals);
    }
}