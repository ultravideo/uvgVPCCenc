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

/// \file Interface between uvgVPCCenc and the external nanoflann library.

#include "kdTree.hpp"


KdTree::KdTree(const size_t& kdTreeMaxLeafSize, const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry)
    : index_(std::make_unique<nanoflannAdaptorType>(3 /*dim*/, pointsGeometry, kdTreeMaxLeafSize /* max leaf */)) {}

/// k nearest neighbors of a point, sorted by increasing distance.
/// TMC2 equivalent: PCCKdTree::search (PccLibCommon/source/PCCKdTree.cpp).
/// The query point is its own first neighbor, at distance zero (the voxel positions are unique), as in TMC2:
/// - the normal computation (computeNormal) keeps it in the covariance, as PCCNormalsGenerator3::computeNormal;
/// - the normal orientation (addNeighborsSeed, addNeighbors) starts at the second neighbor, which needs the results sorted.
/// nanoflann returns squared Euclidean distances (metric_L2_Simple): integers here, the coordinates being integers, but stored as doubles,
/// the distance type of nanoflannAdaptorType. They are not used.
void KdTree::knn(const uvgutils::VectorN<typeGeometryInput, 3>& queryPoint, const size_t nnCount,
                 std::vector<size_t>& nnIndices) const {
    std::vector<double> out_dists_sqr(nnCount);
    nanoflann::KNNResultSet<double, size_t, size_t> resultSet(nnCount);
    resultSet.init(nnIndices.data(), out_dists_sqr.data());
    const double queryPointDouble[3] = {static_cast<double>(queryPoint[0]), static_cast<double>(queryPoint[1]),
                                        static_cast<double>(queryPoint[2])};
    index_->index->findNeighbors(resultSet, queryPointDouble);
}

