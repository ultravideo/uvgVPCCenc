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

/// \file Entry point for computing the normals of a point cloud frame.

#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "utils/fileExport.hpp"
#include "utils/parameters.hpp"
#include "uvgutils/log.hpp"
#include "uvgutils/utils.hpp"
#include "utils/types.hpp"
#include "patchGeneration.hpp"

using namespace uvgvpcc_enc;

namespace {

/// Covariance matrix of the k nearest neighbors of a voxel around their centroid, divided by (k - 1).
/// TMC2 equivalent: PCCNormalsGenerator3::computeNormal (PCCNormalsGenerator.cpp), covariance part.
void computeCovMat(std::array<uvgutils::VectorN<double, 3>, 3>& covMat, const uvgutils::VectorN<double, 3>& bary, const size_t nnCount,
                   const std::vector<size_t>& nnIndices, const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& voxelsGeometry) {
    uvgutils::VectorN<double, 3> pt;
    for (size_t i = 0; i < nnCount; ++i) {
        pt = voxelsGeometry[nnIndices[i]] - bary;

        covMat[0][0] += pt[0] * pt[0];
        covMat[1][1] += pt[1] * pt[1];
        covMat[2][2] += pt[2] * pt[2];
        covMat[0][1] += pt[0] * pt[1];
        covMat[0][2] += pt[0] * pt[2];
        covMat[1][2] += pt[1] * pt[2];
    }

    const double nnCountd = static_cast<double>(nnCount);
    covMat[0][0] /= (nnCountd - 1.0);
    covMat[0][1] /= (nnCountd - 1.0);
    covMat[0][2] /= (nnCountd - 1.0);
    covMat[1][1] /= (nnCountd - 1.0);
    covMat[1][2] /= (nnCountd - 1.0);
    covMat[2][2] /= (nnCountd - 1.0);

    covMat[1][0] = covMat[0][1];
    covMat[2][0] = covMat[0][2];
    covMat[2][1] = covMat[1][2];
}

/// Jacobi eigen decomposition of a symmetric 3x3 matrix: Q holds the eigenvectors (columns), D the eigenvalues (diagonal).
/// TMC2 equivalent: PCCDiagonalize (PccLibCommon/include/PCCMath.h).
/// The number of steps is normalComputationMaxDiagonalStep (TMC2 hard-codes 24 in PCCDiagonalize).
// TMC2 implementation and comments //
// Slightly modified version of http://www.melax.com/diag.html?attredirects=0
// A must be a symmetric matrix.
// returns Q and D such that
// Diagonal matrix D = QT * A * Q;  and  A = Q*D*QT
// NOLINTBEGIN(cppcoreguidelines-init-variables)
void diagonalize(const std::array<uvgutils::VectorN<double, 3>, 3>& A, std::array<uvgutils::VectorN<double, 3>, 3>& Q,
                 std::array<uvgutils::VectorN<double, 3>, 3>& D) {
    const size_t maxsteps = p_->normalComputationMaxDiagonalStep;
    uvgutils::VectorN<double, 3> o;
    uvgutils::VectorN<double, 3> m;
    std::array<double, 4> q{0.0, 0.0, 0.0, 1.0};
    std::array<double, 4> jr{0.0, 0.0, 0.0, 0.0};
    std::array<uvgutils::VectorN<double, 3>, 3> AQ;

    // static int uval = 1;

    for (size_t i = 0; i < maxsteps; ++i) {
        // quat to matrix
        const double sqx = q[0] * q[0];
        const double sqy = q[1] * q[1];
        const double sqz = q[2] * q[2];
        const double sqw = q[3] * q[3];
        Q[0][0] = (sqx - sqy - sqz + sqw);
        Q[1][1] = (-sqx + sqy - sqz + sqw);
        Q[2][2] = (-sqx - sqy + sqz + sqw);
        double tmp1 = q[0] * q[1];
        double tmp2 = q[2] * q[3];
        Q[1][0] = 2.0 * (tmp1 + tmp2);
        Q[0][1] = 2.0 * (tmp1 - tmp2);
        tmp1 = q[0] * q[2];
        tmp2 = q[1] * q[3];
        Q[2][0] = 2.0 * (tmp1 - tmp2);
        Q[0][2] = 2.0 * (tmp1 + tmp2);
        tmp1 = q[1] * q[2];
        tmp2 = q[0] * q[3];
        Q[2][1] = 2.0 * (tmp1 + tmp2);
        Q[1][2] = 2.0 * (tmp1 - tmp2);

        // AQ = A * Q;
        AQ[0][0] = Q[0][0] * A[0][0] + Q[1][0] * A[0][1] + Q[2][0] * A[0][2];
        AQ[0][1] = Q[0][1] * A[0][0] + Q[1][1] * A[0][1] + Q[2][1] * A[0][2];
        AQ[0][2] = Q[0][2] * A[0][0] + Q[1][2] * A[0][1] + Q[2][2] * A[0][2];
        AQ[1][0] = Q[0][0] * A[0][1] + Q[1][0] * A[1][1] + Q[2][0] * A[1][2];
        AQ[1][1] = Q[0][1] * A[0][1] + Q[1][1] * A[1][1] + Q[2][1] * A[1][2];
        AQ[1][2] = Q[0][2] * A[0][1] + Q[1][2] * A[1][1] + Q[2][2] * A[1][2];
        AQ[2][0] = Q[0][0] * A[0][2] + Q[1][0] * A[1][2] + Q[2][0] * A[2][2];
        AQ[2][1] = Q[0][1] * A[0][2] + Q[1][1] * A[1][2] + Q[2][1] * A[2][2];
        AQ[2][2] = Q[0][2] * A[0][2] + Q[1][2] * A[1][2] + Q[2][2] * A[2][2];

        // D  = Q.transpose() * AQ;
        D[0][0] = AQ[0][0] * Q[0][0] + AQ[1][0] * Q[1][0] + AQ[2][0] * Q[2][0];
        D[0][1] = AQ[0][0] * Q[0][1] + AQ[1][0] * Q[1][1] + AQ[2][0] * Q[2][1];
        D[0][2] = AQ[0][0] * Q[0][2] + AQ[1][0] * Q[1][2] + AQ[2][0] * Q[2][2];
        D[1][0] = AQ[0][1] * Q[0][0] + AQ[1][1] * Q[1][0] + AQ[2][1] * Q[2][0];
        D[1][1] = AQ[0][1] * Q[0][1] + AQ[1][1] * Q[1][1] + AQ[2][1] * Q[2][1];
        D[1][2] = AQ[0][1] * Q[0][2] + AQ[1][1] * Q[1][2] + AQ[2][1] * Q[2][2];
        D[2][0] = AQ[0][2] * Q[0][0] + AQ[1][2] * Q[1][0] + AQ[2][2] * Q[2][0];
        D[2][1] = AQ[0][2] * Q[0][1] + AQ[1][2] * Q[1][1] + AQ[2][2] * Q[2][1];
        D[2][2] = AQ[0][2] * Q[0][2] + AQ[1][2] * Q[1][2] + AQ[2][2] * Q[2][2];

        o[0] = D[1][2];
        o[1] = D[0][2];
        o[2] = D[0][1];
        m[0] = fabs(o[0]);
        m[1] = fabs(o[1]);
        m[2] = fabs(o[2]);

        // NOLINTNEXTLINE(readability-avoid-nested-conditional-operator)
        const int k0 = (m[0] > m[1] && m[0] > m[2]) ? 0 : (m[1] > m[2]) ? 1 : 2;  // index of largest element of offdiag
        const int k1 = (k0 + 1) % 3;
        const int k2 = (k0 + 2) % 3;
        if (o[k0] == 0.0) {
            break;  // diagonal already
        }
        double thet = (D[k2][k2] - D[k1][k1]) / (2.0 * o[k0]);
        const double sgn = (thet > 0.0) ? 1.0 : -1.0;
        thet *= sgn;                                                                       // make it positive
        const double t = sgn / (thet + ((thet < 1.E6) ? sqrt(thet * thet + 1.0) : thet));  // sign(T)/(|T|+sqrt(T^2+1))
        const double c = 1.0 / sqrt(t * t + 1.0);                                          //  c= 1/(t^2+1) , t=s/c
        if (c == 1.0) {
            break;  // no room for improvement - reached machine precision.
        }
        jr = {0.0, 0.0, 0.0, 0.0};
        jr[k0] = sgn * sqrt((1.0 - c) / 2.0);  // using 1/2 angle identity sin(a/2)
                                               // = sqrt((1-cos(a))/2)
        jr[k0] *= -1.0;                        // since our quat-to-matrix convention was for v*M instead of M*v
        jr[3] = sqrt(1.0 - jr[k0] * jr[k0]);
        if (jr[3] == 1.0) {
            break;  // reached limits of floating point precision
        }
        q[0] = (q[3] * jr[0] + q[0] * jr[3] + q[1] * jr[2] - q[2] * jr[1]);
        q[1] = (q[3] * jr[1] - q[0] * jr[2] + q[1] * jr[3] + q[2] * jr[0]);
        q[2] = (q[3] * jr[2] + q[0] * jr[1] - q[1] * jr[0] + q[2] * jr[3]);
        q[3] = (q[3] * jr[3] - q[0] * jr[0] - q[1] * jr[1] - q[2] * jr[2]);
        const double mq = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        q[0] /= mq;
        q[1] /= mq;
        q[2] /= mq;
        q[3] /= mq;
    }
}
// NOLINTEND(cppcoreguidelines-init-variables)

/// Normal of a voxel: eigenvector of the smallest absolute eigenvalue of the covariance of its nnCount nearest neighbors (query voxel
/// included: the voxel positions are unique, so the kNN search always returns the query voxel first).
/// TMC2 equivalent: PCCNormalsGenerator3::computeNormal (PCCNormalsGenerator.cpp).
void computeNormal(uvgutils::VectorN<double, 3>& normal, const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& voxelsGeometry,
                   const uvgutils::VectorN<typeGeometryInput, 3>& point, const std::vector<size_t>& voxelNn, const size_t nnCount) {
    uvgutils::VectorN<double, 3> bary{static_cast<double>(point[0]), static_cast<double>(point[1]), static_cast<double>(point[2])};
    for (size_t i = 1; i < nnCount; ++i) {  // The first voxel return by the KNN is the query voxel. It is the initial value of bary.
        bary += voxelsGeometry[voxelNn[i]];
    }
    bary /= nnCount;

    std::array<uvgutils::VectorN<double, 3>, 3> covMat = {uvgutils::VectorN<double, 3>(0.0, 0.0, 0.0),
                                                          uvgutils::VectorN<double, 3>(0.0, 0.0, 0.0),
                                                          uvgutils::VectorN<double, 3>(0.0, 0.0, 0.0)};

    computeCovMat(covMat, bary, nnCount, voxelNn, voxelsGeometry);

    std::array<uvgutils::VectorN<double, 3>, 3> Q;
    std::array<uvgutils::VectorN<double, 3>, 3> D;
    diagonalize(covMat, Q, D);

    D[0][0] = fabs(D[0][0]);
    D[1][1] = fabs(D[1][1]);
    D[2][2] = fabs(D[2][2]);

    if (D[0][0] < D[1][1] && D[0][0] < D[2][2]) {
        normal[0] = Q[0][0];
        normal[1] = Q[1][0];
        normal[2] = Q[2][0];
    } else if (D[1][1] < D[2][2]) {
        normal[0] = Q[0][1];
        normal[1] = Q[1][1];
        normal[2] = Q[2][1];
    } else {
        normal[0] = Q[0][2];
        normal[1] = Q[1][2];
        normal[2] = Q[2][2];
    }
}

}  // Anonymous namespace

/// Computes the normal of every voxel from the precomputed kNN lists.
/// TMC2 equivalent: PCCNormalsGenerator3::computeNormals (PCCNormalsGenerator.cpp).
/// Differences from TMC2: the kNN lists are computed once (computePointsNNList) and shared with orientNormals. The neighbor count is
/// normalComputationKnnCount (TMC2 nnNormalEstimation).
void PatchGeneration::computeNormals(std::vector<uvgutils::VectorN<double, 3>>& normals,
                    const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& voxelsGeometry,
                    const std::vector<std::vector<size_t>>& voxelsNNList) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION", "Compute normals of frame " + std::to_string(frame_->frameId) + "\n");
    assert(p_->normalComputationKnnCount <= voxelsGeometry.size());

    for (size_t voxelIdx = 0; voxelIdx < voxelsGeometry.size(); ++voxelIdx) {
        computeNormal(normals[voxelIdx], voxelsGeometry, voxelsGeometry[voxelIdx], voxelsNNList[voxelIdx], p_->normalComputationKnnCount);
    }

    if (p_->exportIntermediateFiles) {
        FileExport::exportPointCloudNormalComputation(frame_, voxelsGeometry, normals);
    }
}