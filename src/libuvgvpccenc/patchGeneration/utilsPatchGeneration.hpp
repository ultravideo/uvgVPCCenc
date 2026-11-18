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

/// \file Set of tools necessary for the patch generation process.

#pragma once

#include <sys/types.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cassert>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <robin_hood.h>
#include "utils/constants.hpp"
#include "utils/parameters.hpp"
#include "uvgutils/utils.hpp"
#include "uvgutils/log.hpp"


using namespace uvgvpcc_enc;

/// The six projection plane normals, indexed by PPI.
/// TMC2 equivalent: orientations6 (PCCPatchSegmenter.h), same order.
// NOLINTNEXTLINE(cert-err58-cpp)
static const std::array<uvgutils::VectorN<double, 3>, 6> projectionPlaneOrientations = {
    {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, {-1.0, 0.0, 0.0}, {0.0, -1.0, 0.0}, {0.0, 0.0, -1.0}}};

// TODO(lf): how to handle this type of lut table variable ?
// NOLINTNEXTLINE(cert-err58-cpp)
static const std::array<std::vector<std::array<int, 3>>, 9> adjacentPointsSearch = {{
    // Adjacent shift for squared distance 1
    {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}},
    // Adjacent shift for squared distance 2
    {{1, 1, 0},
     {1, -1, 0},
     {-1, 1, 0},
     {-1, -1, 0},
     {0, 1, 1},
     {0, 1, -1},
     {0, -1, 1},
     {0, -1, -1},
     {1, 0, 1},
     {-1, 0, 1},
     {1, 0, -1},
     {-1, 0, -1}},
    // Adjacent shift for squared distance 3
    {{1, 1, 1}, {1, 1, -1}, {1, -1, 1}, {1, -1, -1}, {-1, 1, 1}, {-1, 1, -1}, {-1, -1, 1}, {-1, -1, -1}},
    // Adjacent shift for squared distance 4
    {{2, 0, 0}, {-2, 0, 0}, {0, 2, 0}, {0, -2, 0}, {0, 0, 2}, {0, 0, -2}},
    // Adjacent shift for squared distance 5
    {{2, 1, 0}, {2, -1, 0}, {1, 2, 0}, {1, -2, 0}, {-1, 2, 0}, {-1, -2, 0}, {-2, 1, 0}, {-2, -1, 0},
     {0, 2, 1}, {0, 2, -1}, {0, 1, 2}, {0, 1, -2}, {0, -1, 2}, {0, -1, -2}, {0, -2, 1}, {0, -2, -1},
     {1, 0, 2}, {-1, 0, 2}, {2, 0, 1}, {-2, 0, 1}, {2, 0, -1}, {-2, 0, -1}, {1, 0, -2}, {-1, 0, -2}},
    // Adjacent shift for squared distance 6
    {{2, 1, 1},   {2, 1, -1},   {2, -1, 1},  {2, -1, -1},  {1, 2, 1},  {1, 2, -1},  {1, 1, 2},   {1, 1, -2},
     {1, -1, 2},  {1, -1, -2},  {1, -2, 1},  {1, -2, -1},  {-1, 2, 1}, {-1, 2, -1}, {-1, 1, 2},  {-1, 1, -2},
     {-1, -1, 2}, {-1, -1, -2}, {-1, -2, 1}, {-1, -2, -1}, {-2, 1, 1}, {-2, 1, -1}, {-2, -1, 1}, {-2, -1, -1}},
    // Adjacent shift for squared distance 7 (does not exist in an integer grid)
    {},
    // Adjacent shift for squared distance 8
    {{2, 2, 0},
     {2, -2, 0},
     {-2, 2, 0},
     {-2, -2, 0},
     {0, 2, 2},
     {0, 2, -2},
     {0, -2, 2},
     {0, -2, -2},
     {2, 0, 2},
     {-2, 0, 2},
     {2, 0, -2},
     {-2, 0, -2}},
    // Adjacent shift for squared distance 9
    {{3, 0, 0},   {-3, 0, 0},   {0, 3, 0},  {0, -3, 0},  {0, 0, 3},  {0, 0, -3},  {2, 2, 1},   {2, 2, -1},   {2, 1, 2},   {2, 1, -2},
     {2, -1, 2},  {2, -1, -2},  {2, -2, 1}, {2, -2, -1}, {1, 2, 2},  {1, 2, -2},  {1, -2, 2},  {1, -2, -2},  {-1, 2, 2},  {-1, 2, -2},
     {-1, -2, 2}, {-1, -2, -2}, {-2, 2, 1}, {-2, 2, -1}, {-2, 1, 2}, {-2, 1, -2}, {-2, -1, 2}, {-2, -1, -2}, {-2, -2, 1}, {-2, -2, -1}},
}};


// All 122 shift vectors stored in a single contiguous block of memory
static constexpr std::array<std::array<int, 3>, 122> adjacentPointsSearchFlat = {{
    // Adjacent shift for squared distance 1 (Offset 0, Size 6)
    {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1},
    
    // Adjacent shift for squared distance 2 (Offset 6, Size 12)
    {1, 1, 0}, {1, -1, 0}, {-1, 1, 0}, {-1, -1, 0}, {0, 1, 1}, {0, 1, -1}, 
    {0, -1, 1}, {0, -1, -1}, {1, 0, 1}, {-1, 0, 1}, {1, 0, -1}, {-1, 0, -1},
    
    // Adjacent shift for squared distance 3 (Offset 18, Size 8)
    {1, 1, 1}, {1, 1, -1}, {1, -1, 1}, {1, -1, -1}, 
    {-1, 1, 1}, {-1, 1, -1}, {-1, -1, 1}, {-1, -1, -1},
    
    // Adjacent shift for squared distance 4 (Offset 26, Size 6)
    {2, 0, 0}, {-2, 0, 0}, {0, 2, 0}, {0, -2, 0}, {0, 0, 2}, {0, 0, -2},
    
    // Adjacent shift for squared distance 5 (Offset 32, Size 24)
    {2, 1, 0}, {2, -1, 0}, {1, 2, 0}, {1, -2, 0}, {-1, 2, 0}, {-1, -2, 0}, {-2, 1, 0}, {-2, -1, 0},
    {0, 2, 1}, {0, 2, -1}, {0, 1, 2}, {0, 1, -2}, {0, -1, 2}, {0, -1, -2}, {0, -2, 1}, {0, -2, -1},
    {1, 0, 2}, {-1, 0, 2}, {2, 0, 1}, {-2, 0, 1}, {2, 0, -1}, {-2, 0, -1}, {1, 0, -2}, {-1, 0, -2},
    
    // Adjacent shift for squared distance 6 (Offset 56, Size 24)
    {2, 1, 1}, {2, 1, -1}, {2, -1, 1}, {2, -1, -1}, {1, 2, 1}, {1, 2, -1}, {1, 1, 2}, {1, 1, -2},
    {1, -1, 2}, {1, -1, -2}, {1, -2, 1}, {1, -2, -1}, {-1, 2, 1}, {-1, 2, -1}, {-1, 1, 2}, {-1, 1, -2},
    {-1, -1, 2}, {-1, -1, -2}, {-1, -2, 1}, {-1, -2, -1}, {-2, 1, 1}, {-2, 1, -1}, {-2, -1, 1}, {-2, -1, -1},
    
    // Adjacent shift for squared distance 7 does not exist in an integer grid.
    
    // Adjacent shift for squared distance 8 (Offset 80, Size 12)
    {2, 2, 0}, {2, -2, 0}, {-2, 2, 0}, {-2, -2, 0}, {0, 2, 2}, {0, 2, -2}, 
    {0, -2, 2}, {0, -2, -2}, {2, 0, 2}, {-2, 0, 2}, {2, 0, -2}, {-2, 0, -2},
    
    // Adjacent shift for squared distance 9 (Offset 92, Size 30)
    {3, 0, 0}, {-3, 0, 0}, {0, 3, 0}, {0, -3, 0}, {0, 0, 3}, {0, 0, -3}, {2, 2, 1}, {2, 2, -1}, {2, 1, 2}, {2, 1, -2},
    {2, -1, 2}, {2, -1, -2}, {2, -2, 1}, {2, -2, -1}, {1, 2, 2}, {1, 2, -2}, {1, -2, 2}, {1, -2, -2}, {-1, 2, 2}, {-1, 2, -2},
    {-1, -2, 2}, {-1, -2, -2}, {-2, 2, 1}, {-2, 2, -1}, {-2, 1, 2}, {-2, 1, -2}, {-2, -1, 2}, {-2, -1, -2}, {-2, -2, 1}, {-2, -2, -1}
}};

static constexpr std::array<size_t, 10> adjacentPointsSearchFlatOffsets = {
 0,
 6,
 18,
 26,
 32,
 56,
 80,
 80,
 92,
 122
};


const std::array<uvgutils::VectorN<uint8_t, 3>, 114> patchColors = {{
    // Red color is for points not being part of a patch before the 2D projection.
    {139, 0, 0},     {165, 42, 42},   {178, 34, 34},   {220, 20, 60},   {255, 99, 71},   {255, 127, 80},  {205, 92, 92},   {240, 128, 128},
    {233, 150, 122}, {250, 128, 114}, {255, 160, 122}, {255, 69, 0},    {255, 140, 0},   {255, 165, 0},   {255, 215, 0},   {184, 134, 11},
    {218, 165, 32},  {238, 232, 170}, {189, 183, 107}, {240, 230, 140}, {255, 255, 0},   {32, 178, 170},  {0, 128, 128},   {0, 139, 139},
    {0, 255, 255},   {0, 255, 255},   {224, 255, 255}, {0, 206, 209},   {72, 209, 204},  {175, 238, 238}, {176, 224, 230}, {95, 158, 160},
    {70, 130, 180},  {100, 149, 237}, {0, 191, 255},   {30, 144, 255},  {173, 216, 230}, {135, 206, 235}, {135, 206, 250}, {25, 25, 112},
    {0, 0, 128},     {0, 0, 139},     {0, 0, 205},     {0, 0, 255},     {65, 105, 225},  {138, 43, 226},  {75, 0, 130},    {72, 61, 139},
    {106, 90, 205},  {123, 104, 238}, {147, 112, 219}, {139, 0, 139},   {148, 0, 211},   {153, 50, 204},  {186, 85, 211},  {128, 0, 128},
    {216, 191, 216}, {221, 160, 221}, {238, 130, 238}, {255, 0, 255},   {218, 112, 214}, {199, 21, 133},  {219, 112, 147}, {255, 20, 147},
    {255, 105, 180}, {255, 182, 193}, {255, 192, 203}, {250, 235, 215}, {245, 245, 220}, {255, 228, 196}, {255, 235, 205}, {245, 222, 179},
    {255, 248, 220}, {255, 250, 205}, {250, 250, 210}, {255, 255, 224}, {139, 69, 19},   {160, 82, 45},   {210, 105, 30},  {205, 133, 63},
    {244, 164, 96},  {222, 184, 135}, {210, 180, 140}, {188, 143, 143}, {255, 228, 181}, {255, 222, 173}, {255, 218, 185}, {255, 228, 225},
    {255, 240, 245}, {250, 240, 230}, {253, 245, 230}, {255, 239, 213}, {255, 245, 238}, {245, 255, 250}, {112, 128, 144}, {119, 136, 153},
    {176, 196, 222}, {230, 230, 250}, {255, 250, 240}, {240, 248, 255}, {248, 248, 255}, {240, 255, 240}, {255, 255, 240}, {240, 255, 255},
    {255, 250, 250}, {0, 0, 0},       {105, 105, 105}, {128, 128, 128}, {169, 169, 169}, {192, 192, 192}, {211, 211, 211}, {220, 220, 220},
    {245, 245, 245}, {255, 255, 255},
}};

// Look Up Table of the dot product's values depending on the projection plane and the point's PPI
    // normalsDotProducts[i][j] is the dot product value of the current point's corresponding normal of PPI = i with the corresponding normal of PPI = j
static const std::array<std::array<int8_t,6>, 6> normalsDotProducts = {{

    {1, 0, 0, -1, 0, 0},

    {0, 1, 0, 0, -1, 0},

    {0, 0, 1, 0, 0, -1},

    {-1, 0, 0, 1, 0, 0},

    {0, -1, 0, 0, 1, 0},

    {0, 0, -1, 0, 0, 1}
    
}};


/// Dot product of two 3D vectors.
template <typename T, typename TT>
inline double dotProduct(const std::array<T, 3>& arr1, const std::array<TT, 3>& arr2) {
    return arr1[0] * arr2[0] + arr1[1] * arr2[1] + arr1[2] * arr2[2];
}

struct ConnectedComponent {
    std::vector<size_t> points;
    typeGeometryInput minU{g_infiniteDepth};
    typeGeometryInput minV{g_infiniteDepth};
    typeGeometryInput maxU{0};
    typeGeometryInput maxV{0};    
    PPI ppi;
    size_t tangentAxis;
    size_t bitangentAxis;


    explicit ConnectedComponent() {
        points.reserve(p_->reserveCountCC);
    }

    explicit ConnectedComponent(const PPI ppi) {
        setPPI(ppi);
        points.reserve(p_->reserveCountCC);
    }

    void setPPI(const PPI ppi) {
        this->ppi = ppi;
        switch (ppi) {
            case PPI::ppi0:
                tangentAxis = 2;
                bitangentAxis = 1;
                break;
            case PPI::ppi1:
                tangentAxis = 2;
                bitangentAxis = 0;
                break;
            case PPI::ppi2:
                tangentAxis = 0;
                bitangentAxis = 1;
                break;
            case PPI::ppi3:
                tangentAxis = 2;
                bitangentAxis = 1;
                break;
            case PPI::ppi4:
                tangentAxis = 2;
                bitangentAxis = 0;
                break;
            case PPI::ppi5:
                tangentAxis = 0;
                bitangentAxis = 1;
                break;
            default:
                assert(false);
                break;
        }
    }

    inline void updateBoundingBox(const uvgutils::VectorN<typeGeometryInput, 3>& pt) {
        const typeGeometryInput u = pt[tangentAxis];
        const typeGeometryInput v = pt[bitangentAxis];
        minU = std::min(minU, u);
        minV = std::min(minV, v);
        maxU = std::max(maxU, u);
        maxV = std::max(maxV, v);
    }    
};

template <typename keyType>
inline keyType location1DFromCoordinates(const int x, const int y, const int z, const size_t gdb, const size_t gdb2) {
    return static_cast<keyType>(x) + (static_cast<keyType>(y) << gdb) + (static_cast<keyType>(z) << gdb2);
}

template <typename keyType>
inline keyType location1DFromPoint(const uvgutils::VectorN<typeGeometryInput, 3>& point, const size_t gdb, const size_t gdb2) {
    return location1DFromCoordinates<keyType>(point[0],point[1],point[2],gdb,gdb2);
}

// The voxelization is done so to have those three vectors sharing the same order (that is sharing the same voxel index) :
// -> A list of voxel (vector of coordinates)
// -> A list of list of points (vector of vector of point index). This associate a voxel with the points inside it.
// -> A list of voxel PPI (vector of PPI (int))
//
// Example with a voxel index i:
// voxelsGeometry[i] stores the coordinate of the voxel i
// voxelIdToPointsId[i] stores the index of the points inside the voxel i
// voxelsPPIs[i] stores the PPI of the voxel i
//
// The use of a map is needed as several points can be inside one voxel. We want to find in a fast way if the current point resides in a voxel
// that has already been created. For an input point j:       voxelCoordToVoxelIndex[  voxelCoordsOf(j) ] = i
//
// This structure makes computation easier for the patch generation and for applying voxel data to points data.
// To achieve this, we need a temporary map that interfaces the voxel coordinates with the voxel index in those three list.

// voxelsGeometry -> list of the voxels. That is, a list of the coordinates of the voxels.
// voxelIdToPointsId -> For each voxel, stores the index of the points inside. A voxel is defined by a voxel index, that is given by the
// filling order of the vector. Thus, the third voxel to be added to this structure will have a voxel index of 2.
// voxelCoordToVoxelIndex -> Temporary structure. Associate a voxel to its index in 'voxelIdToPointsId' (its voxel index). This structure is a
// map whose key is a voxel coordinate and the value is a voxel index.
//
// For each point if the input point cloud :
//     Compute the coordinates of the voxel inside which the current point should be.
//     If those voxel coordinates are already in the map 'voxelCoordToVoxelIndex':
//         Add the current input point index to the list of points index of the found voxel.
//         That is, add the current input point index to the list of points of the voxel in 'voxelIdToPointsId'
//     If those voxel coordinates are not in the map 'voxelCoordToVoxelIndex':
//         Create a new item in the map 'voxelCoordToVoxelIndex'. This associates the voxel coordinates to its voxel index (the current size
//         of the list of voxel === the index of this voxel in the list of voxel). Add a new voxel to 'voxelIdToPointsId'. This associates the
//         voxel index (the current size of the list of voxel === the index of this voxel in the list of voxel) to an empty list of input
//         point index. Create a new voxel by adding the voxel coordinates in the voxel list 'voxelsGeometry'. Add the current input
//         point index to the list of points index of the new voxel. That is, add the current input point index to the list of points of the
//         voxel in 'voxelIdToPointsId'

// Notice that in the refined segmentation, the inputPointsGeometry can be the voxelsGeometry. Indeed, when the voxelization is
// activated, the refined segmentation is applying a second voxelization step. The created voxelized point cloud is then the result of two
// voxelizations.
// The input points must be sorted in Morton order (see 'sortPointsInMortonOrder'), so that the points of a voxel are contiguous: a new
// voxel starts each time the voxel coordinates differ from those of the previous point. The voxel index is then the order of first
// appearance, as with the map described above, which is not needed anymore.
/// Maps each point to the voxel of coordinates coord >> geoBitDepthShiftVoxel; the voxels are indexed in first-appearance order.
/// TMC2 equivalent: PCCPatchSegmenter3::convertPointsToVoxels (PCCPatchSegmenter.cpp), used when gridBasedSegmentation = 1 (not in CTC).
/// Differences from TMC2: the voxel index uses floor division (coord >> shift), TMC2 rounds to the nearest voxel
/// ((coord + voxDim / 2) >> shift).
inline void voxelization(
    const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& inputPointsGeometry,
    std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& voxelsGeometry,
    std::vector<typeVoxelId>& pointsIdToVoxelId,
    const size_t inputBitResolution,
    const size_t outputBitResolution
) 
{
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION", "Voxelization from " + std::to_string(inputBitResolution) + " to " +
        std::to_string(outputBitResolution) + " bits of resolution.\n");

    if (inputPointsGeometry.size() > static_cast<size_t>(std::numeric_limits<typeVoxelId>::max())) {
        const std::string errorMsg =
            "The number of input points (" + std::to_string(inputPointsGeometry.size()) +
            ") exceeds the maximum capacity of 'typeVoxelId' (" +
            std::to_string(std::numeric_limits<typeVoxelId>::max()) +
            "). Please change 'using typeVoxelId = uint32_t;' to 'uint64_t' (or 'size_t') in "
            "'src/libuvgvpccenc/utils/constants.hpp' and recompile uvgVPCCenc.\n";
        uvgutils::Logger::log<uvgutils::LogLevel::FATAL>("PATCH GENERATION", errorMsg);
        throw std::runtime_error(errorMsg);
    }

    pointsIdToVoxelId.resize(inputPointsGeometry.size());

    const typeGeometryInput shift = static_cast<typeGeometryInput>(inputBitResolution - outputBitResolution);

    const size_t approximateVoxelCount = 1ULL << (outputBitResolution * 2U);
    voxelsGeometry.reserve(approximateVoxelCount);

    typeVoxelId voxelIndex = 0;
    for (size_t inputPointIndex = 0; inputPointIndex < inputPointsGeometry.size(); ++inputPointIndex) {
        const uvgutils::VectorN<typeGeometryInput, 3>& inputPoint = inputPointsGeometry[inputPointIndex];
        const uvgutils::VectorN<typeGeometryInput, 3> voxel = {static_cast<typeGeometryInput>(inputPoint[0] >> shift),
                                                               static_cast<typeGeometryInput>(inputPoint[1] >> shift),
                                                               static_cast<typeGeometryInput>(inputPoint[2] >> shift)};
        if (voxelsGeometry.empty() || voxelsGeometry.back() != voxel) {
            voxelsGeometry.push_back(voxel);
            voxelIndex = static_cast<typeVoxelId>(voxelsGeometry.size() - 1);
        }
        pointsIdToVoxelId[inputPointIndex] = voxelIndex;
    }
}

// Bit b of an 8-bit value moved to bit 3b.
constexpr std::array<uint32_t, 256> spreadBitsBy3Lut = [] {
    std::array<uint32_t, 256> lut{};
    for (uint32_t v = 0; v < 256; ++v) {
        for (uint32_t b = 0; b < 8; ++b) {
            lut[v] |= ((v >> b) & 1U) << (3U * b);
        }
    }
    return lut;
}();

// Move bit b of the 16-bit value to bit 3b. Two independent table lookups, one per byte, replace a chain of five dependent shift-and-mask
// steps, and the 1 KB table stays in the L1 cache.
inline uint64_t spreadBitsBy3(const uint64_t value) {
    return uint64_t{spreadBitsBy3Lut[value & 0xFFU]} | (uint64_t{spreadBitsBy3Lut[(value >> 8U) & 0xFFU]} << 24U);
}

// Inverse of 'spreadBitsBy3': move bit 3b to bit b.
inline typeGeometryInput compactBitsBy3(const uint64_t value) {
    uint64_t v = value & 0x1249249249249249ULL;
    v = (v | (v >> 2U)) & 0x10C30C30C30C30C3ULL;
    v = (v | (v >> 4U)) & 0x100F00F00F00F00FULL;
    v = (v | (v >> 8U)) & 0x001F0000FF0000FFULL;
    v = (v | (v >> 16U)) & 0x001F00000000FFFFULL;
    v = (v | (v >> 32U)) & 0x00000000001FFFFFULL;
    return static_cast<typeGeometryInput>(v);
}

// Sort the points (geometry and attributes) in Morton order, in place.
// The Morton code interleaves the coordinate bits (bit b of x, y and z goes to bits 3b, 3b+1 and 3b+2). Points that are close in space are
// then close in memory, which keeps the memory accesses of the patch generation local whatever the point order of the input file. It also
// makes the points of a voxel contiguous, as the Morton code of a voxel is a prefix of the Morton code of its points.
//
// Each point is packed in one 64-bit word: the Morton code in the high bits and the RGB attribute in the 24 low bits. The words are sorted
// by a radix sort on the Morton code bits only (MSD then LSD, see below), then unpacked in place: the geometry is decoded from the Morton
// code. The input arrays are thus only read and written sequentially. The sort is stable, so points with the same coordinates keep their
// input order.
// Tried: a lookup table for the bit spreading makes the sort faster (kept). A lookup table decoding several bits of x, y and z at once was
// not faster than the shifts and masks of compactBitsBy3, so it was not kept.
/// TMC2 does not sort the points: it keeps the input point order.
inline void sortPointsInMortonOrder(std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                    std::vector<uvgutils::VectorN<uint8_t, 3>>& pointsAttribute, const size_t geoBitDepth) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION", "Sort the points in Morton order.\n");

    const size_t nbPoints = pointsGeometry.size();
    if (nbPoints < 2) {
        return;
    }
    const bool hasAttribute = !pointsAttribute.empty();
    assert(!hasAttribute || pointsAttribute.size() == nbPoints);

    const size_t codeBits = 3U * geoBitDepth;
    const size_t attributeBits = hasAttribute ? 24U : 0U;
    if (codeBits + attributeBits > 64U) {
        const std::string errorMsg =
            "geoBitDepthInput=" + std::to_string(geoBitDepth) + " is not supported by the Morton point sort: the Morton code (3 x " +
            std::to_string(geoBitDepth) + " = " + std::to_string(codeBits) + " bits) and the RGB attribute (" + std::to_string(attributeBits) +
            " bits) must fit in a 64-bit word, so geoBitDepthInput must be at most 13 with RGB attributes. To support larger bit "
            "depths, replace the packed radix sort of 'sortPointsInMortonOrder' (src/libuvgvpccenc/patchGeneration/utilsPatchGeneration.hpp) "
            "by a simpler sort without packing, for example a std::stable_sort of the point indices by Morton code. The required result is "
            "unchanged: the geometry and the attributes permuted together in increasing Morton code order (bit b of x, y and z at bits 3b, "
            "3b+1 and 3b+2), with points of equal coordinates kept in their input order (stable sort).\n";
        uvgutils::Logger::log<uvgutils::LogLevel::FATAL>("PATCH GENERATION", errorMsg);
        throw std::runtime_error(errorMsg);
    }

    // Two buffers of 8 bytes per point. The sort first scatters the words by their most significant varying Morton bits (one pass over
    // the whole array, the only one that leaves the cache), then sorts each of these buckets, small enough to stay in the cache, by the
    // remaining bits with LSD radix passes. Every pass is stable, so the whole sort is.
    auto keys = std::make_unique_for_overwrite<uint64_t[]>(nbPoints);
    auto keysTmp = std::make_unique_for_overwrite<uint64_t[]>(nbPoints);

    uint64_t codeOr = 0U;
    uint64_t codeAnd = ~uint64_t{0};
    for (size_t i = 0; i < nbPoints; ++i) {
        const auto& point = pointsGeometry[i];
        const uint64_t code = spreadBitsBy3(point[0]) | (spreadBitsBy3(point[1]) << 1U) | (spreadBitsBy3(point[2]) << 2U);
        uint64_t key = code << attributeBits;
        if (hasAttribute) {
            const auto& rgb = pointsAttribute[i];
            key |= (uint64_t{rgb[0]} << 16U) | (uint64_t{rgb[1]} << 8U) | uint64_t{rgb[2]};
        }
        keys[i] = key;
        codeOr |= code;
        codeAnd &= code;
    }
    assert((codeOr >> codeBits) == 0U && "A point coordinate is not below 2^geoBitDepthInput (precondition of encodeFrame).");
    // The bits above the highest varying bit are common to all the points: they do not take part in the sort.
    const size_t varyingBits = static_cast<size_t>(std::bit_width(codeOr ^ codeAnd));
    if (varyingBits == 0U) {
        return;  // All the points have the same coordinates: the input order is kept.
    }

    // MSD pass on the (up to) 11 most significant varying bits: 2048 buckets, whose counters fit in the L1 data cache.
    constexpr size_t msdBits = 11U;
    const size_t msdShift = varyingBits > msdBits ? varyingBits - msdBits : 0U;
    const uint64_t msdMask = (uint64_t{1} << (varyingBits - msdShift)) - 1U;
    std::vector<size_t> bucketStart((size_t{1} << msdBits) + 1U, 0U);
    for (size_t i = 0; i < nbPoints; ++i) {
        ++bucketStart[(((keys[i] >> attributeBits) >> msdShift) & msdMask) + 1U];
    }
    for (size_t bucket = 1; bucket < bucketStart.size(); ++bucket) {
        bucketStart[bucket] += bucketStart[bucket - 1U];
    }
    {
        std::vector<size_t> next(bucketStart.begin(), bucketStart.end() - 1);
        for (size_t i = 0; i < nbPoints; ++i) {
            keysTmp[next[((keys[i] >> attributeBits) >> msdShift) & msdMask]++] = keys[i];
        }
    }

    // LSD passes on the remaining low bits, 8 bits at a time, inside each bucket. 'keys' is the scratch buffer.
    // The sorted words end in keysTmp.
    constexpr size_t lsdBits = 8U;
    constexpr size_t lsdBucketCount = size_t{1} << lsdBits;
    const size_t lsdPassCount = (msdShift + lsdBits - 1U) / lsdBits;
    std::array<size_t, lsdBucketCount> counts{};
    for (size_t bucket = 0; bucket + 1U < bucketStart.size(); ++bucket) {
        const size_t begin = bucketStart[bucket];
        const size_t size = bucketStart[bucket + 1U] - begin;
        if (size < 2U) {
            continue;
        }
        uint64_t* src = &keysTmp[begin];
        uint64_t* dst = &keys[begin];
        for (size_t pass = 0; pass < lsdPassCount; ++pass) {
            const size_t shift = attributeBits + pass * lsdBits;
            counts.fill(0U);
            for (size_t i = 0; i < size; ++i) {
                ++counts[(src[i] >> shift) & (lsdBucketCount - 1U)];
            }
            if (counts[(src[0] >> shift) & (lsdBucketCount - 1U)] == size) {
                continue;  // All the words of the bucket share this digit.
            }
            size_t offset = 0;
            for (size_t& count : counts) {
                const size_t c = count;
                count = offset;
                offset += c;
            }
            for (size_t i = 0; i < size; ++i) {
                dst[counts[(src[i] >> shift) & (lsdBucketCount - 1U)]++] = src[i];
            }
            std::swap(src, dst);
        }
        if (src != &keysTmp[begin]) {
            std::copy(src, src + size, &keysTmp[begin]);
        }
    }
    keys.swap(keysTmp);
    keysTmp.reset();

    for (size_t i = 0; i < nbPoints; ++i) {
        const uint64_t key = keys[i];
        const uint64_t code = key >> attributeBits;
        pointsGeometry[i] = {compactBitsBy3(code), compactBitsBy3(code >> 1U), compactBitsBy3(code >> 2U)};
        if (hasAttribute) {
            pointsAttribute[i] = {static_cast<uint8_t>(key >> 16U), static_cast<uint8_t>(key >> 8U), static_cast<uint8_t>(key)};
        }
    }
}
