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

#include <cassert>
#include <cstdint>
#include <vector>

#include <robin_hood.h>
#include "utils/constants.hpp"
#include "utils/parameters.hpp"
#include "uvgutils/utils.hpp"
#include "uvgutils/log.hpp"


using namespace uvgvpcc_enc;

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

static constexpr std::array<size_t, 9> adjacentPointsSearchFlatOffsets = {
    0,
    6,
    18,
    26,
    32,
    56,
    80,
    80,
    92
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


template <typename T, typename TT>
inline double dotProduct(const std::array<T, 3>& arr1, const std::array<TT, 3>& arr2) {
    return arr1[0] * arr2[0] + arr1[1] * arr2[1] + arr1[2] * arr2[2];
}

// REFINE SEGMENTATION CLASSES AND STRUCTS
// enum class VoxClass : uint8_t {
//     NO_EDGE = 0x00,        // one ppi-vaue in a voxel
//     INDIRECT_EDGE = 0x01,  // adjcent voxels of M_DIRECT_EDGE, S_DIRECT_EDGE
//     M_DIRECT_EDGE = 0x10,  // multiple points && more than two ppi-values in a voxel TODO(lf)verify if typo -> (more than one instead no ?)
//     S_DIRECT_EDGE = 0x11   // single-point in a voxel, considered as a direct edge-voxel
// };

// struct VoxelAttribute {
//     bool updateFlag_;
//     VoxClass voxClass_;
//     size_t voxPPI_;
//     std::array<size_t, 6> voxScore_; 
//     // Voxel score is a PPI histogram : how many points inside the voxel is associated with each projection planes //

//     VoxelAttribute():
//         updateFlag_(false), voxClass_(VoxClass::NO_EDGE), voxPPI_(0), voxScore_{0} {}
// };

struct ConnectedComponent {
    std::vector<size_t> points;
    typeGeometryInput minU{g_infiniteDepth};
    typeGeometryInput minV{g_infiniteDepth};
    typeGeometryInput maxU{0};
    typeGeometryInput maxV{0};    
    size_t ppi;
    size_t tangentAxis;
    size_t bitangentAxis;


    explicit ConnectedComponent() {
        points.reserve(p_->reserveCountCC);
    }

    explicit ConnectedComponent(const size_t& ppi) {
        setPPI(ppi);
        points.reserve(p_->reserveCountCC);
    }

    void setPPI(const size_t& ppi) {
        this->ppi = ppi;
        switch (ppi) {
            case 0:
                tangentAxis = 2;
                bitangentAxis = 1;
                break;
            case 1:
                tangentAxis = 2;
                bitangentAxis = 0;
                break;
            case 2:
                tangentAxis = 0;
                bitangentAxis = 1;
                break;
            case 3:
                tangentAxis = 2;
                bitangentAxis = 1;
                break;
            case 4:
                tangentAxis = 2;
                bitangentAxis = 0;
                break;
            case 5:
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
// voxelizedPointsGeometry[i] stores the coordinate of the voxel i
// voxelIdToPointsId[i] stores the index of the points inside the voxel i
// voxelsPPIs[i] stores the PPI of the voxel i
//
// The use of a map is needed as several points can be inside one voxel. We want to find in a fast way if the current point resides in a voxel
// that has already been created. For an input point j:       voxelCoordToVoxelIndex[  voxelCoordsOf(j) ] = i
//
// This structure makes computation easier for the patch generation and for applying voxel data to points data.
// To achieve this, we need a temporary map that interfaces the voxel coordinates with the voxel index in those three list.

// voxelizedPointsGeometry -> list of the voxels. That is, a list of the coordinates of the voxels.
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
//         point index. Create a new voxel by adding the voxel coordinates in the voxel list 'voxelizedPointsGeometry'. Add the current input
//         point index to the list of points index of the new voxel. That is, add the current input point index to the list of points of the
//         voxel in 'voxelIdToPointsId'

// Notice that in the refined segmentation, the inputPointsGeometry can be the voxelizedPointsGeometry. Indeed, when the voxelization is
// activated, the refined segmentation is applying a second voxelization step. The created voxelized point cloud is then the result of two
// voxelizations.
template <typename keyType>
inline void voxelization(
    const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& inputPointsGeometry,
    std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& voxelizedPointsGeometry,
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

    const size_t voxelizationShift = inputBitResolution - outputBitResolution;
    const typeGeometryInput shift = static_cast<typeGeometryInput>(voxelizationShift);
    const size_t gbdVox = outputBitResolution;
    const size_t gbdVox2 = outputBitResolution * 2U;

    const size_t approximateVoxelCount = 1ULL << (outputBitResolution * 2U);
    voxelizedPointsGeometry.reserve(approximateVoxelCount);

    robin_hood::unordered_flat_map<keyType, typeVoxelId> voxelCoordToVoxelId;
    voxelCoordToVoxelId.reserve(approximateVoxelCount);
    typeVoxelId voxelIndex = 0;

    for (size_t inputPointIndex = 0; inputPointIndex < inputPointsGeometry.size(); ++inputPointIndex) {
        const uvgutils::VectorN<typeGeometryInput, 3>& inputPoint = inputPointsGeometry[inputPointIndex];

        const typeGeometryInput vx = inputPoint[0] >> shift;
        const typeGeometryInput vy = inputPoint[1] >> shift;
        const typeGeometryInput vz = inputPoint[2] >> shift;

        const keyType voxLoc1D = location1DFromCoordinates<keyType>(vx, vy, vz, gbdVox, gbdVox2);

        auto [it, inserted] = voxelCoordToVoxelId.try_emplace(voxLoc1D, voxelIndex);
        if (inserted) {
            voxelizedPointsGeometry.push_back({vx, vy, vz});
            voxelIndex++;
        }
        pointsIdToVoxelId[inputPointIndex] = it->second;
    }

}
