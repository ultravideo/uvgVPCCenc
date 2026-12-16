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

#include "patchGeneration.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <unordered_map>
#include <limits>
#include <numeric>
#include <stdexcept>

#include "nanoflann.hpp"
#include "utils/parameters.hpp"
#include "uvgutils/parallelFor.hpp"
#include "uvgutils/threadqueue.hpp"

namespace uvgvpccgs_enc {

namespace {
static constexpr uint32_t g_kMortonCode256Z[256] = {
    0x00000000, 0x00000001, 0x00000008, 0x00000009, 0x00000040, 0x00000041, 0x00000048, 0x00000049, 0x00000200, 0x00000201, 0x00000208,
    0x00000209, 0x00000240, 0x00000241, 0x00000248, 0x00000249, 0x00001000, 0x00001001, 0x00001008, 0x00001009, 0x00001040, 0x00001041,
    0x00001048, 0x00001049, 0x00001200, 0x00001201, 0x00001208, 0x00001209, 0x00001240, 0x00001241, 0x00001248, 0x00001249, 0x00008000,
    0x00008001, 0x00008008, 0x00008009, 0x00008040, 0x00008041, 0x00008048, 0x00008049, 0x00008200, 0x00008201, 0x00008208, 0x00008209,
    0x00008240, 0x00008241, 0x00008248, 0x00008249, 0x00009000, 0x00009001, 0x00009008, 0x00009009, 0x00009040, 0x00009041, 0x00009048,
    0x00009049, 0x00009200, 0x00009201, 0x00009208, 0x00009209, 0x00009240, 0x00009241, 0x00009248, 0x00009249, 0x00040000, 0x00040001,
    0x00040008, 0x00040009, 0x00040040, 0x00040041, 0x00040048, 0x00040049, 0x00040200, 0x00040201, 0x00040208, 0x00040209, 0x00040240,
    0x00040241, 0x00040248, 0x00040249, 0x00041000, 0x00041001, 0x00041008, 0x00041009, 0x00041040, 0x00041041, 0x00041048, 0x00041049,
    0x00041200, 0x00041201, 0x00041208, 0x00041209, 0x00041240, 0x00041241, 0x00041248, 0x00041249, 0x00048000, 0x00048001, 0x00048008,
    0x00048009, 0x00048040, 0x00048041, 0x00048048, 0x00048049, 0x00048200, 0x00048201, 0x00048208, 0x00048209, 0x00048240, 0x00048241,
    0x00048248, 0x00048249, 0x00049000, 0x00049001, 0x00049008, 0x00049009, 0x00049040, 0x00049041, 0x00049048, 0x00049049, 0x00049200,
    0x00049201, 0x00049208, 0x00049209, 0x00049240, 0x00049241, 0x00049248, 0x00049249, 0x00200000, 0x00200001, 0x00200008, 0x00200009,
    0x00200040, 0x00200041, 0x00200048, 0x00200049, 0x00200200, 0x00200201, 0x00200208, 0x00200209, 0x00200240, 0x00200241, 0x00200248,
    0x00200249, 0x00201000, 0x00201001, 0x00201008, 0x00201009, 0x00201040, 0x00201041, 0x00201048, 0x00201049, 0x00201200, 0x00201201,
    0x00201208, 0x00201209, 0x00201240, 0x00201241, 0x00201248, 0x00201249, 0x00208000, 0x00208001, 0x00208008, 0x00208009, 0x00208040,
    0x00208041, 0x00208048, 0x00208049, 0x00208200, 0x00208201, 0x00208208, 0x00208209, 0x00208240, 0x00208241, 0x00208248, 0x00208249,
    0x00209000, 0x00209001, 0x00209008, 0x00209009, 0x00209040, 0x00209041, 0x00209048, 0x00209049, 0x00209200, 0x00209201, 0x00209208,
    0x00209209, 0x00209240, 0x00209241, 0x00209248, 0x00209249, 0x00240000, 0x00240001, 0x00240008, 0x00240009, 0x00240040, 0x00240041,
    0x00240048, 0x00240049, 0x00240200, 0x00240201, 0x00240208, 0x00240209, 0x00240240, 0x00240241, 0x00240248, 0x00240249, 0x00241000,
    0x00241001, 0x00241008, 0x00241009, 0x00241040, 0x00241041, 0x00241048, 0x00241049, 0x00241200, 0x00241201, 0x00241208, 0x00241209,
    0x00241240, 0x00241241, 0x00241248, 0x00241249, 0x00248000, 0x00248001, 0x00248008, 0x00248009, 0x00248040, 0x00248041, 0x00248048,
    0x00248049, 0x00248200, 0x00248201, 0x00248208, 0x00248209, 0x00248240, 0x00248241, 0x00248248, 0x00248249, 0x00249000, 0x00249001,
    0x00249008, 0x00249009, 0x00249040, 0x00249041, 0x00249048, 0x00249049, 0x00249200, 0x00249201, 0x00249208, 0x00249209, 0x00249240,
    0x00249241, 0x00249248, 0x00249249};

static constexpr uint32_t g_kMortonCode256Y[256] = {
    0x00000000, 0x00000002, 0x00000010, 0x00000012, 0x00000080, 0x00000082, 0x00000090, 0x00000092, 0x00000400, 0x00000402, 0x00000410,
    0x00000412, 0x00000480, 0x00000482, 0x00000490, 0x00000492, 0x00002000, 0x00002002, 0x00002010, 0x00002012, 0x00002080, 0x00002082,
    0x00002090, 0x00002092, 0x00002400, 0x00002402, 0x00002410, 0x00002412, 0x00002480, 0x00002482, 0x00002490, 0x00002492, 0x00010000,
    0x00010002, 0x00010010, 0x00010012, 0x00010080, 0x00010082, 0x00010090, 0x00010092, 0x00010400, 0x00010402, 0x00010410, 0x00010412,
    0x00010480, 0x00010482, 0x00010490, 0x00010492, 0x00012000, 0x00012002, 0x00012010, 0x00012012, 0x00012080, 0x00012082, 0x00012090,
    0x00012092, 0x00012400, 0x00012402, 0x00012410, 0x00012412, 0x00012480, 0x00012482, 0x00012490, 0x00012492, 0x00080000, 0x00080002,
    0x00080010, 0x00080012, 0x00080080, 0x00080082, 0x00080090, 0x00080092, 0x00080400, 0x00080402, 0x00080410, 0x00080412, 0x00080480,
    0x00080482, 0x00080490, 0x00080492, 0x00082000, 0x00082002, 0x00082010, 0x00082012, 0x00082080, 0x00082082, 0x00082090, 0x00082092,
    0x00082400, 0x00082402, 0x00082410, 0x00082412, 0x00082480, 0x00082482, 0x00082490, 0x00082492, 0x00090000, 0x00090002, 0x00090010,
    0x00090012, 0x00090080, 0x00090082, 0x00090090, 0x00090092, 0x00090400, 0x00090402, 0x00090410, 0x00090412, 0x00090480, 0x00090482,
    0x00090490, 0x00090492, 0x00092000, 0x00092002, 0x00092010, 0x00092012, 0x00092080, 0x00092082, 0x00092090, 0x00092092, 0x00092400,
    0x00092402, 0x00092410, 0x00092412, 0x00092480, 0x00092482, 0x00092490, 0x00092492, 0x00400000, 0x00400002, 0x00400010, 0x00400012,
    0x00400080, 0x00400082, 0x00400090, 0x00400092, 0x00400400, 0x00400402, 0x00400410, 0x00400412, 0x00400480, 0x00400482, 0x00400490,
    0x00400492, 0x00402000, 0x00402002, 0x00402010, 0x00402012, 0x00402080, 0x00402082, 0x00402090, 0x00402092, 0x00402400, 0x00402402,
    0x00402410, 0x00402412, 0x00402480, 0x00402482, 0x00402490, 0x00402492, 0x00410000, 0x00410002, 0x00410010, 0x00410012, 0x00410080,
    0x00410082, 0x00410090, 0x00410092, 0x00410400, 0x00410402, 0x00410410, 0x00410412, 0x00410480, 0x00410482, 0x00410490, 0x00410492,
    0x00412000, 0x00412002, 0x00412010, 0x00412012, 0x00412080, 0x00412082, 0x00412090, 0x00412092, 0x00412400, 0x00412402, 0x00412410,
    0x00412412, 0x00412480, 0x00412482, 0x00412490, 0x00412492, 0x00480000, 0x00480002, 0x00480010, 0x00480012, 0x00480080, 0x00480082,
    0x00480090, 0x00480092, 0x00480400, 0x00480402, 0x00480410, 0x00480412, 0x00480480, 0x00480482, 0x00480490, 0x00480492, 0x00482000,
    0x00482002, 0x00482010, 0x00482012, 0x00482080, 0x00482082, 0x00482090, 0x00482092, 0x00482400, 0x00482402, 0x00482410, 0x00482412,
    0x00482480, 0x00482482, 0x00482490, 0x00482492, 0x00490000, 0x00490002, 0x00490010, 0x00490012, 0x00490080, 0x00490082, 0x00490090,
    0x00490092, 0x00490400, 0x00490402, 0x00490410, 0x00490412, 0x00490480, 0x00490482, 0x00490490, 0x00490492, 0x00492000, 0x00492002,
    0x00492010, 0x00492012, 0x00492080, 0x00492082, 0x00492090, 0x00492092, 0x00492400, 0x00492402, 0x00492410, 0x00492412, 0x00492480,
    0x00492482, 0x00492490, 0x00492492};

static constexpr uint32_t g_kMortonCode256X[256] = {
    0x00000000, 0x00000004, 0x00000020, 0x00000024, 0x00000100, 0x00000104, 0x00000120, 0x00000124, 0x00000800, 0x00000804, 0x00000820,
    0x00000824, 0x00000900, 0x00000904, 0x00000920, 0x00000924, 0x00004000, 0x00004004, 0x00004020, 0x00004024, 0x00004100, 0x00004104,
    0x00004120, 0x00004124, 0x00004800, 0x00004804, 0x00004820, 0x00004824, 0x00004900, 0x00004904, 0x00004920, 0x00004924, 0x00020000,
    0x00020004, 0x00020020, 0x00020024, 0x00020100, 0x00020104, 0x00020120, 0x00020124, 0x00020800, 0x00020804, 0x00020820, 0x00020824,
    0x00020900, 0x00020904, 0x00020920, 0x00020924, 0x00024000, 0x00024004, 0x00024020, 0x00024024, 0x00024100, 0x00024104, 0x00024120,
    0x00024124, 0x00024800, 0x00024804, 0x00024820, 0x00024824, 0x00024900, 0x00024904, 0x00024920, 0x00024924, 0x00100000, 0x00100004,
    0x00100020, 0x00100024, 0x00100100, 0x00100104, 0x00100120, 0x00100124, 0x00100800, 0x00100804, 0x00100820, 0x00100824, 0x00100900,
    0x00100904, 0x00100920, 0x00100924, 0x00104000, 0x00104004, 0x00104020, 0x00104024, 0x00104100, 0x00104104, 0x00104120, 0x00104124,
    0x00104800, 0x00104804, 0x00104820, 0x00104824, 0x00104900, 0x00104904, 0x00104920, 0x00104924, 0x00120000, 0x00120004, 0x00120020,
    0x00120024, 0x00120100, 0x00120104, 0x00120120, 0x00120124, 0x00120800, 0x00120804, 0x00120820, 0x00120824, 0x00120900, 0x00120904,
    0x00120920, 0x00120924, 0x00124000, 0x00124004, 0x00124020, 0x00124024, 0x00124100, 0x00124104, 0x00124120, 0x00124124, 0x00124800,
    0x00124804, 0x00124820, 0x00124824, 0x00124900, 0x00124904, 0x00124920, 0x00124924, 0x00800000, 0x00800004, 0x00800020, 0x00800024,
    0x00800100, 0x00800104, 0x00800120, 0x00800124, 0x00800800, 0x00800804, 0x00800820, 0x00800824, 0x00800900, 0x00800904, 0x00800920,
    0x00800924, 0x00804000, 0x00804004, 0x00804020, 0x00804024, 0x00804100, 0x00804104, 0x00804120, 0x00804124, 0x00804800, 0x00804804,
    0x00804820, 0x00804824, 0x00804900, 0x00804904, 0x00804920, 0x00804924, 0x00820000, 0x00820004, 0x00820020, 0x00820024, 0x00820100,
    0x00820104, 0x00820120, 0x00820124, 0x00820800, 0x00820804, 0x00820820, 0x00820824, 0x00820900, 0x00820904, 0x00820920, 0x00820924,
    0x00824000, 0x00824004, 0x00824020, 0x00824024, 0x00824100, 0x00824104, 0x00824120, 0x00824124, 0x00824800, 0x00824804, 0x00824820,
    0x00824824, 0x00824900, 0x00824904, 0x00824920, 0x00824924, 0x00900000, 0x00900004, 0x00900020, 0x00900024, 0x00900100, 0x00900104,
    0x00900120, 0x00900124, 0x00900800, 0x00900804, 0x00900820, 0x00900824, 0x00900900, 0x00900904, 0x00900920, 0x00900924, 0x00904000,
    0x00904004, 0x00904020, 0x00904024, 0x00904100, 0x00904104, 0x00904120, 0x00904124, 0x00904800, 0x00904804, 0x00904820, 0x00904824,
    0x00904900, 0x00904904, 0x00904920, 0x00904924, 0x00920000, 0x00920004, 0x00920020, 0x00920024, 0x00920100, 0x00920104, 0x00920120,
    0x00920124, 0x00920800, 0x00920804, 0x00920820, 0x00920824, 0x00920900, 0x00920904, 0x00920920, 0x00920924, 0x00924000, 0x00924004,
    0x00924020, 0x00924024, 0x00924100, 0x00924104, 0x00924120, 0x00924124, 0x00924800, 0x00924804, 0x00924820, 0x00924824, 0x00924900,
    0x00924904, 0x00924920, 0x00924924};


uint64_t mortonAddr(const uint32_t x, const uint32_t y, const uint32_t z) {
    size_t significant_bits = p_->geoPrecisionInput - p_->encoder2Dbitdepth;
    uint64_t answer = 0;
    if (significant_bits > 8) {
        answer = g_kMortonCode256X[(x >> 8) & 0xFF] | g_kMortonCode256Y[(y >> 8) & 0xFF] | g_kMortonCode256Z[(z >> 8) & 0xFF];
    }
    answer = answer << 24 | g_kMortonCode256X[x & 0xFF] | g_kMortonCode256Y[y & 0xFF] | g_kMortonCode256Z[z & 0xFF];
    return answer;
}

uint64_t mortonAddr(const uvgutils::VectorN<uint32_t, 3>& vec, int depth) {
    uint32_t x = vec[0] >> depth;
    uint32_t y = vec[1] >> depth;
    uint32_t z = vec[2] >> depth;
    return mortonAddr(x, y, z);
}

// nanoflann data source over the points of one patch
struct PatchPointCloud {
    std::vector<std::array<double, 3>> pts;
    size_t kdtree_get_point_count() const { return pts.size(); }
    double kdtree_get_pt(const size_t idx, const size_t dim) const { return pts[idx][dim]; }
    template <class BBOX> bool kdtree_get_bbox(BBOX& /*bb*/) const { return false; }
};
using PatchKdTree = nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<double, PatchPointCloud>, PatchPointCloud, 3, size_t>;

// Full-precision Morton code (21 bits per axis, x most significant), as TMC2's mortonAddr
uint64_t mortonCode(const uvgutils::VectorN<uint32_t, 3>& vec) {
    uint64_t code = 0;
    for (int bit = 20; bit >= 0; --bit) {
        code = (code << 3U) | (static_cast<uint64_t>((vec[0] >> bit) & 1U) << 2U) |
               (static_cast<uint64_t>((vec[1] >> bit) & 1U) << 1U) | static_cast<uint64_t>((vec[2] >> bit) & 1U);
    }
    return code;
}

// TMC2's nnsort (PCCGSPatchGenerator::nnsort): start at the smallest Morton code, then repeatedly take the nearest
// unvisited point among the k = 2, 4, ..., 128 nearest neighbours, or by a linear search when they are all visited.
// The linear search only scans the points still unvisited at the previous search (same order, same result as a scan
// of all the points).
void nnSort(std::reference_wrapper<Patch> patch_ref, const std::vector<uvgutils::VectorN<uint32_t, 3>>& geometry) {
    auto& patch = patch_ref.get();
    const size_t numPoints = patch.point_indices_.size();
    patch.point_morton_addr_.clear();
    if (numPoints < 2) return;

    PatchPointCloud cloud;
    cloud.pts.reserve(numPoints);
    size_t start = 0;
    uint64_t minMorton = std::numeric_limits<uint64_t>::max();
    for (size_t i = 0; i < numPoints; ++i) {
        const auto& pos = geometry[patch.point_indices_[i]];
        cloud.pts.push_back({static_cast<double>(pos[0]), static_cast<double>(pos[1]), static_cast<double>(pos[2])});
        const uint64_t code = mortonCode(pos);
        if (code < minMorton) {
            minMorton = code;
            start = i;
        }
    }
    PatchKdTree kdTree(3, cloud, nanoflann::KDTreeSingleIndexAdaptorParams(10));

    constexpr size_t kMaxKdQuery = 128;
    std::vector<bool> visited(numPoints, false);
    std::vector<size_t> order;
    order.reserve(numPoints);
    visited[start] = true;
    order.push_back(start);
    std::vector<size_t> nnIndices(kMaxKdQuery);
    std::vector<double> nnDists(kMaxKdQuery);
    std::vector<size_t> unvisited;  // increasing indices, compacted by each linear search
    unvisited.reserve(numPoints);
    for (size_t j = 0; j < numPoints; ++j) unvisited.push_back(j);
    for (size_t step = 1; step < numPoints; ++step) {
        const auto& cur = cloud.pts[order.back()];
        bool found = false;
        for (size_t k = 2; k <= kMaxKdQuery && !found; k *= 2) {
            const size_t kQuery = std::min(k, numPoints);
            const size_t count = kdTree.knnSearch(cur.data(), kQuery, nnIndices.data(), nnDists.data());
            for (size_t j = 0; j < count; ++j) {
                if (!visited[nnIndices[j]]) {
                    visited[nnIndices[j]] = true;
                    order.push_back(nnIndices[j]);
                    found = true;
                    break;
                }
            }
        }
        if (!found) {
            double bestDist = std::numeric_limits<double>::max();
            size_t bestIdx = 0;
            size_t kept = 0;
            // SIMD candidate: squared distances of 4 points per AVX2 vector and a running minimum, keeping the first
            // index among equal distances (the scalar tie rule).
            for (size_t u = 0; u < unvisited.size(); ++u) {
                const size_t j = unvisited[u];
                if (visited[j]) continue;
                unvisited[kept++] = j;
                const double dx = cur[0] - cloud.pts[j][0];
                const double dy = cur[1] - cloud.pts[j][1];
                const double dz = cur[2] - cloud.pts[j][2];
                const double d2 = dx * dx + dy * dy + dz * dz;
                if (d2 < bestDist) {
                    bestDist = d2;
                    bestIdx = j;
                }
            }
            unvisited.resize(kept);
            visited[bestIdx] = true;
            order.push_back(bestIdx);
        }
    }

    std::vector<uint64_t> sorted(numPoints);
    for (size_t i = 0; i < numPoints; ++i) {
        sorted[i] = patch.point_indices_[order[i]];
    }
    patch.point_indices_ = std::move(sorted);
}

void interSort(std::reference_wrapper<Patch> patch_ref, const Patch& ref_patch, const FrameContext& frame, const FrameContext& ref_frame) {
    constexpr size_t candidate_range = 0; //Get candidates from [val-candidate_range, val+candidate_range]. TODO: allow configuring this value
    constexpr double attr_weight = 0.5; //TODO: allow configuring this value
    constexpr bool use_attr = false; //TODO: allow configuring this value
    
    auto& patch = patch_ref.get();
    auto& geometry = frame.geometryGS;
    auto& ref_geometry = ref_frame.geometryGS;
    auto& attributes = frame.attributesGS;
    auto& ref_attributes = ref_frame.attributesGS;

    const auto get_morton_addr = [&patch](const auto candidate_ind) {
        const auto point_it = std::find(patch.point_indices_.begin(), patch.point_indices_.end(), candidate_ind);
        if (point_it == patch.point_indices_.end()) {
            return std::numeric_limits<uint64_t>::max();
        }
        const auto local_index = static_cast<size_t>(std::distance(patch.point_indices_.begin(), point_it));
        return patch.point_morton_addr_[local_index];
    };

    // Calculate dist between two geometry points
    const auto calcGeomDist = [](const auto& a, const auto& b) {
        return std::llabs(static_cast<int64_t>(a[0]) - static_cast<int64_t>(b[0])) +
               std::llabs(static_cast<int64_t>(a[1]) - static_cast<int64_t>(b[1])) +
               std::llabs(static_cast<int64_t>(a[2]) - static_cast<int64_t>(b[2]));
    };

    // Calculate dist between two attribute points
    const auto calcAttrDist = [&attributes, &ref_attributes](const auto& ind, const auto& ref_ind) {
        double dist = 0;
        for (const auto& [attr_key, attr_values] : attributes) {
            if (ref_attributes.find(attr_key) == ref_attributes.end()) continue; // Skip if attribute not present in reference frame
            const auto& ref_attr_values = ref_attributes.at(attr_key);
            dist += std::llabs(static_cast<int64_t>(attr_values[ind]) - static_cast<int64_t>(ref_attr_values[ref_ind]));
        }
        return dist;
    };

    // Calculate min dist candidates
    const auto calcMinDist = [&geometry, &ref_geometry, &calcGeomDist, &calcAttrDist](auto candidates, uint64_t ref_index, const bool use_attr, const bool use_geom) {
        auto min_dist = std::numeric_limits<double>::max();
        decltype(candidates) min_dist_list = {};
        for (const auto& cand : candidates) {
            double dist = 0;
            if (use_geom) dist += calcGeomDist(geometry[cand->second], ref_geometry[ref_index]);
            if (use_attr) dist += attr_weight * calcAttrDist(cand->second, ref_index);
            
            if (dist < min_dist) {
                min_dist = dist;
                min_dist_list.clear();
                min_dist_list.push_back(cand);
            } else if (dist == min_dist) {
                min_dist_list.push_back(cand);
            }
        }
        return std::make_pair(min_dist_list, min_dist);
    };

    // Check which axis has smallest dist when used as the starting point
    std::array<double, 3> total_dist = {0, 0, 0};
    std::array<std::vector<uint64_t>, 3> sorted_indices = {patch.point_indices_, patch.point_indices_, patch.point_indices_};
    const size_t matched_point_count = std::min(patch.point_indices_.size(), ref_patch.point_indices_.size());
    if (patch.point_indices_.size() != ref_patch.point_indices_.size()) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
            "PATCH GENERATION GS", "Patch " + std::to_string(patch.patchIndex_) + " has " +
                                       std::to_string(patch.point_indices_.size()) + " points, while its reference patch has " +
                                       std::to_string(ref_patch.point_indices_.size()) + ". Matching only " +
                                       std::to_string(matched_point_count) + " points.\n");
    }
    for (size_t axis = 0; axis < 3; ++axis) {
        // Bucket sort current patch points based on the selected axis
        std::unordered_multimap<uint32_t, uint64_t> buckets;
        for (const auto& point_index : patch.point_indices_) {
            buckets.emplace(geometry[point_index][axis], point_index);
        }

        // Iterate over the reference patch points
        for (size_t i = 0; i < matched_point_count; ++i) {
            const auto& ref_index = ref_patch.point_indices_[i];
            
            // Gather candidate point iterators from bucket that match the reference point's value on the selected axis
            std::vector<decltype(buckets)::const_iterator> candidates;
            int64_t cand_delta = 0;
            do {
                // Gather candidates from the bucket that match the reference point's value on the selected axis
                const auto cand_value = static_cast<int64_t>(ref_geometry[ref_index][axis]) + cand_delta;
                const auto cand_range = buckets.equal_range(static_cast<uint32_t>(cand_value));
                for (auto it = cand_range.first; it != cand_range.second; ++it) {
                    candidates.push_back(it);
                }

                if (cand_delta > 0) cand_delta *= -1; // Alternate between negative and positive deltas
                else if (cand_delta <= 0) cand_delta = 1 - cand_delta; // Increment delta to positive value
            } while(candidates.empty() || (cand_delta < 0) || (cand_delta <= candidate_range)); // Always check both -cand_delta and cand_delta so never terminate when cand_delta is negative
            
            // Calculate min dist candidates
            auto [min_dist_list, min_dist] = calcMinDist(candidates, ref_index, use_attr, true);

            // If there are multiple candidates with the same min dist, choose the one with the smallest attribute dist (if attributes have not been included in dist)
            if (min_dist_list.size() > 1 && !use_attr) {
                auto [new_min_dist_list, attr_min_dist] = calcMinDist(min_dist_list, ref_index, true, false);
                min_dist_list = std::move(new_min_dist_list);
            }
            
            if (min_dist_list.size() > 1) { // Use morton addr to break ties if there are still multiple candidates with the same min dist
                const auto min_morton_addr_it = std::min_element(min_dist_list.begin(), min_dist_list.end(),
                    [&get_morton_addr](const auto& a, const auto& b) {
                        return get_morton_addr(a->second) < get_morton_addr(b->second);
                    });
                decltype(min_dist_list) min_morton_addr_cand = {*min_morton_addr_it};
                min_dist_list = std::move(min_morton_addr_cand);
            }

            // Add the min dist to the total dist for this axis and store the sorted index
            total_dist[axis] += min_dist;
            sorted_indices[axis][i] = min_dist_list[0]->second;

            // Remove the matched point from the bucket to avoid matching it again
            buckets.erase(min_dist_list[0]);
        }

        uvgutils::Logger::log<uvgutils::LogLevel::TRACE>(
            "PATCH GENERATION GS", "Patch " + std::to_string(patch.patchIndex_) + " axis " + std::to_string(axis) +
                                       " total inter-patch distortion: " + std::to_string(total_dist[axis]) + ".\n");

        // If bucket has more points, sort them using morton addr and append to the end of the sorted index list //TODO: Try different ways?
        if (!buckets.empty()) {
            std::vector<std::pair<uint64_t, uint64_t>> remaining_points;
            for (const auto& [key, point_index] : buckets) {
                remaining_points.emplace_back(get_morton_addr(point_index), point_index);
            }
            std::sort(remaining_points.begin(), remaining_points.end());
            for (size_t i = matched_point_count; i < patch.point_indices_.size(); ++i) {
                sorted_indices[axis][i] = remaining_points[i - matched_point_count].second;
            }
        }
    }

    auto min_dist_axis = std::distance(total_dist.begin(), std::min_element(total_dist.begin(), total_dist.end()));
    patch.point_indices_ = std::move(sorted_indices[min_dist_axis]);
    patch.point_morton_addr_.clear();

    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>(
        "PATCH GENERATION GS", "Patch " + std::to_string(patch.patchIndex_) + " min inter-patch distortion axis: " + std::to_string(min_dist_axis) + " (" +
                                   std::to_string(total_dist[min_dist_axis]) + ").\n");
}

}

namespace {

// Patch merging as TMC2 GS (PCCGSPatchGenerator::mergePatchesByAABB / isMergeFeasible, release-28.0): the patches, in
// block order (x, y, z) per SH bit depth reduction, are merged pairwise by greedy first fit, at most two passes: a patch
// takes the first later patch of the same SH bit depth reduction such that the box around the points of both, with its
// minimum rounded down to the raw 3D offset step, is smaller than 2^encoder2Dbitdepth on every axis. The merged patch
// starts at that rounded minimum. (TMC2 rounds to 2^(geo3D - bit count minus1), twice the step it signals; here the
// signalled step.)
void mergePatches(FrameContext& frame) {
    struct Box {
        std::array<uint64_t, 3> min, max;
        Patch* patch;
    };
    const uint64_t boxSize = 1ULL << p_->encoder2Dbitdepth;
    const uint64_t step = 1ULL << (p_->geoPrecisionInput - 1 - p_->raw3dOffsetAxisBitCountMinus1);
    std::vector<Box> boxes;
    boxes.reserve(frame.sortedPatchListGS.size());
    for (auto& ref : frame.sortedPatchListGS) {
        Patch& patch = ref.get();
        Box b{{UINT64_MAX, UINT64_MAX, UINT64_MAX}, {0, 0, 0}, &patch};
        for (const uint64_t i : patch.point_indices_) {
            for (size_t a = 0; a < 3; ++a) {
                b.min[a] = std::min<uint64_t>(b.min[a], frame.geometryGS[i][a]);
                b.max[a] = std::max<uint64_t>(b.max[a], frame.geometryGS[i][a]);
            }
        }
        boxes.push_back(b);
    }
    std::stable_sort(boxes.begin(), boxes.end(), [](const Box& a, const Box& b) {
        if (a.patch->shBitdepthDelta_ != b.patch->shBitdepthDelta_) return a.patch->shBitdepthDelta_ < b.patch->shBitdepthDelta_;
        return a.patch->origin_ < b.patch->origin_;
    });
    // Merged patches live in mergedStore (stable addresses); point lists are moved from the absorbed patches.
    std::deque<Patch> mergedStore;
    for (int pass = 0; pass < 2; ++pass) {
        std::vector<bool> used(boxes.size(), false);
        std::vector<Box> next;
        next.reserve(boxes.size());
        size_t merges = 0;
        for (size_t i = 0; i < boxes.size(); ++i) {
            if (used[i]) continue;
            const Box& a = boxes[i];
            bool merged = false;
            for (size_t j = i + 1; j < boxes.size() && !merged; ++j) {
                if (used[j] || boxes[j].patch->shBitdepthDelta_ != a.patch->shBitdepthDelta_) continue;
                const Box& b = boxes[j];
                Box u{{}, {}, nullptr};
                bool fits = true;
                for (size_t ax = 0; ax < 3; ++ax) {
                    u.min[ax] = std::min(a.min[ax], b.min[ax]) / step * step;
                    u.max[ax] = std::max(a.max[ax], b.max[ax]);
                    fits = fits && (u.max[ax] - u.min[ax] < boxSize);
                }
                if (!fits) continue;
                Patch& np = mergedStore.emplace_back(0, 0, 0, 0);
                np.shBitdepthDelta_ = a.patch->shBitdepthDelta_;
                np.origin_ = u.min;
                np.point_indices_ = std::move(a.patch->point_indices_);
                np.point_indices_.insert(np.point_indices_.end(), b.patch->point_indices_.begin(), b.patch->point_indices_.end());
                np.point_morton_addr_ = std::move(a.patch->point_morton_addr_);
                np.point_morton_addr_.insert(np.point_morton_addr_.end(), b.patch->point_morton_addr_.begin(), b.patch->point_morton_addr_.end());
                a.patch->point_indices_.clear();
                b.patch->point_indices_.clear();
                // the box of the points (not rounded), as TMC2 findMinMaxIn2Patches
                for (size_t ax = 0; ax < 3; ++ax) u.min[ax] = std::min(a.min[ax], b.min[ax]);
                u.patch = &np;
                next.push_back(u);
                used[i] = used[j] = true;
                merged = true;
                ++merges;
            }
            if (!merged) next.push_back(a);
        }
        boxes = std::move(next);
        if (merges == 0) break;
    }
    // Rebuild the patch list: unique keys (bit 63) that cannot collide with the cell keys (bits 0-55).
    std::unordered_map<uint64_t, Patch> rebuilt;
    frame.sortedPatchListGS.clear();
    uint16_t index = 0;
    for (const Box& b : boxes) {
        Patch& src = *b.patch;
        Patch np(index, src.origin_[0] >> p_->encoder2Dbitdepth, src.origin_[1] >> p_->encoder2Dbitdepth,
                 src.origin_[2] >> p_->encoder2Dbitdepth);
        np.origin_ = src.origin_;
        np.shBitdepthDelta_ = src.shBitdepthDelta_;
        np.point_indices_ = std::move(src.point_indices_);
        np.point_morton_addr_ = std::move(src.point_morton_addr_);
        rebuilt.emplace((1ULL << 63U) | index, std::move(np));
        ++index;
    }
    frame.patchListGS = std::move(rebuilt);
    for (auto& [key, patch] : frame.patchListGS) frame.sortedPatchListGS.push_back(std::ref(patch));
    std::sort(frame.sortedPatchListGS.begin(), frame.sortedPatchListGS.end(),
              [](const auto& a, const auto& b) { return a.get().patchIndex_ < b.get().patchIndex_; });
    uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>("PATCH GENERATION GS", "Frame " + std::to_string(frame.frameId) +
                                                     " patches after merging: " + std::to_string(frame.patchListGS.size()) + ".\n");
}

}  // namespace (merge)

void PatchGeneration::generateFramePatches(std::shared_ptr<FrameContext> frame) {
        uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("PATCH GENERATION GS",
                                                     "Generate patches for frame " + std::to_string(frame->frameId) + ".\n");

    const uint8_t shift = static_cast<uint8_t>(p_->encoder2Dbitdepth);
    uint16_t patch_index = 0;
    // Adaptive SH quantization: the points of a cell with different SH bit depth reductions go to different patches
    // (one rpdu_sh_bitdepth_delta per patch, as TMC2 GS splitPatchesAdaptiveQuantization), keyed by bits 48-55.
    const std::vector<uint8_t>& shBitDepthDelta = frame->uvgframe->adaptMeta.shBitDepthDelta;
    for (size_t i = 0; i < frame->geometryGS.size(); ++i) {
        const uint64_t x_offset = static_cast<uint64_t>(frame->geometryGS[i][0]) >> shift;
        const uint64_t y_offset = static_cast<uint64_t>(frame->geometryGS[i][1]) >> shift;
        const uint64_t z_offset = static_cast<uint64_t>(frame->geometryGS[i][2]) >> shift;
        const uint64_t delta = shBitDepthDelta.empty() ? 0 : shBitDepthDelta[i];
        const uint64_t patchkey = (delta << 48U) | (x_offset << 32U) | (y_offset << 16U) | z_offset;

        auto [it, inserted] = frame->patchListGS.try_emplace(patchkey, Patch(patch_index, x_offset, y_offset, z_offset));
        if (inserted) {
            ++patch_index;
            it->second.shBitdepthDelta_ = static_cast<uint8_t>(delta);
            it->second.origin_ = {x_offset << shift, y_offset << shift, z_offset << shift};
            frame->sortedPatchListGS.push_back(std::ref(it->second));
            
        }
        it->second.point_indices_.push_back(i);
        if (p_->enableInterPatchSorting) {
            it->second.point_morton_addr_.push_back(mortonAddr(frame->geometryGS[i], 0));
        }
        
        // If reference frame is available, store the reference patch index for inter-patch sorting
        if (frame->reference_frame_) { // TODO: ref patch should be colocated in the final frame, patchkey match does not guarantee that the reference patch is the same as the current patch, but it is a good approximation for now
            // Try to find the reference patch in the reference frame's patch list using patchkey
            auto ref_it = frame->reference_frame_->patchListGS.find(patchkey);
            if (ref_it != frame->reference_frame_->patchListGS.end()) {
                it->second.reference_patch_ = &ref_it->second;
            }
        }
    }

    if (p_->patchMerging) {
        mergePatches(*frame);
    }

    // Sort the points of each patch. The patches are independent: they are sorted in parallel, the largest first so
    // that the threads end together.
    std::vector<size_t> sortOrder(frame->sortedPatchListGS.size());
    std::iota(sortOrder.begin(), sortOrder.end(), size_t(0));
    std::stable_sort(sortOrder.begin(), sortOrder.end(), [&](size_t a, size_t b) {
        return frame->sortedPatchListGS[a].get().point_indices_.size() > frame->sortedPatchListGS[b].get().point_indices_.size();
    });
    uvgutils::parallelFor(sortOrder.size(), p_->nbThreadGSPart, [&](size_t orderIndex) {
        auto& patch_ref = frame->sortedPatchListGS[sortOrder[orderIndex]];
        if(p_->enableInterPatchSorting && patch_ref.get().reference_patch_) {
            // Use inter-patch sorting if a valid reference patch is available
            interSort(patch_ref, *patch_ref.get().reference_patch_, *frame, *frame->reference_frame_);
        }
        else {
            nnSort(patch_ref, frame->geometryGS);
        }
    });

    if (p_->patchOrderShGroups) {
        // TMC2 GS packing order: by SH bit depth reduction, then by size.
        std::stable_sort(frame->sortedPatchListGS.begin(), frame->sortedPatchListGS.end(), [](const auto& a, const auto& b) {
            if (a.get().shBitdepthDelta_ != b.get().shBitdepthDelta_) return a.get().shBitdepthDelta_ < b.get().shBitdepthDelta_;
            return a.get().point_indices_.size() > b.get().point_indices_.size();
        });
    } else {
        std::sort(frame->sortedPatchListGS.begin(), frame->sortedPatchListGS.end(),
                  [](const auto& a, const auto& b) { return a.get().point_indices_.size() > b.get().point_indices_.size(); });
    }

    uvgutils::Logger::log<uvgutils::LogLevel::INFO>(
        "PATCH GENERATION GS", "Frame " + std::to_string(frame->frameId) + " Patches: " + std::to_string(frame->patchListGS.size()) +
                                   ", points: " + std::to_string(frame->geometryGS.size()) + ".\n");
}

}  // namespace uvgvpccgs_enc
