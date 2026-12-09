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

/// \file Internal encoder types: Patch, FrameContext, GOF.

#pragma once

#include <algorithm>
#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <semaphore>
#include <sstream>
#include <string>
#include <vector>
#include <span>

#include "uvgformat/uvgFrame.hpp"
#include "uvgformat/uvgFramePayload.hpp"
#include "uvgutils/utils.hpp"
#include "constants.hpp"
#include "parameters.hpp"

namespace uvgvpcc_enc {

enum class PatchType {
    I_INTRA,
    P_INTRA,
    P_INTER
};

enum class FrameType {
    I,
    P
};


// Refine segmentation structures needed for centralized memory
enum class RSVoxClass : uint8_t {
    NO_EDGE = 0x00,        // one ppi-vaue in a voxel
    INDIRECT_EDGE = 0x01,  // adjcent voxels of M_DIRECT_EDGE, S_DIRECT_EDGE
    M_DIRECT_EDGE = 0x10,  // multiple points && more than one ppi-value in a voxel
    S_DIRECT_EDGE = 0x11   // single-point in a voxel, considered as a direct edge-voxel
};

struct RSVoxelAttribute {
    std::array<uint32_t, 6> score_;
    // Voxel score is a PPI histogram : how many points inside the voxel is associated with each projection planes //
    PPI ppi_;
    RSVoxClass class_;

    RSVoxelAttribute():
        score_{0}, ppi_(PPI::ppi0), class_(RSVoxClass::NO_EDGE) {}
};

// Compact descriptor sharing a single contiguous neighbor buffer across ADJ_List, IDEV_List, and ADJList4PS.
// Since adjacentPointsSearchFlat has at most 122 shifts, each neighbor count fits in a uint8_t.
struct RSVoxelNeighborSpan {
    uint32_t offset = 0;
    uint8_t adjCount = 0;
    uint8_t idevCount = 0;
    uint8_t psCount = 0;
};

// Contiguous Compressed Sparse Row (CSR) representation for 2D lists (replaces std::vector<std::vector<size_t>>).
struct FlatCSR {
    std::vector<uint32_t> offsets;
    std::vector<uint32_t> data;
    void clear() {
        offsets.clear();
        data.clear();
    }
    void releaseMemory() {
        std::vector<uint32_t>().swap(offsets);
        std::vector<uint32_t>().swap(data);
    }
    inline size_t size() const noexcept {
        return offsets.empty() ? 0 : offsets.size() - 1;
    }
    inline std::span<const uint32_t> operator[](size_t row) const noexcept {
        return {data.data() + offsets[row], offsets[row + 1] - offsets[row]};
    }
    inline std::span<uint32_t> operator[](size_t row) noexcept {
        return {data.data() + offsets[row], offsets[row + 1] - offsets[row]};
    }
};


// Forward declaration to break the FrameContext <-> GOF circular dependency.
struct GOF;

// A patch is a 3D object. Though, the word 'patch' can refer to the "2D version" of this patch
struct Patch {
    size_t patchIndex_;
    PPI patchPpi_;  // viewId

    size_t normalAxis_;     // x
    size_t tangentAxis_;    // y
    size_t bitangentAxis_;  // z

    size_t posU_;  // u1_ minU_       // tangential shift
    size_t posV_;  // v1_ minV_       // bitangential shift
    size_t posD_;  // d1_ minD_       // depth shift

    bool projectionMode_;  // 0: related to the min depth value; 1: related to the max value

    size_t sizeD_;  // while posD_ is the minimum 'depth', sizeD_ store the maximum depth.

    std::vector<uint8_t> ppBlockOccupancyMap_;  // Patch occupancy map at the patch packing block level (size: widthInPPBlk_ * heightInPPBlk_)

    size_t widthInPixel_ = 0;   // size for U  // width of the patch occupancy map (in pixels)
    size_t heightInPixel_ = 0;  // size for V  // height of the patch occupancy map (in pixels)
    size_t exactWidthInPixel_ = 0;   // maxU - minU + 1, before the rounding of widthInPixel_ (TMC2 sizeU)
    size_t exactHeightInPixel_ = 0;  // maxV - minV + 1, before the rounding of heightInPixel_ (TMC2 sizeV)

    size_t widthInPPBlk_;  // sizeU0_   Width in term of patch packing block (not related to the occupancy map downscaling factor)
    size_t heightInPPBlk_;  // sizeV0_  Height in term of patch packing block (not related to the occupancy map downscaling factor)
                           
    size_t omPPPosX_;  // u0_ 2dPosX Position in the occupancy map in term of patch packing block (not related to the occupancy map downscaling factor)
    size_t omPPPosY_;  // v0_ 2dPosY

    bool axisSwap_;  // patch orientation    // in canvas atlas  (false default, true axis swap)

    // Depth of the near layer: the coordinate of the point along the normal axis, in the type of the input coordinates. g_infiniteDepth,
    // the maximum of that type, marks an empty pixel, so it must not be a valid coordinate.
    std::vector<typeGeometryInput> depthL1_;  // depth value First layer
    std::vector<typeGeometryInput> depthL2_;  // depth value Second layer

    // Index of the point in the point cloud, to read its attribute during the attribute map generation. TMC2 keeps the same index
    // (PCCPatch::depth0PCidx_) for its surfaceSeparation tool (off in the CTC): it lowers the surface thickness of a patch until the far
    // layer points have colours close to those of their near layer points.
    std::vector<typeVoxelId> depthPointIdxL1_;
    std::vector<typeVoxelId> depthPointIdxL2_;

    // inter packing //
    PatchType patchType = PatchType::I_INTRA;
    size_t area_ = 0;  // exactWidthInPixel_ * exactHeightInPixel_

    // Position at matching time (matchingIndex_) of the patch of the previous frame matched with this patch, INVALID_PATCH_INDEX
    // when the patch is not matched (no patch of the same PPI with an IoU above gpaTresholdIoU).
    size_t bestMatchIdx = INVALID_PATCH_INDEX;
    // Position of the patch in its frame patch list when the patches of the GOF are matched: the bestMatchIdx of the next frame refers to
    // this position, while the packing reorders the list afterwards.
    size_t matchingIndex_ = INVALID_PATCH_INDEX;
    // The patch belongs to a chain of matched patches starting at the first frame of the GOF (union patch candidates).
    bool isChained_ = false;
    // Index of the union patch of the chain of the patch, INVALID_PATCH_INDEX outside the packed chains.
    size_t unionPatchReferenceIdx = INVALID_PATCH_INDEX;

    bool isDiscarded = false;  // Not packed, hence not coded: wider than mapWidth, or no room left with dynamicMapHeight=false

    void setAxis(size_t normalAxis, size_t tangentAxis, size_t bitangentAxis, bool projectionMode) {
        normalAxis_ = normalAxis;
        tangentAxis_ = tangentAxis;
        bitangentAxis_ = bitangentAxis;
        projectionMode_ = projectionMode;  // TODO(lf): projection mode optimization per patch
    }

    inline void setPatchPpiAndAxis(const PPI patchPpi) {
        patchPpi_ = patchPpi;
        // now set the other variables according to the viewId
        switch (patchPpi_) {
            case PPI::ppi0:
                setAxis(0, 2, 1, 0);
                break;
            case PPI::ppi1:
                setAxis(1, 2, 0, 0);
                break;
            case PPI::ppi2:
                setAxis(2, 0, 1, 0);
                break;
            case PPI::ppi3:
                setAxis(0, 2, 1, 1);
                break;
            case PPI::ppi4:
                setAxis(1, 2, 0, 1);
                break;
            case PPI::ppi5:
                setAxis(2, 0, 1, 1);
                break;
            default:
                throw std::runtime_error("ViewId (" + std::to_string(toIndex(patchPpi)) + ") not allowed... exiting");
                break;
        }
    }

    std::string toString() const {
        std::stringstream str;
        str << "patchIndex=" << patchIndex_;
        str << ", patchPpi=" << toIndex(patchPpi_);
        str << ", normalAxis=" << normalAxis_;
        str << ", tangentAxis=" << tangentAxis_;
        str << ", bitangentAxis=" << bitangentAxis_;
        str << ", projectionMode=" << projectionMode_;
        str << ", minU=" << posU_;
        str << ", minV=" << posV_;
        str << ", minD=" << posD_;
        str << ", sizeD=" << sizeD_;
        str << ", sizeU=" << widthInPixel_;
        str << ", sizeV=" << heightInPixel_;
        str << ", sizeUom=" << widthInPPBlk_;
        str << ", sizeVom=" << heightInPPBlk_;
        str << ", omPPPosX_=" << omPPPosX_;
        str << ", omPPPosY_=" << omPPPosY_;
        str << ", axisSwap=" << axisSwap_;
        return str.str();
    }
};

/// Packing order of two patches, as TMC2 PCCPatch::gt: the larger maximum dimension first, then the larger minimum dimension, then the
/// lower patch index. The index makes the order total, so patches of equal size keep the same order whatever the sort implementation.
inline bool isPackedBefore(const size_t widthA, const size_t heightA, const size_t indexA, const size_t widthB, const size_t heightB,
                           const size_t indexB) {
    const size_t maxA = std::max(widthA, heightA);
    const size_t maxB = std::max(widthB, heightB);
    if (maxA != maxB) {
        return maxA > maxB;
    }
    const size_t minA = std::min(widthA, heightA);
    const size_t minB = std::min(widthB, heightB);
    if (minA != minB) {
        return minA > minB;
    }
    return indexA < indexB;
}



/// @brief Encoder-internal per-frame state.
///
/// Holds a shared_ptr to the user's uvgFrame (zero-copy ownership) plus all
/// encoder bookkeeping. The reference members pointsGeometry and pointsAttribute
/// are bound at construction to the geometry/attribute vectors inside the
/// uvgFrame payload, providing direct access with the same syntax as the old
/// Frame struct. Both are non-const because the encoder clears their contents
/// after use to release memory (via swap-with-empty).
struct FrameContext {
    // ---- User payload (shared ownership, zero-copy) ----
    // Declared first so references below are bound to valid memory.
    std::shared_ptr<uvgformat::uvgFrame> uvgframe;

    // ---- Convenience references into the payload (non-owning, bound at construction) ----
    std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry;
    std::vector<uvgutils::VectorN<uint8_t, 3>>& pointsAttribute;

    // ---- Encoder-assigned identity ----
    size_t frameId;
    size_t gofId;
    size_t frameNumber;  // copied from uvgframe->frameNumber
    FrameType frameType;

    // ---- Encoder lifecycle ----
    std::weak_ptr<GOF> gof;
    std::shared_ptr<std::counting_semaphore<UINT16_MAX>> conccurentFrameSem;

    // ---- Map sizing ----
    size_t mapHeight;
    size_t mapHeightDS;

    // ---- Centralized memory pointers (set by GOF::setFrameMemoryPtrs) ----
    // Comments: producing stage --> consuming stage, then the PPI attribution that uses the buffer. Fast: SBPA without the refine
    // segmentation of the internal voxels (useSBPA && !applyRSOnInternalVoxels), Fast & Slow: whatever the PPI attribution.
    // voxChildIdToVoxParentId: for each internal voxel, the external voxel whose PPI it took (childPPIAttribution), read by the LPS
    // connected component filling.
    std::vector<size_t>* voxChildIdToVoxParentId = nullptr;        // Slicing --> PS       // Fast only
    std::vector<size_t>* parentVoxelIdToVoxelId = nullptr;          // Slicing --> PS       // Fast only
    FlatCSR* ADJList4PS = nullptr;                                    // Fast & Slow
    std::vector<RSVoxelAttribute>* rsVoxAttributeList = nullptr;        // Fast & Slow    
    FlatCSR* voxelsInRSVoxels = nullptr;                             // Fast & Slow
    
    std::vector<uvgutils::VectorN<typeGeometryInput, 3>>* voxelsGeometry = nullptr;
    std::vector<typeVoxelId>* pointsIdToVoxelId = nullptr;
    std::vector<PPI>* voxelsPPIs = nullptr;
    std::vector<PPI>* pointsPPIs = nullptr;

    std::vector<Patch>* patchList;
    std::vector<uint8_t>* occupancyMap;
    std::vector<uint8_t>* occupancyMapColored;
    std::vector<uint8_t>* occupancyMapDS;
    std::vector<uint8_t>* geometryMapL1;
    std::vector<uint8_t>* geometryMapL2;
    std::vector<uint8_t>* attributeMapL1;
    std::vector<uint8_t>* attributeMapL2;

    FrameContext(const size_t frameId, std::shared_ptr<uvgformat::uvgFrame> frame)
        : uvgframe(std::move(frame))
        , pointsGeometry(uvgformat::getGeometryRgb(uvgframe->payload).geometry)
        , pointsAttribute(uvgformat::getGeometryRgb(uvgframe->payload).attribute)
        , frameId(frameId)
        , gofId(0)
        , frameNumber(uvgframe->frameNumber)
        , frameType( (p_->interPatchPacking || p_->constrainedPatchPacking) ? (frameId%p_->sizeGOF == 0 ? FrameType::I : FrameType::P) : FrameType::I)
        , mapHeight(p_->minimumMapHeight)
        , mapHeightDS(p_->minimumMapHeight / p_->occupancyMapDSResolution)
        , patchList(nullptr)
        , occupancyMap(nullptr)
        , occupancyMapColored(nullptr)
        , occupancyMapDS(nullptr)
        , geometryMapL1(nullptr)
        , geometryMapL2(nullptr)
        , attributeMapL1(nullptr)
        , attributeMapL2(nullptr) {}

    ~FrameContext() {
        if (conccurentFrameSem) {
            conccurentFrameSem->release();
        }
    }

    void printInfo() const;
};


struct GOF {
    std::vector<std::shared_ptr<FrameContext>> frames;
    size_t nbFrames = 0;
    size_t gofId;

    size_t mapHeightGOF = 0;
    size_t mapHeightDSGOF = 0;

    std::vector<uint8_t> bitstreamOccupancy;
    std::vector<uint8_t> bitstreamGeometry;
    std::vector<uint8_t> bitstreamAttribute;

    // Centralized memory handling //
    std::array<std::vector<size_t>, MAX_GOF_SIZE>* frameVoxChildIdToVoxParentIds;
    std::array<std::vector<size_t>, MAX_GOF_SIZE>* frameParentPointsIndexInPGs;
    std::array<FlatCSR, MAX_GOF_SIZE>* frameADJList4PSs;
    std::array<std::vector<RSVoxelAttribute>, MAX_GOF_SIZE>* frameRSVoxAttributeLists;
    std::array<FlatCSR, MAX_GOF_SIZE>* frameVoxelsInRSVoxels;

    std::array<std::vector<uvgutils::VectorN<typeGeometryInput, 3>>, MAX_GOF_SIZE>* frameVoxelsGeometry;
    std::array<std::vector<typeVoxelId>, MAX_GOF_SIZE>* framePointsIdToVoxelId;
    std::array<std::vector<PPI>, MAX_GOF_SIZE>* frameVoxelsPPIs;
    std::array<std::vector<PPI>, MAX_GOF_SIZE>* framePointsPPIs;   

    std::array<std::vector<Patch>, MAX_GOF_SIZE>* framePatches;
    std::array<std::vector<uint8_t>, MAX_GOF_SIZE>* frameOccupancyMaps;
    std::array<std::vector<uint8_t>, MAX_GOF_SIZE>* frameOccupancyMapsColor;
    std::array<std::vector<uint8_t>, MAX_GOF_SIZE>* frameOccupancyMapsDS;
    std::array<std::vector<uint8_t>, MAX_GOF_SIZE>* frameGeometryMapsL1;
    std::array<std::vector<uint8_t>, MAX_GOF_SIZE>* frameGeometryMapsL2;
    std::array<std::vector<uint8_t>, MAX_GOF_SIZE>* frameAttributeMapsL1;
    std::array<std::vector<uint8_t>, MAX_GOF_SIZE>* frameAttributeMapsL2;

    GOF(const size_t& gofId);
    void setFrameMemoryPtrs(std::shared_ptr<FrameContext>& frame);
    ~GOF();
};

}  // namespace uvgvpcc_enc
