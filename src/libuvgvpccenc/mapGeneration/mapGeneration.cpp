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

/// \file Entry point for the map generation process. Use the 2D location of the patch obtained during patch packing to create the occupancy,
/// geometry and attribute 2D maps.

#include "mapGeneration.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "bgFillAttribute.hpp"
#include "bgFillGeometry.hpp"
#include "utils/fileExport.hpp"
#include "utils/parameters.hpp"
#include "uvgutils/log.hpp"
#include "uvgutils/utils.hpp"
#include "utils/types.hpp"

using namespace uvgvpcc_enc;

namespace {

/// Downscale the full-resolution occupancy map by occBlkSize: a block is occupied if any of its pixels is occupied.
/// TMC2 equivalent: PCCEncoder::generateOccupancyMapVideo (PCCEncoder.cpp), non-EOM path with occupancyPrecision = occBlkSize.
// lf: Notice that the current implementation of the occupancy map refinement does not remove the involved points from their patch.
template <uint8_t occBlkSize>
void occupancyMapDownscaling(const size_t& mapHeight, std::vector<uint8_t>& occupancyMap, std::vector<uint8_t>& occupancyMapDS) {
    const size_t mapWidth = p_->mapWidth;

    uint8_t* occMap = occupancyMap.data();
    uint8_t* occMapDS = occupancyMapDS.data();
    if constexpr (occBlkSize == 2) {
        const size_t mapWidthDS = mapWidth >> 1U;
        const size_t mapHeightDS = mapHeight >> 1U;
        for (size_t yDS = 0; yDS < mapHeightDS; ++yDS) {
            const size_t yOffset = (yDS * mapWidth) << 1U;
            for (size_t xDS = 0; xDS < mapWidthDS; ++xDS) {
                const size_t xOffset = xDS << 1U;
                uint8_t* blockPtr = occMap + yOffset + xOffset;
                occMapDS[yDS * mapWidthDS + xDS] =
                    blockPtr[0] | blockPtr[1] | blockPtr[mapWidth] | blockPtr[mapWidth + 1];

                // lf: not supported anymore. In the future, do it in the patch occupancy map generation
                // if (sum >= p_->omRefinementTreshold2) {
                //     occMapDS[yDS * mapWidthDS + xDS] = 1U;
                // } else {
                //     occMapDS[yDS * mapWidthDS + xDS] = 0U;
                //     // Update the occupancy map (lf: usefull for BBPE attribute background filling)
                //     std::fill_n(blockPtr, 2, 0U);
                //     std::fill_n(blockPtr + mapWidth, 2, 0U);
                // }
            }
        }
    } else if constexpr (occBlkSize == 4) {
        const size_t mapWidthDS = mapWidth >> 2U;
        const size_t mapHeightDS = mapHeight >> 2U;
        for (size_t yDS = 0; yDS < mapHeightDS; ++yDS) {
            const size_t yOffset = (yDS * mapWidth) << 2U;
            for (size_t xDS = 0; xDS < mapWidthDS; ++xDS) {
                const size_t xOffset = xDS << 2U;
                uint8_t* blockPtr = occMap + yOffset + xOffset;
                occMapDS[yDS * mapWidthDS + xDS] =
                    blockPtr[0] | blockPtr[1] | blockPtr[2] | blockPtr[3] |
                    blockPtr[mapWidth] | blockPtr[mapWidth + 1] | blockPtr[mapWidth + 2] | blockPtr[mapWidth + 3] |
                    blockPtr[2 * mapWidth] | blockPtr[2 * mapWidth + 1] | blockPtr[2 * mapWidth + 2] | blockPtr[2 * mapWidth + 3] |
                    blockPtr[3 * mapWidth] | blockPtr[3 * mapWidth + 1] | blockPtr[3 * mapWidth + 2] | blockPtr[3 * mapWidth + 3];

                // lf: not supported anymore. In the future, do it in the patch occupancy map generation
                // if (sum >= p_->omRefinementTreshold4) {
                //     occMapDS[yDS * mapWidthDS + xDS] = 1U;
                // } else {
                //     occMapDS[yDS * mapWidthDS + xDS] = 0U;
                //     // Update the occupancy map (lf: usefull for BBPE attribute background filling)
                //     std::fill_n(blockPtr, 4, 0U);
                //     std::fill_n(blockPtr + 1 * mapWidth, 4, 0U);
                //     std::fill_n(blockPtr + 2 * mapWidth, 4, 0U);
                //     std::fill_n(blockPtr + 3 * mapWidth, 4, 0U);
                // }
            }
        }
    } else {
        assert(false && "Unsupported block size for occupancy map downscaling");
    }
}
/// Write one patch into the full-resolution occupancy map, the geometry maps (depth relative to the patch minimum depth) and the
/// attribute maps (RGB, planar).
/// TMC2 equivalent: PCCEncoder::generateOccupancyMap, PCCEncoder::generateIntraImage and PCCEncoder::generateAttributeVideo
/// (PCCEncoder.cpp).
/// Differences from TMC2: attributes are the colours of the input points of each pixel (no reconstruction, no transferColors and no
/// presmoothPointCloudColor); the occupancy map is written in the same pass as the geometry and attribute maps; no maxDepth check (the
/// depth range is bounded during patch segmentation).
template <bool doubleLayer, bool axisSwap>
void writePatchT(const uvgvpcc_enc::Patch& patch, const size_t& imageSize, const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame) {
    const size_t patchWidth = patch.widthInPixel_;
    const size_t patchHeight = patch.heightInPixel_;
    const size_t omX = patch.omPPPosX_ * p_->patchPackingBlockSize;
    const size_t omY = patch.omPPPosY_ * p_->patchPackingBlockSize;
    const size_t mapWidth = p_->mapWidth;
    const size_t imageSize2 = 2 * imageSize;

    const auto* depthL1 = patch.depthL1_.data();
    const auto* depthPCidxL1 = patch.depthPointIdxL1_.data();
    const auto* depthL2 = patch.depthL2_.data();
    const auto* depthPCidxL2 = patch.depthPointIdxL2_.data();
    const auto& attributes = frame->pointsAttribute;

    auto* occMap = frame->occupancyMap->data();
    auto* geomL1 = frame->geometryMapL1->data();
    auto* attrL1 = frame->attributeMapL1->data();
    auto* geomL2 = frame->geometryMapL2->data();
    auto* attrL2 = frame->attributeMapL2->data();

    const bool exportFiles = p_->exportIntermediateFiles;
    auto* occMapColored = exportFiles ? frame->occupancyMapColored->data() : nullptr;
    const auto patchColorId = static_cast<uint8_t>(patch.patchIndex_ + 1);

    const size_t extW = axisSwap ? patchHeight : patchWidth;
    const size_t extH = axisSwap ? patchWidth  : patchHeight;
    assert(omX + extW <= mapWidth);
    assert(omY + extH <= imageSize / mapWidth);

    for (size_t v = 0; v < patchHeight; ++v) {
        const size_t vOffset = v * patchWidth;
        for (size_t u = 0; u < patchWidth; ++u) {
            const size_t patchPos = u + vOffset;
            const auto depth = depthL1[patchPos];
            if (depth == g_infiniteDepth) continue;

            const size_t x = axisSwap ? v : u;
            const size_t y = axisSwap ? u : v;
            const size_t mapPos = omX + x + (omY + y) * mapWidth;

            occMap[mapPos] = 1U;
            if (exportFiles) {
                occMapColored[mapPos] = patchColorId;
            }

            const auto& attrL1Val = attributes[depthPCidxL1[patchPos]];
            geomL1[mapPos] = depth;
            attrL1[mapPos] = attrL1Val[0];
            attrL1[mapPos + imageSize] = attrL1Val[1];
            attrL1[mapPos + imageSize2] = attrL1Val[2];

            if constexpr (doubleLayer) {
                const auto& attrL2Val = attributes[depthPCidxL2[patchPos]];
                geomL2[mapPos] = depthL2[patchPos];
                attrL2[mapPos] = attrL2Val[0];
                attrL2[mapPos + imageSize] = attrL2Val[1];
                attrL2[mapPos + imageSize2] = attrL2Val[2];
            }
        }
    }
}

/// Write all the patches of a frame in the maps, then release the per-patch depth buffers.
/// TMC2 equivalent: PCCEncoder::generateOccupancyMap, PCCEncoder::generateIntraImage and PCCEncoder::generateAttributeVideo
/// (PCCEncoder.cpp), loops over the patches.
void writePatches(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame, const size_t& gofMapsHeight) {
    const size_t imageSize = p_->mapWidth * gofMapsHeight;

    if (p_->doubleLayer) {
        for (const uvgvpcc_enc::Patch& patch : *frame->patchList) {
            if (patch.axisSwap_) {
                writePatchT<true, true>(patch, imageSize, frame);
            } else {
                writePatchT<true, false>(patch, imageSize, frame);
            }
        }
    } else {
        for (const uvgvpcc_enc::Patch& patch : *frame->patchList) {
            if (patch.axisSwap_) {
                writePatchT<false, true>(patch, imageSize, frame);
            } else {
                writePatchT<false, false>(patch, imageSize, frame);
            }
        }
    }
    if (p_->exportIntermediateFiles) {
        FileExport::exportImageOccupancy(frame);
        FileExport::exportImageAttribute(frame);
        FileExport::exportImageGeometry(frame);
    }
    for (uvgvpcc_enc::Patch& patch : *frame->patchList) {
        std::vector<typeGeometryInput>().swap(patch.depthL1_);
        std::vector<typeGeometryInput>().swap(patch.depthL2_);
        std::vector<typeVoxelId>().swap(patch.depthPointIdxL1_);
        std::vector<typeVoxelId>().swap(patch.depthPointIdxL2_);
        std::vector<uint8_t>().swap(patch.ppBlockOccupancyMap_);
    }    
}
/// Allocate the occupancy, geometry and attribute maps of a frame and set their background value.
/// TMC2 equivalent: the image resize and image.set( 0 ) in PCCEncoder::generateIntraImage and PCCEncoder::generateAttributeVideo
/// (PCCEncoder.cpp).
/// Differences from TMC2: the background value is mapGenerationBackgroundValueGeometry / mapGenerationBackgroundValueAttribute (TMC2:
/// 0); the geometry maps are allocated directly in YUV420 size (TMC2: YUV444 image converted to YUV420 before encoding).
void allocateMaps(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame, const size_t& gofMapsHeight) {
    const size_t imageSize = p_->mapWidth * gofMapsHeight;

    if (!p_->dynamicMapHeight) {
        assert(gofMapsHeight == p_->minimumMapHeight);
    }

    frame->occupancyMap->assign(imageSize, 0U);
    if (p_->exportIntermediateFiles) {
        frame->occupancyMapColored->assign(imageSize, 0U);
    }

    const size_t imageSizeDS = imageSize / (p_->occupancyMapDSResolution * p_->occupancyMapDSResolution);
    frame->occupancyMapDS->resize(imageSizeDS + (imageSizeDS >> 1U), 0U);

    frame->geometryMapL1->resize(imageSize + (imageSize >> 1U), p_->mapGenerationBackgroundValueGeometry);
    frame->attributeMapL1->resize(static_cast<size_t>(imageSize) * 3, p_->mapGenerationBackgroundValueAttribute);

    if (p_->doubleLayer) {
        frame->geometryMapL2->resize(imageSize + (imageSize >> 1U), p_->mapGenerationBackgroundValueGeometry);
        frame->attributeMapL2->resize(static_cast<size_t>(imageSize) * 3, p_->mapGenerationBackgroundValueAttribute);
    }
}

/// RGB444 to YUV420 conversion, BT.709 full range, with the chroma computed from the 2x2 average RGB value (box filter, chroma centred
/// between the two columns and the two rows). In place.
/// TMC2 equivalent: none (replaces PCCInternalColorConverter::convertRGB44ToYUV420 (PCCInternalColorConverter.cpp), see
/// RGB444toYUV420TMC2).
/// Differences from TMC2: 2x2 box chroma filter instead of the DF_GS filter.
// TODO(lf): Why an integer only implementation is so bad in term of quality degradation? -> Probably because of PCQM
void RGB444toYUV420Direct(std::vector<uint8_t>& img, const size_t& width, const size_t& height) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("MapGeneration", "RGB444toYUV420Direct\n");

    const size_t imageSize = width * height;
    const size_t imageSizeUV = imageSize >> 2U;

    uint8_t* rChannel = img.data();
    uint8_t* gChannel = rChannel + imageSize;
    uint8_t* bChannel = gChannel + imageSize;

    // In place: Y written over R, U at the start of G, V temporarily at the start of B
    uint8_t* yChannel = rChannel;
    uint8_t* uChannel = gChannel;
    uint8_t* vChannelTemp = bChannel;

    constexpr float kYR = 0.2126F;
    constexpr float kYG = 0.7152F;
    constexpr float kYB = 0.0722F;

    constexpr float kUR = -0.114572F;
    constexpr float kUG = -0.385428F;
    constexpr float kUB = 0.5F;

    constexpr float kVR = 0.5F;
    constexpr float kVG = -0.454153F;
    constexpr float kVB = -0.045847F;

    // Rounded to the nearest integer. The clamp is needed for the chroma, whose maximum is 255.5.
    const auto round8 = [](const float value) { return static_cast<uint8_t>(std::min(value + 0.5F, 255.F)); };

    size_t idxUV = 0;

    for (size_t y = 0; y < height; y += 2) {
        const size_t row1 = y * width;
        const size_t row2 = row1 + width;

        for (size_t x = 0; x < width; x += 2) {
            const size_t i00 = row1 + x;
            const size_t i01 = i00 + 1;
            const size_t i10 = row2 + x;
            const size_t i11 = i10 + 1;

            const float r00 = static_cast<float>(rChannel[i00]);
            const float g00 = static_cast<float>(gChannel[i00]);
            const float b00 = static_cast<float>(bChannel[i00]);

            const float r01 = static_cast<float>(rChannel[i01]);
            const float g01 = static_cast<float>(gChannel[i01]);
            const float b01 = static_cast<float>(bChannel[i01]);

            const float r10 = static_cast<float>(rChannel[i10]);
            const float g10 = static_cast<float>(gChannel[i10]);
            const float b10 = static_cast<float>(bChannel[i10]);

            const float r11 = static_cast<float>(rChannel[i11]);
            const float g11 = static_cast<float>(gChannel[i11]);
            const float b11 = static_cast<float>(bChannel[i11]);

            yChannel[i00] = round8(kYR * r00 + kYG * g00 + kYB * b00);
            yChannel[i01] = round8(kYR * r01 + kYG * g01 + kYB * b01);
            yChannel[i10] = round8(kYR * r10 + kYG * g10 + kYB * b10);
            yChannel[i11] = round8(kYR * r11 + kYG * g11 + kYB * b11);

            const float avgR = 0.25F * (r00 + r01 + r10 + r11);
            const float avgG = 0.25F * (g00 + g01 + g10 + g11);
            const float avgB = 0.25F * (b00 + b01 + b10 + b11);

            uChannel[idxUV] = round8(kUR * avgR + kUG * avgG + kUB * avgB + 128.F);
            vChannelTemp[idxUV] = round8(kVR * avgR + kVG * avgG + kVB * avgB + 128.F);
            ++idxUV;
        }
    }

    std::memmove(uChannel + imageSizeUV, vChannelTemp, imageSizeUV);
    img.resize(imageSize + imageSizeUV * 2);
}

/// Clamping helpers.
// NOLINTBEGIN(readability-avoid-nested-conditional-operator)
inline float fMin(float a, float b) { return ((a) < (b)) ? (a) : (b); }
inline float fMax(float a, float b) { return ((a) > (b)) ? (a) : (b); }
inline float fClip(float x, float low, float high) { return fMin(fMax(x, low), high); }
int clamp(int v, int a, int b) { return ((v < a) ? a : ((v > b) ? b : v)); }
double clamp(double v, double a, double b) { return ((v < a) ? a : ((v > b) ? b : v)); }
// NOLINTEND(readability-avoid-nested-conditional-operator)

/// Convert the 8-bit planar RGB map to three float planes in [0, 1].
void RGBtoFloatRGB(const std::vector<uint8_t>& src, std::array<std::vector<float>, 3>& RGB444, std::size_t width, std::size_t height) {
    const std::size_t imageSize = width * height;
    const float maxValue = 255.F;
    RGB444[0].resize(imageSize);
    RGB444[1].resize(imageSize);
    RGB444[2].resize(imageSize);
    for (std::size_t i = 0; i < imageSize; ++i) {
        RGB444[0][i] = static_cast<float>(src[i]) / maxValue;
        RGB444[1][i] = static_cast<float>(src[i + imageSize]) / maxValue;
        RGB444[2][i] = static_cast<float>(src[i + 2 * imageSize]) / maxValue;
    }
}

/// Float RGB to float YUV444 with the BT.709 matrix, Y clamped to [0, 1] and U, V to [-0.5, 0.5].
/// TMC2 equivalent: PCCInternalColorConverter::convertRGBToYUV (PCCInternalColorConverter.cpp).
void convertRGBToYUV(const std::vector<float>& R, const std::vector<float>& G, const std::vector<float>& B, std::vector<float>& Y,
                     std::vector<float>& U, std::vector<float>& V) {
    std::size_t const count = R.size();
    Y.resize(count);
    U.resize(count);
    V.resize(count);
    for (std::size_t i = 0; i < count; i++) {
        Y[i] = static_cast<float>(clamp(0.212600 * R[i] + 0.715200 * G[i] + 0.072200 * B[i], 0.0, 1.0));
        U[i] = static_cast<float>(clamp(-0.114572 * R[i] - 0.385428 * G[i] + 0.500000 * B[i], -0.5, 0.5));
        V[i] = static_cast<float>(clamp(0.500000 * R[i] - 0.454153 * G[i] - 0.045847 * B[i], -0.5, 0.5));
    }
}

/// Quantise float Y (full size) and U, V (quarter size) to 8 bits: round, chroma offset 128, clip to [0, 255].
/// TMC2 equivalent: PCCInternalColorConverter::floatYUVToYUV (PCCInternalColorConverter.cpp), nbyte = 1, called once per plane.
void floatYUVToYUV(const std::vector<float>& luma, const std::vector<float>& cb, const std::vector<float>& cr, std::vector<uint8_t>& dst,
                   std::size_t width, std::size_t height) {
    const std::size_t imageSize = width * height;
    dst.resize(imageSize + (imageSize >> 1U));
    const double scale = 255.;

    // Luma //
    double offset = 0;
    for (std::size_t i = 0; i < imageSize; ++i) {
        dst[i] = static_cast<uint8_t>(
            fClip(std::round(static_cast<float>(scale * static_cast<double>(luma[i]) + offset)), 0.F, static_cast<float>(scale)));
    }

    // Chroma //
    offset = 128.;
    for (std::size_t i = 0; i < imageSize / 4; ++i) {
        dst[imageSize + i] = static_cast<uint8_t>(
            fClip(std::round(static_cast<float>(scale * static_cast<double>(cb[i]) + offset)), 0.F, static_cast<float>(scale)));
        dst[imageSize + imageSize / 4 + i] = static_cast<uint8_t>(
            fClip(std::round(static_cast<float>(scale * static_cast<double>(cr[i]) + offset)), 0.F, static_cast<float>(scale)));
    }
}

/// Horizontal taps of the 444 to 420 chroma downsampling filter.
// Horizontal filter used by TMC2 (only the filter of index 4 (4 DF_GS) is used in TMC2 (in our case))
constexpr std::array<float, 15> g_filter444to420_horizontal = {
    static_cast<float>(-0.01716352771649 * 512), static_cast<float>(0.0),
    static_cast<float>(+0.04066666714886 * 512), static_cast<float>(0.0),
    static_cast<float>(-0.09154810319329 * 512), static_cast<float>(0.0),
    static_cast<float>(0.31577823859943 * 512),  static_cast<float>(0.50453345032298 * 512),
    static_cast<float>(0.31577823859943 * 512),  static_cast<float>(0.0),
    static_cast<float>(-0.09154810319329 * 512), static_cast<float>(0.0),
    static_cast<float>(0.04066666714886 * 512),  static_cast<float>(0.0),
    static_cast<float>(-0.01716352771649 * 512)};

constexpr double g_filter444to420_horizontal_shift = 9.0;

/// Horizontal filtering of one output sample at column j0 (co-sited with the even input column), border samples clamped.
inline float downsamplingHorizontal(const std::vector<float>& img, const std::size_t width, const std::size_t i0, const std::size_t j0) {
    const float scale = 1.0F / (static_cast<float>(1U << (static_cast<std::size_t>(g_filter444to420_horizontal_shift))));
    const float offset = 0.00000000;
    const std::size_t position = static_cast<std::size_t>(g_filter444to420_horizontal.size() - 1) >> 1U;
    double value = 0;
    for (std::size_t j = 0; j < static_cast<std::size_t>(g_filter444to420_horizontal.size()); j++) {
        value +=
            static_cast<double>(g_filter444to420_horizontal[j]) *
            static_cast<double>(img[static_cast<std::size_t>(i0 * width) +
                                    static_cast<std::size_t>(clamp(static_cast<int>(j0 + j - position), 0, static_cast<int>(width - 1)))]);
    }
    return static_cast<float>((value + static_cast<double>(offset)) * static_cast<double>(scale));
}

/// Vertical taps of the 444 to 420 chroma downsampling filter (even length, centred between two rows).
// Vertical filter used by TMC2 (only the filter of index 4 (4 DF_GS) is used in TMC2 (in our case))
constexpr std::array<float, 16> g_filter444to420_vertical = {
    static_cast<float>(-0.00945406160902 * 512), static_cast<float>(-0.01539537217249 * 512), static_cast<float>(0.02360533018213 * 512),
    static_cast<float>(0.03519540819902 * 512),  static_cast<float>(-0.05254456550808 * 512), static_cast<float>(-0.08189331229717 * 512),
    static_cast<float>(0.14630826357715 * 512),  static_cast<float>(0.45417830962846 * 512),  static_cast<float>(0.45417830962846 * 512),
    static_cast<float>(0.14630826357715 * 512),  static_cast<float>(-0.08189331229717 * 512), static_cast<float>(-0.05254456550808 * 512),
    static_cast<float>(0.03519540819902 * 512),  static_cast<float>(0.02360533018213 * 512),  static_cast<float>(-0.01539537217249 * 512),
    static_cast<float>(-0.00945406160902 * 512)};

constexpr double g_filter444to420_vertical_shift = 9.0;

/// Vertical filtering of one output sample, border samples clamped.
inline float downsamplingVertical(const std::vector<float>& img, const std::size_t width, const std::size_t height, const std::size_t i0,
                                  const std::size_t j0) {
    const float offset = 0;
    const float scale = 1.F / (static_cast<float>(1U << (static_cast<std::size_t>(g_filter444to420_vertical_shift))));
    const std::size_t position = static_cast<std::size_t>(g_filter444to420_vertical.size() - 1) >> 1U;
    double value = 0;
    for (std::size_t i = 0; i < static_cast<std::size_t>(g_filter444to420_vertical.size()); i++) {
        value += static_cast<double>(g_filter444to420_vertical[i]) *
                 static_cast<double>(img[clamp(static_cast<int>(i0 + i - position), 0, static_cast<int>(height - 1)) * width + j0]);
    }
    return static_cast<float>((value + static_cast<double>(offset)) * static_cast<double>(scale));
}

/// Separable 2:1 chroma downsampling, horizontal pass then vertical pass.
/// TMC2 equivalent: PCCInternalColorConverter::downsampling (PCCInternalColorConverter.cpp) with filter 4 (DF_GS).
void downsampling(const std::vector<float>& chroma_in, std::vector<float>& chroma_out, const std::size_t widthIn,
                  const std::size_t heightIn) {
    std::size_t const widthOut = widthIn / 2;
    std::size_t const heightOut = heightIn / 2;
    std::vector<float> temp(static_cast<std::size_t>(widthOut) * static_cast<std::size_t>(heightIn));
    chroma_out.resize(static_cast<std::size_t>(widthOut) * static_cast<std::size_t>(heightOut));

    for (std::size_t i = 0; i < heightIn; i++) {
        for (std::size_t j = 0; j < widthOut; j++) {
            temp[i * widthOut + j] = downsamplingHorizontal(chroma_in, widthIn, i, j * 2);
        }
    }
    for (std::size_t i = 0; i < heightOut; i++) {
        for (std::size_t j = 0; j < widthOut; j++) {
            chroma_out[i * widthOut + j] = downsamplingVertical(temp, widthOut, heightIn, 2 * i, j);
        }
    }
}

/// RGB444 to YUV420 conversion, BT.709 full range, DF_GS chroma downsampling. Replaces the content of img.
/// TMC2 equivalent: PCCInternalColorConverter::convertRGB44ToYUV420 (PCCInternalColorConverter.cpp), configuration
/// RGB444ToYUV420_8_4 built in PCCVideoEncoder::compress (PCCVideoEncoder.cpp).
void RGB444toYUV420TMC2(std::vector<uint8_t>& img, const std::size_t& width, const std::size_t& height) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("MapGeneration", "RGB444toYUV420TMC2\n");

    std::array<std::vector<float>, 3> RGB444;
    std::array<std::vector<float>, 3> YUV444;
    std::array<std::vector<float>, 3> YUV420;

    RGBtoFloatRGB(img, RGB444, width, height);
    convertRGBToYUV(RGB444[0], RGB444[1], RGB444[2], YUV444[0], YUV444[1], YUV444[2]);
    downsampling(YUV444[1], YUV420[1], width, height);
    downsampling(YUV444[2], YUV420[2], width, height);
    floatYUVToYUV(YUV444[0], YUV420[1], YUV420[2], img, width, height);
}

}  // Anonymous namespace

namespace {

/// Group dilation of the two layers: each pixel unoccupied in the downscaled occupancy map, i.e. not reconstructed by the decoder, takes
/// the rounded mean of its two layer values in both layers, for the geometry map and the three planes of the RGB attribute map.
/// TMC2 equivalent: PCCEncoder::dilateGroupGeometryVideo and the attribute group dilation of PCCEncoder::encode (PCCEncoder.cpp).
/// Differences from TMC2: applied once per frame after the background filling, on the RGB attribute maps before the YUV conversion.
void groupDilation(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame) {
    const size_t width = p_->mapWidth;
    const size_t height = frame->mapHeight;
    const size_t ds = p_->occupancyMapDSResolution;
    const size_t widthDS = width / ds;
    const size_t planeSize = width * height;
    const std::vector<uint8_t>& occupancyDS = *frame->occupancyMapDS;
    std::vector<uint8_t>& geometryL1 = *frame->geometryMapL1;
    std::vector<uint8_t>& geometryL2 = *frame->geometryMapL2;
    std::vector<uint8_t>& attributeL1 = *frame->attributeMapL1;
    std::vector<uint8_t>& attributeL2 = *frame->attributeMapL2;
    for (size_t y = 0; y < height; ++y) {
        const size_t rowDS = (y / ds) * widthDS;
        for (size_t x = 0; x < width; ++x) {
            if (occupancyDS[rowDS + x / ds] != 0) {
                continue;
            }
            const size_t i = y * width + x;
            const auto geometryMean = static_cast<uint8_t>((geometryL1[i] + geometryL2[i] + 1) >> 1U);
            geometryL1[i] = geometryMean;
            geometryL2[i] = geometryMean;
            for (size_t c = 0; c < 3; ++c) {
                const size_t j = i + c * planeSize;
                const auto attributeMean = static_cast<uint8_t>((attributeL1[j] + attributeL2[j] + 1) >> 1U);
                attributeL1[j] = attributeMean;
                attributeL2[j] = attributeMean;
            }
        }
    }
}

}  // anonymous namespace

/// Generate the occupancy (full resolution and downscaled), geometry and attribute maps of a frame, apply the background filling and
/// convert the attribute maps to YUV420.
/// TMC2 equivalent: the map generation part of PCCEncoder::encode (PCCEncoder.cpp): generateOccupancyMap, generateOccupancyMapVideo,
/// generateGeometryVideo, generateAttributeVideo with the attribute padding, then the colour conversion in PCCVideoEncoder::compress.
/// Differences from TMC2: no reconstruction before the attribute maps, so the attribute padding also fills the pixels added by the
/// occupancy map downscaling (TMC2 recolours them); geometry padding is bgFillGeometry (TMC2: dilate3DPadding).
void MapGeneration::generateFrameMaps(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame) {
    allocateMaps(frame, frame->mapHeight);

    // Patch can be discarded if they don't fit in the maps (too small map dimensions or non dynamic map height)
    (*frame->patchList).erase(
        std::remove_if((*frame->patchList).begin(),
                    (*frame->patchList).end(),
                    [](const Patch& patch) {
                        return patch.isDiscarded;
                    }),
        (*frame->patchList).end());

    // Occupancy, geometry and attribute map generation //
    writePatches(frame, frame->mapHeight);

    if (p_->occupancyMapDSResolution == 2) {
        occupancyMapDownscaling<2>(frame->mapHeight, *frame->occupancyMap, *frame->occupancyMapDS);
    } else if (p_->occupancyMapDSResolution == 4) {
        occupancyMapDownscaling<4>(frame->mapHeight, *frame->occupancyMap, *frame->occupancyMapDS);
    } else if (p_->occupancyMapDSResolution == 1) {
        // No downscaling: copy the luma plane only, the occupancy video frame keeps its chroma planes.
        std::copy(frame->occupancyMap->begin(), frame->occupancyMap->end(), frame->occupancyMapDS->begin());
    } else {
        assert(false && "Unsupported downscaling factor for occupancy map.");
    }

    if (p_->exportIntermediateFiles) {
        FileExport::exportImageOccupancyDS(frame);
    }

    // Geometry map background filling
    bgFillGeometry(*frame->occupancyMap, *frame->occupancyMapDS, frame->mapHeight, *frame->geometryMapL1);
    if (p_->doubleLayer) {
        bgFillGeometry(*frame->occupancyMap,*frame->occupancyMapDS, frame->mapHeight, *frame->geometryMapL2);
    }

    // Attribute map background filling
    bgFillAttribute(*frame, *frame->attributeMapL1);
    if (p_->doubleLayer) {
        bgFillAttribute(*frame, *frame->attributeMapL2);
    }

    if (p_->doubleLayer && p_->groupDilation) {
        groupDilation(frame);
    }

    if (p_->exportIntermediateFiles) {
        FileExport::exportImageAttributeBgFill(frame);
        FileExport::exportImageGeometryBgFill(frame);
    }

    std::vector<uvgutils::VectorN<uint8_t, 3>>().swap(frame->pointsAttribute);
    std::vector<uint8_t>().swap(*frame->occupancyMap);
    if (p_->exportIntermediateFiles && frame->occupancyMapColored) {
        std::vector<uint8_t>().swap(*frame->occupancyMapColored);
    }

    // ISO/IEC 23090-5 does not specify the colour conversion: the conversion of the decoded videos to the nominal format is outside its
    // scope (9.1), and its example process (Annex B.2) covers the resolution, bit depth and chroma format only. TMC2 converts with BT.709
    // full range, both with its internal converter (PCCInternalColorConverter.cpp) and with HDRTools (cfg/hdrconvert/rgb444toyuv420.cfg),
    // and so does uvgVPCCenc. A quality metric that converts with other coefficients measures a wrong colour error.
    if (p_->attributeEncodingFormat == "RGB444") {
        // No colour conversion: the R, G, B planes are only reordered as G, B, R, the order of the planes of an HEVC RGB video
        // (matrix_coefficients 0, GBR). TMC2 gives the same order to HM (InputColourSpaceConvert RGBtoGBR, PCCHMLibVideoEncoder.cpp),
        // and its decoder reorders a 4:4:4 video back to R, G, B (PCCHMLibVideoDecoderImpl.cpp).
        const size_t planeSize = p_->mapWidth * frame->mapHeight;
        std::rotate(frame->attributeMapL1->begin(), frame->attributeMapL1->begin() + static_cast<std::ptrdiff_t>(planeSize),
                    frame->attributeMapL1->begin() + static_cast<std::ptrdiff_t>(3 * planeSize));
        if (p_->doubleLayer) {
            std::rotate(frame->attributeMapL2->begin(), frame->attributeMapL2->begin() + static_cast<std::ptrdiff_t>(planeSize),
                        frame->attributeMapL2->begin() + static_cast<std::ptrdiff_t>(3 * planeSize));
        }
    } else if (p_->useDirectAttributeMapConversion) {
        RGB444toYUV420Direct(*frame->attributeMapL1, p_->mapWidth, frame->mapHeight);
        if (p_->doubleLayer) {
            RGB444toYUV420Direct(*frame->attributeMapL2, p_->mapWidth, frame->mapHeight);
        }
    } else {
        RGB444toYUV420TMC2(*frame->attributeMapL1, p_->mapWidth, frame->mapHeight);
        if (p_->doubleLayer) {
            RGB444toYUV420TMC2(*frame->attributeMapL2, p_->mapWidth, frame->mapHeight);
        }
    }

    if (p_->exportIntermediateFiles) {
        FileExport::exportImageAttributeYUV(frame);
    }
}

/// Set the common map height of the GOF frames (dynamic map height): maximum of the frame heights, aligned so that the downscaled height
/// is a multiple of 8 and the full height a multiple of the patch packing block size.
/// TMC2 equivalent: PCCEncoder::resizeGeometryVideo (PCCEncoder.cpp), maximum frame size over the context.
/// Differences from TMC2: TMC2 rounds the width and height up to a multiple of 64 and applies minimumImageWidth / minimumImageHeight.
// TODO(lf): for L2, find a way to make a copy write only the changing value between both map (same comment for geometry)
// TODO(lf): we first do YUV420 for all maps, but we might consider YUV400 for geometry and occupancy if Kvazaar can handle it and if the
// decoder can handle it too.
// Tried: reusing the buffers of the released GOFs for the next GOFs (a pool in CommonMemory). The page faults and the system time did not
// change and the peak memory grew, so it was not kept: these page faults come from elsewhere, so a single allocation of all the maps of a
// GOF is not expected to help either.
void MapGeneration::initGOFMapGeneration(const std::shared_ptr<uvgvpcc_enc::GOF>& gof) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("MAP GENERATION", "Initialize maps of GOF " + std::to_string(gof->gofId) + ".\n");

    if (!p_->dynamicMapHeight) {
        gof->mapHeightGOF = gof->frames[0]->mapHeight;
        gof->mapHeightDSGOF = gof->frames[0]->mapHeightDS;
        return;
    }

    for (const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame : gof->frames) {
        gof->mapHeightDSGOF = std::max(gof->mapHeightDSGOF, frame->mapHeightDS);
    }
    // The downscaled occupancy map height is a multiple of 8 (no padding in Kvazaar) and the full map height is a multiple of the patch
    // packing block size (ISO/IEC 23090-5 tile partition). Both are powers of two, so the largest one is a multiple of the other.
    const size_t heightAlignmentDS = std::max(static_cast<size_t>(8), p_->patchPackingBlockSize / p_->occupancyMapDSResolution);
    gof->mapHeightDSGOF = uvgutils::roundUp(gof->mapHeightDSGOF, heightAlignmentDS);
    gof->mapHeightGOF = gof->mapHeightDSGOF * p_->occupancyMapDSResolution;
    for (const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame : gof->frames) {
        frame->mapHeightDS = gof->mapHeightDSGOF;
        frame->mapHeight = gof->mapHeightGOF;
    }

    
}
