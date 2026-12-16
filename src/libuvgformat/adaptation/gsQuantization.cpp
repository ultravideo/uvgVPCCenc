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

#include "adaptation/gsQuantization.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
// The AVX2+FMA path needs the GCC/Clang target attribute and CPU detection (not MSVC, not ARM)
#if (defined(__x86_64__) || defined(__i386__)) && (defined(__GNUC__) || defined(__clang__))
#define UVG_GS_AVX2_FMA 1
#include <immintrin.h>
#endif

#include "adaptation/gsScalePowerTransform.hpp"
#include "adaptation/gsShKlt.hpp"
#include "uvgutils/log.hpp"
#include "uvgutils/parallelFor.hpp"
#include "uvgutils/threadqueue.hpp"
#include "utils/parameters.hpp"
#include "uvgformat/uvgFrame.hpp"
#include "uvgformat/uvgFramePayload.hpp"
#include "uvgutils/utils.hpp"

namespace uvgformat::adaptation {

namespace {

// Points processed per parallel task.
constexpr size_t kBlockPoints = 16384;

size_t blockCount(size_t n) { return (n + kBlockPoints - 1) / kBlockPoints; }

template <typename T, typename AttrT>
void quantizeGeometry(const std::vector<std::array<double, 3>>& rawGeo, uvgformat::uvgFramePayload& payload, uvgformat::AdaptMeta& adaptMeta) {
    const T geoMaxCoord = static_cast<T>((1u << p_->geoPrecisionInput) - 1u);
    const double geoScale = static_cast<double>(geoMaxCoord);

    double minX = p_->voxelMinX, minY = p_->voxelMinY, minZ = p_->voxelMinZ;
    double maxX = p_->voxelMaxX, maxY = p_->voxelMaxY, maxZ = p_->voxelMaxZ;

    if (std::isnan(minX) || std::isnan(minY) || std::isnan(minZ) ||
        std::isnan(maxX) || std::isnan(maxY) || std::isnan(maxZ)) {
        double autoMinX = rawGeo[0][0], autoMinY = rawGeo[0][1], autoMinZ = rawGeo[0][2];
        double autoMaxX = rawGeo[0][0], autoMaxY = rawGeo[0][1], autoMaxZ = rawGeo[0][2];
        for (const auto& pt : rawGeo) {
            autoMinX = std::min(autoMinX, pt[0]); autoMinY = std::min(autoMinY, pt[1]); autoMinZ = std::min(autoMinZ, pt[2]);
            autoMaxX = std::max(autoMaxX, pt[0]); autoMaxY = std::max(autoMaxY, pt[1]); autoMaxZ = std::max(autoMaxZ, pt[2]);
        }
        if (std::isnan(minX)) minX = autoMinX;
        if (std::isnan(minY)) minY = autoMinY;
        if (std::isnan(minZ)) minZ = autoMinZ;
        // A cube of side 256 from the bounding-box minimum; points beyond are clamped. TMC2 GS
        // (PCCAdaptation::quantizePositions) uses the largest axis range when it is larger (positionRangeAsTmc2):
        // corsair (range 426, 248 points clamped) BD-rate +1.7 % with it, the coarser step costs more than the clamping
        // (plan uvgvpcc-gs-paper 2026-12-10-1200, T1).
        const double fixedSide = static_cast<double>(1u << (p_->geoPrecisionInput - p_->attrPrecisionInput));
        const double side = p_->positionRangeAsTmc2
                                ? std::max({fixedSide, autoMaxX - autoMinX, autoMaxY - autoMinY, autoMaxZ - autoMinZ})
                                : fixedSide;
        if (std::isnan(maxX)) maxX = autoMinX + side;
        if (std::isnan(maxY)) maxY = autoMinY + side;
        if (std::isnan(maxZ)) maxZ = autoMinZ + side;
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
            "UVGFORMAT",
            "adaptation::adapt: geometry bounding box computed from data — consistency across frames may be affected.\n");
    }

    const double rangeX = maxX - minX;
    const double rangeY = maxY - minY;
    const double rangeZ = maxZ - minZ;

    double scaleX{}, scaleY{}, scaleZ{};
    int64_t offsetX = 0, offsetY = 0, offsetZ = 0;
    if (p_->keepGeoRatio) {
        const double maxRange = std::max({rangeX, rangeY, rangeZ});
        const double scale = (maxRange > 0.0) ? (geoScale / maxRange) : 0.0;
        scaleX = scaleY = scaleZ = scale;
        offsetX = std::llround((geoScale - rangeX * scale) / 2.0);
        offsetY = std::llround((geoScale - rangeY * scale) / 2.0);
        offsetZ = std::llround((geoScale - rangeZ * scale) / 2.0);
    } else {
        scaleX = (rangeX > 0.0) ? (geoScale / rangeX) : 0.0;
        scaleY = (rangeY > 0.0) ? (geoScale / rangeY) : 0.0;
        scaleZ = (rangeZ > 0.0) ? (geoScale / rangeZ) : 0.0;
    }

    std::vector<uvgutils::VectorN<T, 3>> geometryOut(rawGeo.size());
    // SIMD candidate: per-point scale, round and clamp (round-half-away-from-zero as llround, no FMA contraction).
    for (size_t i = 0; i < rawGeo.size(); ++i) {
        const int64_t vx = std::llround((rawGeo[i][0] - minX) * scaleX) + offsetX;
        const int64_t vy = std::llround((rawGeo[i][1] - minY) * scaleY) + offsetY;
        const int64_t vz = std::llround((rawGeo[i][2] - minZ) * scaleZ) + offsetZ;
        geometryOut[i] = {static_cast<T>(std::clamp(vx, int64_t{0}, int64_t{geoMaxCoord})),
                          static_cast<T>(std::clamp(vy, int64_t{0}, int64_t{geoMaxCoord})),
                          static_cast<T>(std::clamp(vz, int64_t{0}, int64_t{geoMaxCoord}))};
    }
    adaptMeta.geoBounds = {{minX, maxX}, {minY, maxY}, {minZ, maxZ}};
    std::get<AttrT>(payload).geometry = std::move(geometryOut);
}

// Fixed 3-region non-uniform quantization for one scale channel: step-size ratios 8x/2x/1x
// (region 0/1/2) of a data-driven base step, split at fixed absolute log-scale thresholds
// -10/-7. Matches the reference's extractScaleQuantRegions/quantizeScales (non-power-transform
// branch) exactly, using this channel's data-driven [minV, maxV] in place of the reference's
// fixed config limits (scaleLimitMin_/Max_).
template <typename T>
void quantizeScaleChannelNonUniform(const std::vector<float>& values, float minV, float maxV, T attrMaxCoord,
                                    std::vector<T>& quantizedOut, std::vector<int>& transitionPointsOut,
                                    std::vector<double>& stepSizesOut) {
    const int maxVal = static_cast<int>(attrMaxCoord);
    const double stepSizeBase = (static_cast<double>(maxV) - static_cast<double>(minV)) / static_cast<double>(maxVal);
    stepSizesOut = {stepSizeBase * 8.0, stepSizeBase * 2.0, stepSizeBase};

    const std::array<double, 4> ranges = {static_cast<double>(minV), -10.0, -7.0, static_cast<double>(maxV)};
    transitionPointsOut.clear();
    int cumulativeOffset = 0;
    for (int r = 0; r < 2; ++r) {
        cumulativeOffset += static_cast<int>(std::round((ranges[r + 1] - ranges[r]) / stepSizesOut[r]));
        cumulativeOffset = std::clamp(cumulativeOffset, 0, maxVal);
        transitionPointsOut.push_back(cumulativeOffset);
    }

    std::array<double, 3> regionStart;
    regionStart[0] = minV;
    for (int m = 0; m < 2; ++m) {
        const double prevTp = (m == 0) ? 0.0 : transitionPointsOut[m - 1];
        regionStart[m + 1] = regionStart[m] + (transitionPointsOut[m] - prevTp) * stepSizesOut[m];
    }
    // The step size of the last region is not signalled: the decoder derives it from the maximum (V3C 5th edition).
    if (maxVal > transitionPointsOut[1]) {
        stepSizesOut[2] = (static_cast<double>(maxV) - regionStart[2]) / static_cast<double>(maxVal - transitionPointsOut[1]);
    }

    quantizedOut.resize(values.size());
    for (size_t i = 0; i < values.size(); ++i) {
        const double v = values[i];
        int regionIdx = 0;
        while (regionIdx < 2 && v >= regionStart[regionIdx + 1]) {
            ++regionIdx;
        }
        const double prevIdx = (regionIdx > 0) ? transitionPointsOut[regionIdx - 1] : 0.0;
        const double q = std::round((v - regionStart[regionIdx]) / stepSizesOut[regionIdx] + prevIdx);
        quantizedOut[i] = static_cast<T>(std::clamp(static_cast<int>(q), 0, maxVal));
    }
}

// Quantization range of one attribute channel: the fixed range [fixedMin, fixedMax] of TMC2 GS when
// fixedAttributeRanges is set, else the channel's min/max.
std::pair<float, float> attrRange(const std::vector<float>& values, float fixedMin, float fixedMax) {
    if (p_->fixedAttributeRanges) {
        return {fixedMin, fixedMax};
    }
    return {*std::min_element(values.begin(), values.end()), *std::max_element(values.begin(), values.end())};
}

// Fixed ranges of TMC2 GS (PCCAdaptationParameters limits).
constexpr float kShRange[2] = {-4.0F, 4.0F};
constexpr float kOpacityRange[2] = {-7.0F, 18.0F};
constexpr float kScaleRange[2] = {-26.0F, 4.0F};
constexpr float kRotationRange[2] = {-1.0F, 1.0F};  // x/w, y/w, z/w of the canonical quaternion

template <typename T, typename AttrT>
void quantizeAttrScale(const std::vector<float>& scale0, const std::vector<float>& scale1, const std::vector<float>& scale2,
                      uvgformat::uvgFramePayload& payload, uvgformat::AdaptMeta& adaptMeta) {
    const T attrMaxCoord = static_cast<T>((1u << p_->attrPrecisionInput) - 1u);
    const float attrScale = static_cast<float>(attrMaxCoord);

    adaptMeta.attrBounds["scale_0"] = attrRange(scale0, kScaleRange[0], kScaleRange[1]);
    adaptMeta.attrBounds["scale_1"] = attrRange(scale1, kScaleRange[0], kScaleRange[1]);
    adaptMeta.attrBounds["scale_2"] = attrRange(scale2, kScaleRange[0], kScaleRange[1]);

    std::vector<T> scale0Quantized;
    std::vector<T> scale1Quantized;
    std::vector<T> scale2Quantized;

    if (p_->enableScalePowerTransform) {
        const std::array<const std::vector<float>*, 3> channels = {&scale0, &scale1, &scale2};
        const std::array<std::pair<float, float>, 3> bounds = {
            adaptMeta.attrBounds["scale_0"], adaptMeta.attrBounds["scale_1"], adaptMeta.attrBounds["scale_2"]};
        const auto result = applyForwardScalePowerTransform(channels, bounds, p_->attrPrecisionInput,
                                                             p_->enableScaleNonUniformQuantization);

        scale0Quantized.assign(result.quantized[0].begin(), result.quantized[0].end());
        scale1Quantized.assign(result.quantized[1].begin(), result.quantized[1].end());
        scale2Quantized.assign(result.quantized[2].begin(), result.quantized[2].end());

        adaptMeta.scalePowerTransformUsed = true;
        adaptMeta.scalePower = {result.power, result.power, result.power};
        if (p_->enableScaleNonUniformQuantization) {
            // The two segments of the power-transformed values are signalled as two scale quantization regions
            // over [0, 1], like TMC2 (extractScaleQuantRegions).
            const PlsNodes pls = computePlsNodesFromPower(result.power, p_->attrPrecisionInput);
            for (size_t ch = 0; ch < 3; ++ch) {
                adaptMeta.scaleRegions.transitionPoints[ch] = {pls.n1};
                adaptMeta.scaleRegions.stepSizes[ch] = {pls.step1, pls.step2};
            }
        }
    } else if (p_->enableScaleNonUniformQuantization) {
        quantizeScaleChannelNonUniform(scale0, adaptMeta.attrBounds["scale_0"].first, adaptMeta.attrBounds["scale_0"].second,
                                       attrMaxCoord, scale0Quantized, adaptMeta.scaleRegions.transitionPoints[0],
                                       adaptMeta.scaleRegions.stepSizes[0]);
        quantizeScaleChannelNonUniform(scale1, adaptMeta.attrBounds["scale_1"].first, adaptMeta.attrBounds["scale_1"].second,
                                       attrMaxCoord, scale1Quantized, adaptMeta.scaleRegions.transitionPoints[1],
                                       adaptMeta.scaleRegions.stepSizes[1]);
        quantizeScaleChannelNonUniform(scale2, adaptMeta.attrBounds["scale_2"].first, adaptMeta.attrBounds["scale_2"].second,
                                       attrMaxCoord, scale2Quantized, adaptMeta.scaleRegions.transitionPoints[2],
                                       adaptMeta.scaleRegions.stepSizes[2]);
    } else {
        float range0 = adaptMeta.attrBounds["scale_0"].second - adaptMeta.attrBounds["scale_0"].first;
        float range1 = adaptMeta.attrBounds["scale_1"].second - adaptMeta.attrBounds["scale_1"].first;
        float range2 = adaptMeta.attrBounds["scale_2"].second - adaptMeta.attrBounds["scale_2"].first;

        float scale0Factor = (range0 > 0.0f) ? (attrScale / range0) : 0.0f;
        float scale1Factor = (range1 > 0.0f) ? (attrScale / range1) : 0.0f;
        float scale2Factor = (range2 > 0.0f) ? (attrScale / range2) : 0.0f;

        scale0Quantized.resize(scale0.size());
        scale1Quantized.resize(scale0.size());
        scale2Quantized.resize(scale0.size());
        const float min0 = adaptMeta.attrBounds["scale_0"].first;
        const float min1 = adaptMeta.attrBounds["scale_1"].first;
        const float min2 = adaptMeta.attrBounds["scale_2"].first;
        for (size_t i = 0; i < scale0.size(); ++i) {
            scale0Quantized[i] = static_cast<T>(std::clamp(static_cast<int>(std::lround((scale0[i] - min0)*scale0Factor)), 0, static_cast<int>(attrMaxCoord)));
            scale1Quantized[i] = static_cast<T>(std::clamp(static_cast<int>(std::lround((scale1[i] - min1)*scale1Factor)), 0, static_cast<int>(attrMaxCoord)));
            scale2Quantized[i] = static_cast<T>(std::clamp(static_cast<int>(std::lround((scale2[i] - min2)*scale2Factor)), 0, static_cast<int>(attrMaxCoord)));
        }
    }
    std::get<AttrT>(payload).attributes["scale_0"] = std::move(scale0Quantized);
    std::get<AttrT>(payload).attributes["scale_1"] = std::move(scale1Quantized);
    std::get<AttrT>(payload).attributes["scale_2"] = std::move(scale2Quantized);
}

template <typename T, typename AttrT>
void quantizeAttrOpacity(const std::vector<float>& opacity, uvgformat::uvgFramePayload& payload, uvgformat::AdaptMeta& adaptMeta) {
    const T attrMaxCoord = static_cast<T>((1u << p_->attrPrecisionInput) - 1u);
    const float attrScale = static_cast<float>(attrMaxCoord);
    adaptMeta.attrBounds["opacity"] = attrRange(opacity, kOpacityRange[0], kOpacityRange[1]);

    const float minOpacity = adaptMeta.attrBounds["opacity"].first;
    const float maxOpacity = adaptMeta.attrBounds["opacity"].second;
    std::vector<T> opacityQuantized(opacity.size());

    if (p_->enableOpacityNonUniformQuantization) {
        const double region1 = std::log(0.45 / 0.55);
        const double region2 = std::log(0.55 / 0.45);
        const uint32_t totalLevels = 1u << p_->attrPrecisionInput;
        const uint32_t n1 = totalLevels / 8;
        const uint32_t n3 = n1;
        const uint32_t n2 = totalLevels - n1 - n3;

        std::vector<double> stepSizes(3);
        stepSizes[0] = std::max(1e-9, (region1 - static_cast<double>(minOpacity)) / n1);
        stepSizes[1] = std::max(1e-9, (region2 - region1) / n2);
        stepSizes[2] = std::max(1e-9, (static_cast<double>(maxOpacity) - region2) / n3);

        std::vector<int> transitionPoints = {static_cast<int>(n1), static_cast<int>(n1 + n2)};

        std::vector<double> regionStart(3);
        regionStart[0] = minOpacity;
        for (int m = 0; m < 2; ++m) {
            const double prevTp = (m == 0) ? 0.0 : transitionPoints[m - 1];
            regionStart[m + 1] = regionStart[m] + (transitionPoints[m] - prevTp) * stepSizes[m];
        }

        const int maxVal = static_cast<int>(attrMaxCoord);
        // The step size of the last region is not signalled: the decoder derives it from the maximum (V3C 5th edition).
        stepSizes[2] = std::max(1e-9, (static_cast<double>(maxOpacity) - regionStart[2]) / static_cast<double>(maxVal - transitionPoints[1]));
        for (size_t i = 0; i < opacity.size(); ++i) {
            const double v = opacity[i];
            int regionIdx = 0;
            while (regionIdx < 2 && v > regionStart[regionIdx + 1]) {
                ++regionIdx;
            }
            const double prevIdx = (regionIdx > 0) ? transitionPoints[regionIdx - 1] : 0.0;
            const double q = std::round((v - regionStart[regionIdx]) / stepSizes[regionIdx] + prevIdx);
            opacityQuantized[i] = static_cast<T>(std::clamp(static_cast<int>(q), 0, maxVal));
        }

        adaptMeta.opacityRegions.transitionPoints = std::move(transitionPoints);
        adaptMeta.opacityRegions.stepSizes = std::move(stepSizes);
    } else {
        const float range = maxOpacity - minOpacity;
        const float opacityFactor = (range > 0.0f) ? (attrScale / range) : 0.0f;
        for (size_t i = 0; i < opacity.size(); ++i) {
            opacityQuantized[i] = static_cast<T>(std::clamp(static_cast<int>(std::lround((opacity[i] - minOpacity)*opacityFactor)), 0, static_cast<int>(attrMaxCoord)));
        }
    }
    std::get<AttrT>(payload).attributes["opacity"] = std::move(opacityQuantized);
}

void canonicQuaternion( float& w, float& x, float& y, float& z ) {
  double norm = std::sqrt( w * w + x * x + y * y + z * z );
  if ( norm < 1e-10 ) {
    // Degenerate quaternion - set to identity
    w = 1.0;
    x = 0.0;
    y = 0.0;
    z = 0.0;
    return;
  }

  // Normalize
  w /= norm;
  x /= norm;
  y /= norm;
  z /= norm;

  // Ensure w >= 0 (canonical form)
  if ( w < 0.0 ) {
    w = -w;
    x = -x;
    y = -y;
    z = -z;
  }
}

void quatToRotMat( double w, double x, double y, double z, std::array<std::array<double, 3>, 3>& R ) {
  R[0][0] = 1.0 - 2.0 * ( y * y + z * z );
  R[0][1] = 2.0 * ( x * y - w * z );
  R[0][2] = 2.0 * ( x * z + w * y );
  R[1][0] = 2.0 * ( x * y + w * z );
  R[1][1] = 1.0 - 2.0 * ( x * x + z * z );
  R[1][2] = 2.0 * ( y * z - w * x );
  R[2][0] = 2.0 * ( x * z - w * y );
  R[2][1] = 2.0 * ( y * z + w * x );
  R[2][2] = 1.0 - 2.0 * ( x * x + y * y );
}

void rotMatToQuat( const std::array<std::array<double, 3>, 3> &R, double &w, double &x, double &y, double &z ) {
    double t = R[0][0] + R[1][1] + R[2][2];
    if ( t > 0.0 ) {
        double s = std::sqrt( t + 1.0 ) * 2.0;
        w      = 0.25 * s;
        x      = ( R[2][1] - R[1][2] ) / s;
        y      = ( R[0][2] - R[2][0] ) / s;
        z      = ( R[1][0] - R[0][1] ) / s;
    } else if ( ( R[0][0] > R[1][1] ) && ( R[0][0] > R[2][2] ) ) {
        double s = std::sqrt( 1.0 + R[0][0] - R[1][1] - R[2][2] ) * 2.0;
        w      = ( R[2][1] - R[1][2] ) / s;
        x      = 0.25 * s;
        y      = ( R[0][1] + R[1][0] ) / s;
        z      = ( R[0][2] + R[2][0] ) / s;
    } else if ( R[1][1] > R[2][2] ) {
        double s = std::sqrt( 1.0 + R[1][1] - R[0][0] - R[2][2] ) * 2.0;
        w      = ( R[0][2] - R[2][0] ) / s;
        x      = ( R[0][1] + R[1][0] ) / s;
        y      = 0.25 * s;
        z      = ( R[1][2] + R[2][1] ) / s;
    } else {
        double s = std::sqrt( 1.0 + R[2][2] - R[0][0] - R[1][1] ) * 2.0;
        w      = ( R[1][0] - R[0][1] ) / s;
        x      = ( R[0][2] + R[2][0] ) / s;
        y      = ( R[1][2] + R[2][1] ) / s;
        z      = 0.25 * s;
    }
    double norm = std::sqrt( w * w + x * x + y * y + z * z );  // Normalize
    w /= norm;
    x /= norm;
    y /= norm;
    z /= norm;
}

// Searches all 24 axis-permutation/sign-flip combinations of the rotation to find the
// representation that maximizes |w|, then locks rotation_w to a constant 1.0 (dividing the
// other three components through by the pre-lock w) — reducing quaternion storage to 3 free
// components. Couples rotation and scale: the chosen permutation/flip is applied to scale too.
void applyCanonicalOrientation(std::vector<float>& scale0, std::vector<float>& scale1, std::vector<float>& scale2,
     std::vector<float>& rotation_w, std::vector<float>& rotation_x, std::vector<float>& rotation_y, std::vector<float>& rotation_z) {

    size_t pointCount = scale0.size();
    const int    perms[6][3] = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 0, 2 }, { 1, 2, 0 }, { 2, 0, 1 }, { 2, 1, 0 } };
    const double flips[4][3] = { { 1, 1, 1 }, { 1, -1, -1 }, { -1, 1, -1 }, { -1, -1, 1 } };
    // Each point is independent: blocks of points in parallel.
    // SIMD candidate: the 24 candidate rotations of 4/8 points at a time (structure of arrays); sqrt and division are
    // correctly rounded in SIMD too, so it stays identical without FMA contraction and with the same branch per lane.
    uvgutils::parallelFor(blockCount(pointCount), p_->nbThreads, [&](size_t block) {
    for ( size_t i = block * kBlockPoints; i < std::min(pointCount, (block + 1) * kBlockPoints); ++i ) {
        canonicQuaternion( rotation_w[i], rotation_x[i], rotation_y[i], rotation_z[i] );
        std::array<double, 4> currQ    = { rotation_w[i], rotation_x[i], rotation_y[i], rotation_z[i] };
        std::array<double, 3> currS    = { scale0[i], scale1[i], scale2[i] };

        std::array<double, 4> bestQ    = currQ;
        std::array<double, 3> bestS    = currS;
        double     bestWAbs = -1.0;

        std::array<std::array<double, 3>, 3> R_orig;
        quatToRotMat( rotation_w[i], rotation_x[i], rotation_y[i], rotation_z[i], R_orig );

        for ( int p = 0; p < 6; ++p ) {
        std::array<double, 3> permS = { currS[perms[p][0]], currS[perms[p][1]], currS[perms[p][2]] };

        std::array<std::array<double, 3>, 3> permR;
        for ( int r = 0; r < 3; ++r ) {
            for ( int c = 0; c < 3; ++c ) { permR[r][c] = R_orig[r][perms[p][c]]; }
        }

        double det = permR[0][0] * ( permR[1][1] * permR[2][2] - permR[1][2] * permR[2][1] ) -
                    permR[0][1] * ( permR[1][0] * permR[2][2] - permR[1][2] * permR[2][0] ) +
                    permR[0][2] * ( permR[1][0] * permR[2][1] - permR[1][1] * permR[2][0] );

        for ( int f = 0; f < 4; ++f ) {
            std::array<std::array<double, 3>, 3> R_cand = permR;
            double      f0     = flips[f][0];
            double      f1     = flips[f][1];
            double      f2     = flips[f][2] * ( det > 0 ? 1.0 : -1.0 );
            for ( int r = 0; r < 3; ++r ) {
            R_cand[r][0] *= f0;
            R_cand[r][1] *= f1;
            R_cand[r][2] *= f2;
            }

            std::array<double, 4> q_cand;
            rotMatToQuat( R_cand, q_cand[0], q_cand[1], q_cand[2], q_cand[3] );
            double absW = std::abs( q_cand[0] );
            if ( absW > bestWAbs ) {
            bestWAbs = absW;
            bestQ    = q_cand;
            bestS    = permS;
            }
        }
        }
        if ( bestQ[0] < 0 ) {
        bestQ[0] = -bestQ[0];
        bestQ[1] = -bestQ[1];
        bestQ[2] = -bestQ[2];
        bestQ[3] = -bestQ[3];
        }
        double norm = std::sqrt( bestQ[0] * bestQ[0] + bestQ[1] * bestQ[1] + bestQ[2] * bestQ[2] + bestQ[3] * bestQ[3] );
        rotation_w[i] = static_cast<float>( bestQ[0] / norm );
        rotation_x[i] = static_cast<float>( bestQ[1] / norm ) / rotation_w[i];
        rotation_y[i] = static_cast<float>( bestQ[2] / norm ) / rotation_w[i];
        rotation_z[i] = static_cast<float>( bestQ[3] / norm ) / rotation_w[i];
        rotation_w[i] = 1.0f;

        scale0[i]    = bestS[0];
        scale1[i]    = bestS[1];
        scale2[i]    = bestS[2];
    }
    });
}

template <typename T, typename AttrT>
void quantizeAttrRotation(const std::vector<float>& rotation_w, const std::vector<float>& rotation_x, const std::vector<float>& rotation_y, const std::vector<float>& rotation_z, uvgformat::uvgFramePayload& payload, uvgformat::AdaptMeta& adaptMeta) {
    const T attrMaxCoord = static_cast<T>((1u << p_->attrPrecisionInput) - 1u);
    const float attrScale = static_cast<float>(attrMaxCoord);

    adaptMeta.attrBounds["rotation_w"] = {*std::min_element(rotation_w.begin(), rotation_w.end()), *std::max_element(rotation_w.begin(), rotation_w.end())};
    adaptMeta.attrBounds["rotation_x"] = attrRange(rotation_x, kRotationRange[0], kRotationRange[1]);
    adaptMeta.attrBounds["rotation_y"] = attrRange(rotation_y, kRotationRange[0], kRotationRange[1]);
    adaptMeta.attrBounds["rotation_z"] = attrRange(rotation_z, kRotationRange[0], kRotationRange[1]);

    float range_w = adaptMeta.attrBounds["rotation_w"].second - adaptMeta.attrBounds["rotation_w"].first;
    float range_x = adaptMeta.attrBounds["rotation_x"].second - adaptMeta.attrBounds["rotation_x"].first;
    float range_y = adaptMeta.attrBounds["rotation_y"].second - adaptMeta.attrBounds["rotation_y"].first;
    float range_z = adaptMeta.attrBounds["rotation_z"].second - adaptMeta.attrBounds["rotation_z"].first;

    float rotationFactor_w = (range_w > 0.0f) ? (attrScale / range_w) : 0.0f;
    float rotationFactor_x = (range_x > 0.0f) ? (attrScale / range_x) : 0.0f;
    float rotationFactor_y = (range_y > 0.0f) ? (attrScale / range_y) : 0.0f;
    float rotationFactor_z = (range_z > 0.0f) ? (attrScale / range_z) : 0.0f;

    std::vector<T> rotationQuantized_w(rotation_w.size());
    std::vector<T> rotationQuantized_x(rotation_x.size());
    std::vector<T> rotationQuantized_y(rotation_y.size());
    std::vector<T> rotationQuantized_z(rotation_z.size());

    const float minRot_w = adaptMeta.attrBounds["rotation_w"].first;
    const float minRot_x = adaptMeta.attrBounds["rotation_x"].first;
    const float minRot_y = adaptMeta.attrBounds["rotation_y"].first;
    const float minRot_z = adaptMeta.attrBounds["rotation_z"].first;
    for (size_t i = 0; i < rotation_w.size(); ++i) {
        rotationQuantized_w[i] = static_cast<T>(std::clamp(static_cast<int>(std::lround((rotation_w[i] - minRot_w)*rotationFactor_w)), 0, static_cast<int>(attrMaxCoord)));
        rotationQuantized_x[i] = static_cast<T>(std::clamp(static_cast<int>(std::lround((rotation_x[i] - minRot_x)*rotationFactor_x)), 0, static_cast<int>(attrMaxCoord)));
        rotationQuantized_y[i] = static_cast<T>(std::clamp(static_cast<int>(std::lround((rotation_y[i] - minRot_y)*rotationFactor_y)), 0, static_cast<int>(attrMaxCoord)));
        rotationQuantized_z[i] = static_cast<T>(std::clamp(static_cast<int>(std::lround((rotation_z[i] - minRot_z)*rotationFactor_z)), 0, static_cast<int>(attrMaxCoord)));
    }
    std::get<AttrT>(payload).attributes["rotation_w"] = std::move(rotationQuantized_w);
    std::get<AttrT>(payload).attributes["rotation_x"] = std::move(rotationQuantized_x);
    std::get<AttrT>(payload).attributes["rotation_y"] = std::move(rotationQuantized_y);
    std::get<AttrT>(payload).attributes["rotation_z"] = std::move(rotationQuantized_z);
}

// BT.709 RGB→YCbCr in-place (the transform FDIS d20 infers when no gs_sh_transform is signalled, issue 399), applied to three parallel float arrays of length n.
// Processes 8 elements per cycle with AVX2+FMA; scalar tail handles the remainder.
#ifdef UVG_GS_AVX2_FMA
__attribute__((target("avx2,fma")))
static void rgbToYuvBatch_avx2(float* __restrict__ r, float* __restrict__ g, float* __restrict__ b, size_t n) {
    const __m256 kr  = _mm256_set1_ps( 0.212600f);
    const __m256 kg  = _mm256_set1_ps( 0.715200f);
    const __m256 kb  = _mm256_set1_ps( 0.072200f);
    const __m256 kur = _mm256_set1_ps(-0.114572f);
    const __m256 kug = _mm256_set1_ps(-0.385428f);
    const __m256 kub = _mm256_set1_ps( 0.500000f);
    const __m256 kvr = _mm256_set1_ps( 0.500000f);
    const __m256 kvg = _mm256_set1_ps(-0.454153f);
    const __m256 kvb = _mm256_set1_ps(-0.045847f);

    size_t i = 0;
    for (; i + 8 <= n; i += 8) {
        const __m256 rv = _mm256_loadu_ps(r + i);
        const __m256 gv = _mm256_loadu_ps(g + i);
        const __m256 bv = _mm256_loadu_ps(b + i);

        const __m256 yv = _mm256_fmadd_ps(kr,  rv, _mm256_fmadd_ps(kg,  gv, _mm256_mul_ps(kb,  bv)));
        const __m256 uv = _mm256_fmadd_ps(kur, rv, _mm256_fmadd_ps(kug, gv, _mm256_mul_ps(kub, bv)));
        const __m256 vv = _mm256_fmadd_ps(kvr, rv, _mm256_fmadd_ps(kvg, gv, _mm256_mul_ps(kvb, bv)));

        _mm256_storeu_ps(r + i, yv);
        _mm256_storeu_ps(g + i, uv);
        _mm256_storeu_ps(b + i, vv);
    }
    for (; i < n; ++i) {
        const float ri = r[i], gi = g[i], bi = b[i];
        r[i] =  0.212600f * ri + 0.715200f * gi + 0.072200f * bi;
        g[i] = -0.114572f * ri - 0.385428f * gi + 0.500000f * bi;
        b[i] =  0.500000f * ri - 0.454153f * gi - 0.045847f * bi;
    }
}
#endif  // UVG_GS_AVX2_FMA

static void rgbToYuvBatch(float* r, float* g, float* b, size_t n) {
#ifdef UVG_GS_AVX2_FMA
    if (__builtin_cpu_supports("avx2") && __builtin_cpu_supports("fma")) {
        rgbToYuvBatch_avx2(r, g, b, n);
        return;
    }
#endif
    for (size_t i = 0; i < n; ++i) {
        const float ri = r[i], gi = g[i], bi = b[i];
        r[i] =  0.212600f * ri + 0.715200f * gi + 0.072200f * bi;
        g[i] = -0.114572f * ri - 0.385428f * gi + 0.500000f * bi;
        b[i] =  0.500000f * ri - 0.454153f * gi - 0.045847f * bi;
    }
}

// BT.709 RGB to YCbCr column transform of one SH band (gsht_tr_col_type 3), as TMC2 GS.
void applyBt709ColumnTransform(std::vector<float>& r, std::vector<float>& g, std::vector<float>& b) {
    for (size_t i = 0; i < r.size(); ++i) {
        const double ri = r[i], gi = g[i], bi = b[i];
        r[i] = static_cast<float>(0.2126 * ri + 0.7152 * gi + 0.0722 * bi);
        g[i] = static_cast<float>(-0.114572 * ri - 0.385428 * gi + 0.5 * bi);
        b[i] = static_cast<float>(0.5 * ri - 0.454153 * gi - 0.045847 * bi);
    }
}

// Quantizes one SH coefficient channel (key "SH<band>_<channel>") over its range (attrBounds). With
// enableShNonUniformQuantization, three regions like TMC2 GS (extractSHQuantRegions, m75025): split at the percLow and
// 100 - percLow percentiles, the middle region keeps the uniform step size and the outer ones get twice that, so the
// range grows. The regions and the widened range are recorded in adaptMeta for the signalling. Every channel gets three
// regions, as in TMC2 (empty ones included): TMC2 28.0's decoder shifts the step sizes of all later channels when one
// channel has a single region and others three (PCCDecoder.cpp pushes no step size for it, dequantizeSphericalHarmonics
// still advances by one). tpHigh stays below maxVal, so the decoder's derived last step size stays finite.
template <typename T>
struct ShChannelQuantization {
    std::vector<T> quantized;
    std::pair<float, float> bounds;                    // range, widened by the non-uniform regions
    std::optional<uvgformat::OpacityQuantRegions> regions;  // with enableShNonUniformQuantization
};

// shift: per point, the SH bit depth reduction of the adaptive SH quantization (adaptMeta.shBitDepthDelta, empty = none):
// the index is divided by 2^shift and rounded (TMC2 GS quantizeSphericalHarmonics), or quantized on bitDepth - shift
// bits without the non-uniform regions.
template <typename T>
ShChannelQuantization<T> quantizeShChannel(const std::vector<float>& values, std::pair<float, float> bounds, double percLow,
                                           const std::vector<uint8_t>& shift) {
    const T attrMaxCoord = static_cast<T>((1u << p_->attrPrecisionInput) - 1u);
    const int maxVal = static_cast<int>(attrMaxCoord);
    std::vector<T> quantized(values.size());

    if (p_->enableShNonUniformQuantization && !values.empty()) {
        const double minLim = bounds.first;
        const double range = static_cast<double>(bounds.second) - minLim;
        const double baseStep = std::max(1e-9, range / static_cast<double>(maxVal + 1));
        std::vector<float> sorted(values);
        const auto percentileIdx = [&](double perc) {
            const size_t idx = std::min(static_cast<size_t>(std::lround(perc / 100.0 * static_cast<double>(sorted.size()))),
                                        sorted.size() - 1);
            std::nth_element(sorted.begin(), sorted.begin() + static_cast<std::ptrdiff_t>(idx), sorted.end());
            return range > 0.0 ? static_cast<int>(std::lround((sorted[idx] - minLim) / range * maxVal)) : 0;
        };
        const int tpLow = std::clamp(percentileIdx(percLow), 0, maxVal - 1);
        const int tpHigh = std::clamp(percentileIdx(100.0 - percLow), tpLow, maxVal - 1);
        const std::array<double, 3> steps = {2.0 * baseStep, baseStep, 2.0 * baseStep};
        const double thLow = minLim + tpLow * baseStep;  // start of the middle region
        const double thHigh = thLow + (tpHigh - tpLow) * steps[1];
        const std::array<double, 3> regionStart = {thLow - tpLow * steps[0], thLow, thHigh};
        const std::array<int, 3> regionStartIdx = {0, tpLow, tpHigh};
        // SIMD candidate: region select (2 compares + blend), divide, round, clamp per value.
        for (size_t p = 0; p < values.size(); ++p) {
            const double v = values[p];
            const int r = (v > thHigh) ? 2 : ((v > thLow) ? 1 : 0);
            double index = (v - regionStart[r]) / steps[r] + regionStartIdx[r];
            int pointMaxVal = maxVal;
            if (!shift.empty()) {
                index /= std::exp2(shift[p]);
                // Saturate to the point's reduced bit depth (TMC2 cca08068, issue 401): an index near maxVal can
                // round up to 2^(bitDepth - shift), which the decoder scales back to maxVal + 1, past the range.
                pointMaxVal = (1 << std::max(0, static_cast<int>(p_->attrPrecisionInput) - shift[p])) - 1;
            }
            const double q = std::round(index);
            quantized[p] = static_cast<T>(std::clamp(static_cast<int>(q), 0, pointMaxVal));
        }
        return {std::move(quantized),
                {static_cast<float>(regionStart[0]), static_cast<float>(thHigh + (maxVal - tpHigh) * steps[2])},
                uvgformat::OpacityQuantRegions{{tpLow, tpHigh}, {steps[0], steps[1], steps[2]}}};
    }

    const float range = bounds.second - bounds.first;
    const float factor = (range > 0.0f) ? (static_cast<float>(attrMaxCoord) / range) : 0.0f;
    for (size_t p = 0; p < values.size(); ++p) {
        if (!shift.empty() && shift[p] > 0) {
            const int bits = std::max(0, static_cast<int>(p_->attrPrecisionInput) - shift[p]);
            const int maxBits = (1 << bits) - 1;
            const double norm = (range > 0.0f) ? (values[p] - bounds.first) / range : 0.0;
            quantized[p] = static_cast<T>(std::clamp(static_cast<int>(std::lround(norm * maxBits)), 0, maxBits));
            continue;
        }
        quantized[p] = static_cast<T>(std::clamp(static_cast<int>(std::lround((values[p] - bounds.first) * factor)), 0, maxVal));
    }
    return {std::move(quantized), bounds, std::nullopt};
}

// One SH channel to quantize: input values, key in adaptMeta ("SH<band>_<channel>"), payload attribute name and lower
// percentile of the non-uniform regions.
struct ShChannelJob {
    const std::vector<float>* values;
    std::string key;
    std::string attrName;
    double percLow;
};

// Quantizes the channels in parallel, then records them in adaptMeta and the payload in the order of `jobs`.
template <typename T, typename AttrT>
void quantizeShChannels(const std::vector<ShChannelJob>& jobs, uvgformat::uvgFramePayload& payload, uvgformat::AdaptMeta& adaptMeta) {
    std::vector<ShChannelQuantization<T>> results(jobs.size());
    uvgutils::parallelFor(jobs.size(), p_->nbThreads, [&](size_t i) {
        const ShChannelJob& job = jobs[i];
        results[i] = quantizeShChannel<T>(*job.values, attrRange(*job.values, kShRange[0], kShRange[1]), job.percLow,
                                          adaptMeta.shBitDepthDelta);
    });
    for (size_t i = 0; i < jobs.size(); ++i) {
        adaptMeta.attrBounds[jobs[i].key] = results[i].bounds;
        if (results[i].regions) {
            adaptMeta.shRegions[jobs[i].key] = std::move(*results[i].regions);
        }
        std::get<AttrT>(payload).attributes[jobs[i].attrName] = std::move(results[i].quantized);
    }
}

// Lower percentile of the SH non-uniform quantization regions of band `band` (0 = DC), channel `ch`, as TMC2 GS
// (extractSHQuantRegions): the set depends on the std ratio of the AC bands 1-9 to the bands 11-13.
double shRegionPercentile(int band, int ch, double stdRatio) {
    const bool tight = stdRatio > 2.0 && stdRatio < 10.0;
    if (band == 0) {
        return (ch == 0) ? (tight ? 25.0 : 5.0) : (tight ? 30.0 : 10.0);
    }
    if (band <= 9) {
        return tight ? 10.0 : 15.0;
    }
    if (band == 10 || band == 14 || band == 15) {
        return tight ? 15.0 : 30.0;
    }
    if (band >= 11 && band <= 13) {
        return tight ? 20.0 : 40.0;
    }
    return 25.0;
}

template <typename T, typename AttrT>
void quantizeAttrSHDC(const std::vector<float>& dc_0, const std::vector<float>& dc_1, const std::vector<float>& dc_2,
                      uvgformat::uvgFramePayload& payload, uvgformat::AdaptMeta& adaptMeta, double stdRatio) {
    const std::array<const std::vector<float>*, 3> dc = {&dc_0, &dc_1, &dc_2};
    std::vector<ShChannelJob> jobs;
    for (int k = 0; k < 3; ++k) {
        jobs.push_back({dc[k], "SH0_" + std::to_string(k), "f_dc_" + std::to_string(k), shRegionPercentile(0, k, stdRatio)});
    }
    quantizeShChannels<T, AttrT>(jobs, payload, adaptMeta);
}

// Raw input f_rest_* property name for AC band `band` (0-indexed, 0..numAcBands-1) and
// channel `ch` (0=R/1=G/2=B), once compactAcBands() has kept the first numAcBands bands:
// interleaved is band-major with a fixed stride of 3; planar is channel-major with a stride of
// numAcBands (the coded band count, not the input's).
std::string acRawKey(int band, int ch, int numAcBands, bool interleaved) {
    return "f_rest_" + std::to_string(interleaved ? (band * 3 + ch) : (ch * numAcBands + band));
}

// Std ratio of the AC bands 1-9 to the bands 11-13 (all channels pooled), as TMC2 GS extractSHQuantRegions.
double shAcStdRatio(std::unordered_map<std::string, std::vector<float>>& rawAttrs, int numAcBands) {
    const auto pooledStd = [&](const std::vector<int>& bands) {
        double sum = 0.0;
        double sumSq = 0.0;
        size_t count = 0;
        for (int band : bands) {
            if (band > numAcBands) continue;
            for (int ch = 0; ch < 3; ++ch) {
                for (float v : rawAttrs.at(acRawKey(band - 1, ch, numAcBands, p_->interleaveSH))) {
                    sum += v;
                    sumSq += static_cast<double>(v) * v;
                    ++count;
                }
            }
        }
        if (count == 0) return 0.0;
        const double mean = sum / static_cast<double>(count);
        return std::sqrt(std::max(0.0, sumSq / static_cast<double>(count) - mean * mean));
    };
    const double std1 = pooledStd({1, 2, 3, 4, 5, 6, 7, 8, 9});
    const double std3 = pooledStd({11, 13, 12});
    return std3 > 1e-10 ? std1 / std3 : 0.0;
}

template <typename T, typename AttrT>
void quantizeAttrSHAC(const std::unordered_map<std::string, std::vector<float>>& rawAttrs, uvgformat::uvgFramePayload& payload,
                      uvgformat::AdaptMeta& adaptMeta, int numAcBands, double stdRatio) {
    const bool interleaved = p_->interleaveSH;
    std::vector<ShChannelJob> jobs;
    for (int i = 0; i < numAcBands; ++i) {
        for (int k = 0; k < 3; ++k) {
            const std::string shName = acRawKey(i, k, numAcBands, interleaved);
            jobs.push_back({&rawAttrs.at(shName), "SH" + std::to_string(i + 1) + "_" + std::to_string(k), shName,
                            shRegionPercentile(i + 1, k, stdRatio)});
        }
    }
    quantizeShChannels<T, AttrT>(jobs, payload, adaptMeta);
}

// Keeps the first numAcBands of the rawAcBandCount AC bands of the input and lays them out as an input with
// numAcBands bands would be, which is what acRawKey and gsShKlt.cpp's acKey expect. A planar input's stride is its
// own band count (f_rest_{ch * rawAcBandCount + i}), so after a truncation (a band count that is not 3/8/15) the kept
// bands are renamed to f_rest_{ch * numAcBands + i}. The dropped bands are erased.
void compactAcBands(std::unordered_map<std::string, std::vector<float>>& rawAttrs, int rawAcBandCount, int numAcBands,
                    bool interleaved) {
    if (numAcBands >= rawAcBandCount) {
        return;
    }
    const auto key = [](int index) { return "f_rest_" + std::to_string(index); };
    std::vector<std::vector<float>> kept;
    kept.reserve(static_cast<size_t>(3 * numAcBands));
    for (int ch = 0; ch < 3; ++ch) {
        for (int i = 0; i < numAcBands; ++i) {
            const int index = interleaved ? (i * 3 + ch) : (ch * rawAcBandCount + i);
            kept.push_back(std::move(rawAttrs.at(key(index))));
        }
    }
    for (int index = 0; index < 3 * rawAcBandCount; ++index) {
        rawAttrs.erase(key(index));
    }
    for (int ch = 0; ch < 3; ++ch) {
        for (int i = 0; i < numAcBands; ++i) {
            const int index = interleaved ? (i * 3 + ch) : (ch * numAcBands + i);
            rawAttrs[key(index)] = std::move(kept[static_cast<size_t>(ch * numAcBands + i)]);
        }
    }
}

}  // anonymous namespace

void adapt(std::vector<std::array<double, 3>>& rawGeo,
           std::unordered_map<std::string, std::vector<float>>& rawAttrs, uvgFramePayload& payload,
           AdaptMeta& adaptMeta) {
    if (p_->attrPrecisionInput == 10) {
        payload = GeometryGaussianSplatAttr10{};
    } else if (p_->attrPrecisionInput == 8) {
        payload = GeometryGaussianSplatAttr8{};
    } else {
        throw std::runtime_error(
            "uvgformat::adaptation::adapt: Unsupported attrPrecisionInput value. Supported values are 8 and 16.");
    }

    bool hasScales = rawAttrs.contains("scale_0") && rawAttrs.contains("scale_1") && rawAttrs.contains("scale_2");
    bool hasRots = rawAttrs.contains("rot_0") && rawAttrs.contains("rot_1") && rawAttrs.contains("rot_2") && rawAttrs.contains("rot_3");
    bool hasOpacity = rawAttrs.contains("opacity");
    bool hasSH0 = rawAttrs.contains("f_dc_0") && rawAttrs.contains("f_dc_1") && rawAttrs.contains("f_dc_2");

    // Total raw f_rest_* properties present (however they're laid out -- convention-agnostic;
    // see acRawKey) always fill 0..3*numAcBands-1 contiguously for real content, so just count.
    int totalFRest = 0;
    while (rawAttrs.contains("f_rest_" + std::to_string(totalFRest))) {
        ++totalFRest;
    }
    const int rawAcBandCount = totalFRest / 3;
    // Round down to the nearest legal SH-degree boundary (0/3/8/15).
    int numAcBandsAvailable = 0;
    if (rawAcBandCount >= 15) {
        numAcBandsAvailable = 15;
    } else if (rawAcBandCount >= 8) {
        numAcBandsAvailable = 8;
    } else if (rawAcBandCount >= 3) {
        numAcBandsAvailable = 3;
    }
    // The SH degree follows the input: 0 (DC only), 1, 2 or 3 (3, 8 or 15 AC bands per channel).
    const int numAcBands = numAcBandsAvailable;
    adaptMeta.shAcBandCount = numAcBands;
    compactAcBands(rawAttrs, rawAcBandCount, numAcBands, p_->interleaveSH);
    bool hasSHRest = numAcBands > 0;

    // NOTE: geometry is always quantized via the Attr10 payload alternative (the geometry
    // storage type uint32_t is identical between GeometryGaussianSplatAttr10 and Attr8, but
    // this call unconditionally targets the Attr10 *type*). Carried over unchanged from the
    // pre-existing behavior in io/gsLoader.cpp -- flagged separately, not fixed as part of
    // this structural move.
    quantizeGeometry<uint32_t, GeometryGaussianSplatAttr10>(rawGeo, payload, adaptMeta);

    if (hasOpacity) {
        if (p_->attrPrecisionInput == 10) {
            quantizeAttrOpacity<uint16_t, GeometryGaussianSplatAttr10>(rawAttrs["opacity"], payload, adaptMeta);
        } else if (p_->attrPrecisionInput == 8) {
            quantizeAttrOpacity<uint8_t, GeometryGaussianSplatAttr8>(rawAttrs["opacity"], payload, adaptMeta);
        }
    }

    if (hasScales && hasRots && p_->rotationQuatCanonic) {
        applyCanonicalOrientation(rawAttrs["scale_0"], rawAttrs["scale_1"], rawAttrs["scale_2"],
                                  rawAttrs["rot_0"], rawAttrs["rot_1"], rawAttrs["rot_2"], rawAttrs["rot_3"]);
    }

    if (hasScales) {
        if (p_->attrPrecisionInput == 10) {
            quantizeAttrScale<uint16_t, GeometryGaussianSplatAttr10>(rawAttrs["scale_0"], rawAttrs["scale_1"], rawAttrs["scale_2"], payload, adaptMeta);
        } else if (p_->attrPrecisionInput == 8) {
            quantizeAttrScale<uint8_t, GeometryGaussianSplatAttr8>(rawAttrs["scale_0"], rawAttrs["scale_1"], rawAttrs["scale_2"], payload, adaptMeta);
        }
    }

    if (hasRots) {
        if (p_->attrPrecisionInput == 10) {
            quantizeAttrRotation<uint16_t, GeometryGaussianSplatAttr10>(rawAttrs["rot_0"], rawAttrs["rot_1"], rawAttrs["rot_2"], rawAttrs["rot_3"], payload, adaptMeta);
        } else if (p_->attrPrecisionInput == 8) {
            quantizeAttrRotation<uint8_t, GeometryGaussianSplatAttr8>(rawAttrs["rot_0"], rawAttrs["rot_1"], rawAttrs["rot_2"], rawAttrs["rot_3"], payload, adaptMeta);
        }
    }

    if (p_->interleaveSH) {
            adaptMeta.shInterleaved = true;
    }

    if (p_->enableShKlt || p_->enableShDcPca) {
        // Signalled SH transform (gs_sh_transform), like the data-adaptive mode of TMC2 GS: AC KLT groups (skipped
        // when the AC bands are too flat), BT.709 column transform of every band outside a KLT group, then the PCA
        // of the DC (m76858) as the last group.
        adaptMeta.shTransformSignalled = true;
        std::vector<bool> inKltGroup(static_cast<size_t>(numAcBands) + 1, false);
        if (hasSHRest && p_->enableShKlt) {
            adaptMeta.shKltAcGroups = applyForwardAcKlt(rawAttrs, numAcBands, p_->interleaveSH);
            for (const auto& group : adaptMeta.shKltAcGroups) {
                for (int band : group.bandIndices) inKltGroup[static_cast<size_t>(band)] = true;
            }
        }
        for (int i = 0; i < numAcBands; ++i) {
            if (inKltGroup[static_cast<size_t>(i) + 1]) continue;
            applyBt709ColumnTransform(rawAttrs.at(acRawKey(i, 0, numAcBands, p_->interleaveSH)),
                                      rawAttrs.at(acRawKey(i, 1, numAcBands, p_->interleaveSH)),
                                      rawAttrs.at(acRawKey(i, 2, numAcBands, p_->interleaveSH)));
        }
        if (hasSH0) {
            if (p_->enableShDcPca) {
                const double top10Corr = hasSHRest ? shAcTop10Correlation(rawAttrs, numAcBands, p_->interleaveSH) : 0.0;
                adaptMeta.shKltAcGroups.push_back(applyForwardDcPca(rawAttrs, top10Corr));
            } else {
                applyBt709ColumnTransform(rawAttrs["f_dc_0"], rawAttrs["f_dc_1"], rawAttrs["f_dc_2"]);
            }
        }
    } else {
        // No signalled SH transform: implicit YUV of all bands (the decoders invert it when no transform is present).
        if (p_->convertSHToYUV) {
            adaptMeta.shYUVColor = true;
            if (hasSH0) {
                rgbToYuvBatch(rawAttrs["f_dc_0"].data(), rawAttrs["f_dc_1"].data(), rawAttrs["f_dc_2"].data(),
                              rawAttrs["f_dc_0"].size());
            }
            for (int i = 0; i < numAcBands; ++i) {
                const std::string band_r = acRawKey(i, 0, numAcBands, p_->interleaveSH);
                const std::string band_g = acRawKey(i, 1, numAcBands, p_->interleaveSH);
                const std::string band_b = acRawKey(i, 2, numAcBands, p_->interleaveSH);
                rgbToYuvBatch(rawAttrs.at(band_r).data(), rawAttrs.at(band_g).data(), rawAttrs.at(band_b).data(),
                              rawAttrs.at(band_r).size());
            }
        }
    }

    // Coded order of the AC components: decreasing std of the transformed values, so that the 3 components sharing a
    // map have similar statistics (TMC2 GS explicit SH mapping, PCCAdaptation::adapt).
    if (hasSHRest && p_->enableShSortedMapping) {
        std::vector<std::pair<double, int>> acStd(static_cast<size_t>(3 * numAcBands));  // (std, interleaved index coefficient * 3 + channel)
        uvgutils::parallelFor(acStd.size(), p_->nbThreads, [&](size_t c) {
            const int i = static_cast<int>(c / 3);
            const int ch = static_cast<int>(c % 3);
            const auto& values = rawAttrs.at(acRawKey(i, ch, numAcBands, p_->interleaveSH));
            double sum = 0.0;
            double sumSq = 0.0;
            for (const float v : values) {
                sum += v;
                sumSq += static_cast<double>(v) * v;
            }
            const double n = static_cast<double>(values.size());
            acStd[c] = {std::sqrt(std::max(0.0, sumSq / n - (sum / n) * (sum / n))), (i + 1) * 3 + ch};
        });
        std::stable_sort(acStd.begin(), acStd.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
        adaptMeta.shMappingTable = {0, 1, 2};
        for (const auto& entry : acStd) adaptMeta.shMappingTable.push_back(entry.second);
    }

    // The SH quantization regions depend on the transformed AC bands (TMC2 GS: std ratio of the bands 1-9 to 11-13).
    const double stdRatio = (p_->enableShNonUniformQuantization && hasSHRest) ? shAcStdRatio(rawAttrs, numAcBands) : 0.0;
    if (hasSH0) {
        if (p_->attrPrecisionInput == 10) {
            quantizeAttrSHDC<uint16_t, GeometryGaussianSplatAttr10>(rawAttrs["f_dc_0"], rawAttrs["f_dc_1"], rawAttrs["f_dc_2"], payload, adaptMeta, stdRatio);
        } else if (p_->attrPrecisionInput == 8) {
            quantizeAttrSHDC<uint8_t, GeometryGaussianSplatAttr8>(rawAttrs["f_dc_0"], rawAttrs["f_dc_1"], rawAttrs["f_dc_2"], payload, adaptMeta, stdRatio);
        }
    }
    if (hasSHRest) {
        if (p_->attrPrecisionInput == 10) {
            quantizeAttrSHAC<uint16_t, GeometryGaussianSplatAttr10>(rawAttrs, payload, adaptMeta, numAcBands, stdRatio);
        } else if (p_->attrPrecisionInput == 8) {
            quantizeAttrSHAC<uint8_t, GeometryGaussianSplatAttr8>(rawAttrs, payload, adaptMeta, numAcBands, stdRatio);
        }
    }
}

}  // namespace uvgformat::adaptation
