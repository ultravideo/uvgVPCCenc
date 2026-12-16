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

#include "adaptation/gsShKlt.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <utility>

#include "adaptation/symEigen.hpp"
#include "utils/parameters.hpp"
#include "uvgutils/parallelFor.hpp"
#include "uvgutils/threadqueue.hpp"

namespace uvgformat::adaptation {

namespace {

const std::vector<std::vector<int>> kAcGroups = {
    {1, 5, 11}, {3, 7, 13}, {4, 10}, {8, 14}, {2, 6, 12}, {9, 15},
};

constexpr double kAcKltScale = 17.5;
constexpr double kMinAcMeanStd = 0.05;

// Raw f_rest_* property name for AC band `band` (1-indexed, 1..15) and channel `ch`. Only
// unambiguous given the real AC band count (`numAcBands`): interleaved is band-major with a
// fixed stride of 3; planar is channel-major with a stride equal to the actual band count (must
// stay in sync with gsQuantization.cpp's acRawKey, which uses the same convention).
std::string acKey(int band, int ch, int numAcBands, bool interleaved) {
    const int i = band - 1;
    return "f_rest_" + std::to_string(interleaved ? (i * 3 + ch) : (ch * numAcBands + i));
}

}  // anonymous namespace

std::vector<ShKltGroup> applyForwardAcKlt(std::unordered_map<std::string, std::vector<float>>& rawAttrs,
                                           int numAcBands, bool interleaved) {
    std::vector<ShKltGroup> result;
    result.reserve(kAcGroups.size());

    // As TMC2 GS: no AC KLT when the AC bands are nearly flat (mean std of the AC channels below 0.05), the
    // normalization by the std would only widen them. The std of each channel is computed in parallel and summed in
    // channel order.
    std::vector<double> channelStd(static_cast<size_t>(3 * std::max(numAcBands, 0)));
    uvgutils::parallelFor(channelStd.size(), p_->nbThreads, [&](size_t c) {
        const auto& values = rawAttrs.at(acKey(static_cast<int>(c / 3) + 1, static_cast<int>(c % 3), numAcBands, interleaved));
        double sum = 0.0;
        double sumSq = 0.0;
        for (float v : values) {
            sum += v;
            sumSq += static_cast<double>(v) * v;
        }
        const double n = static_cast<double>(std::max<size_t>(values.size(), 1));
        channelStd[c] = std::sqrt(std::max(0.0, sumSq / n - (sum / n) * (sum / n)));
    });
    double totalStd = 0.0;
    for (const double s : channelStd) totalStd += s;
    const int stdCount = static_cast<int>(channelStd.size());
    if (stdCount == 0 || totalStd / stdCount < kMinAcMeanStd) {
        return result;
    }

    // The groups have disjoint bands: each group is computed by one thread, the groups in parallel (largest first).
    std::vector<const std::vector<int>*> groups;
    for (const auto& bandIndices : kAcGroups) {
        if (std::all_of(bandIndices.begin(), bandIndices.end(), [&](int band) { return band <= numAcBands; })) {
            groups.push_back(&bandIndices);
        }
    }
    std::vector<size_t> groupOrder(groups.size());
    std::iota(groupOrder.begin(), groupOrder.end(), size_t(0));
    std::stable_sort(groupOrder.begin(), groupOrder.end(), [&](size_t a, size_t b) { return groups[a]->size() > groups[b]->size(); });
    std::vector<std::optional<ShKltGroup>> groupResults(groups.size());
    uvgutils::parallelFor(groupOrder.size(), p_->nbThreads, [&](size_t orderIndex) {
        const size_t g = groupOrder[orderIndex];
        const auto& bandIndices = *groups[g];
        const size_t size = bandIndices.size();
        const size_t fullSize = size * 3;

        std::vector<std::vector<float>*> cols(fullSize);
        for (size_t i = 0; i < size; ++i) {
            for (int ch = 0; ch < 3; ++ch) {
                cols[i * 3 + ch] = &rawAttrs.at(acKey(bandIndices[i], ch, numAcBands, interleaved));
            }
        }
        const size_t pointCount = cols[0]->size();
        if (pointCount == 0) {
            return;
        }

        ShKltGroup klt;
        klt.bandIndices = bandIndices;
        klt.mean.assign(fullSize, 0.0);
        klt.sigma.assign(fullSize, 1.0);

        for (size_t j = 0; j < fullSize; ++j) {
            double sum = 0.0;
            for (size_t p = 0; p < pointCount; ++p) {
                sum += (*cols[j])[p];
            }
            klt.mean[j] = sum / static_cast<double>(pointCount);
        }
        for (size_t j = 0; j < fullSize; ++j) {
            double sq = 0.0;
            for (size_t p = 0; p < pointCount; ++p) {
                const double d = static_cast<double>((*cols[j])[p]) - klt.mean[j];
                sq += d * d;
            }
            const double s = std::sqrt(sq / static_cast<double>(pointCount));
            klt.sigma[j] = (s < 1e-10) ? 1.0 : s;
        }

        std::vector<double> cov(fullSize * fullSize, 0.0);
        std::vector<double> normalized(fullSize);
        // SIMD candidate: vectorize across the matrix entries (each entry keeps its sum over the points in point order),
        // not across the points (that would reorder the sums and change the KLT). Same for the projection below (one
        // 9x9 or 6x6 matrix-vector product per point).
        for (size_t p = 0; p < pointCount; ++p) {
            for (size_t j = 0; j < fullSize; ++j) {
                normalized[j] = (static_cast<double>((*cols[j])[p]) - klt.mean[j]) / klt.sigma[j];
            }
            for (size_t r = 0; r < fullSize; ++r) {
                for (size_t c = 0; c < fullSize; ++c) {
                    cov[r + c * fullSize] += normalized[r] * normalized[c];
                }
            }
        }
        const double div = static_cast<double>(pointCount > 1 ? pointCount - 1 : 1);
        for (double& v : cov) {
            v /= div;
        }

        symeigen::SymEigenResult eig;
        if (!symeigen::symEigenDecomposeJacobi(cov, fullSize, eig)) {
            return;
        }

        std::vector<std::pair<double, size_t>> eigPairs(fullSize);
        for (size_t i = 0; i < fullSize; ++i) {
            eigPairs[i] = {eig.eigenvalues[i], i};
        }
        std::sort(eigPairs.rbegin(), eigPairs.rend());

        klt.eigvec.assign(fullSize, std::vector<double>(fullSize, 0.0));
        for (size_t j = 0; j < fullSize; ++j) {
            const size_t src = eigPairs[j].second;
            for (size_t i = 0; i < fullSize; ++i) {
                klt.eigvec[j][i] = eig.eigenvectors[i + src * fullSize];
            }
        }

        std::vector<double> X(fullSize);
        for (size_t p = 0; p < pointCount; ++p) {
            for (size_t j = 0; j < fullSize; ++j) {
                X[j] = (static_cast<double>((*cols[j])[p]) - klt.mean[j]) / klt.sigma[j];
            }
            for (size_t j = 0; j < fullSize; ++j) {
                double y = 0.0;
                for (size_t i = 0; i < fullSize; ++i) {
                    y += klt.eigvec[j][i] * X[i];
                }
                (*cols[j])[p] = static_cast<float>(y / kAcKltScale);
            }
        }

        groupResults[g] = std::move(klt);
    });
    for (auto& klt : groupResults) {
        if (klt) result.push_back(std::move(*klt));
    }
    return result;
}

double shAcTop10Correlation(std::unordered_map<std::string, std::vector<float>>& rawAttrs, int numAcBands,
                            bool interleaved) {
    // As TMC2 GS computeShAcTop10Correlation: mean of the 10 largest absolute correlations between the AC bands
    // (each band averaged over its 3 channels).
    if (numAcBands < 2) return 0.0;
    const size_t pointCount = rawAttrs.at(acKey(1, 0, numAcBands, interleaved)).size();
    if (pointCount == 0) return 0.0;
    std::vector<std::vector<double>> band(static_cast<size_t>(numAcBands), std::vector<double>(pointCount));
    std::vector<double> mean(static_cast<size_t>(numAcBands), 0.0);
    uvgutils::parallelFor(band.size(), p_->nbThreads, [&](size_t l) {
        const int b1 = static_cast<int>(l) + 1;
        const auto& r = rawAttrs.at(acKey(b1, 0, numAcBands, interleaved));
        const auto& g = rawAttrs.at(acKey(b1, 1, numAcBands, interleaved));
        const auto& b = rawAttrs.at(acKey(b1, 2, numAcBands, interleaved));
        for (size_t p = 0; p < pointCount; ++p) {
            band[l][p] = (static_cast<double>(r[p]) + g[p] + b[p]) / 3.0;
            mean[l] += band[l][p];
        }
        mean[l] /= static_cast<double>(pointCount);
    });
    std::vector<std::pair<int, int>> pairs;
    for (int r = 0; r < numAcBands; ++r) {
        for (int c = r + 1; c < numAcBands; ++c) pairs.emplace_back(r, c);
    }
    std::vector<double> absCorrs(pairs.size());
    uvgutils::parallelFor(pairs.size(), p_->nbThreads, [&](size_t i) {
        const auto [r, c] = pairs[i];
        // SIMD candidate: several band pairs per vector (the sums over the points keep their order).
        double cov = 0.0, varR = 0.0, varC = 0.0;
        for (size_t p = 0; p < pointCount; ++p) {
            const double dr = band[r][p] - mean[r];
            const double dc = band[c][p] - mean[c];
            cov += dr * dc;
            varR += dr * dr;
            varC += dc * dc;
        }
        absCorrs[i] = std::abs(cov / std::sqrt(std::max(1e-20, varR * varC)));
    });
    std::sort(absCorrs.rbegin(), absCorrs.rend());
    const size_t topN = std::min<size_t>(10, absCorrs.size());
    return std::accumulate(absCorrs.begin(), absCorrs.begin() + static_cast<std::ptrdiff_t>(topN), 0.0) /
           static_cast<double>(topN);
}

ShKltGroup applyForwardDcPca(std::unordered_map<std::string, std::vector<float>>& rawAttrs, double top10Corr) {
    // As TMC2 GS computeShDcPca (m76858): PCA of the 3 DC channels (no std normalization), eigenvectors in decreasing
    // eigenvalue order scaled by s (1.25 when the AC bands are correlated, else 2.25), y = E_s (x - mean) / s^2.
    // Signalled as an SH transform group {0} with the scaled matrix: the decoder computes x = E_s^T y + mean.
    std::array<std::vector<float>*, 3> cols = {&rawAttrs.at("f_dc_0"), &rawAttrs.at("f_dc_1"), &rawAttrs.at("f_dc_2")};
    const size_t pointCount = cols[0]->size();
    ShKltGroup pca;
    pca.bandIndices = {0};
    pca.mean.assign(3, 0.0);
    pca.sigma.assign(3, 1.0);
    for (size_t j = 0; j < 3; ++j) {
        pca.mean[j] = std::accumulate(cols[j]->begin(), cols[j]->end(), 0.0) / static_cast<double>(std::max<size_t>(pointCount, 1));
    }
    std::vector<double> cov(9, 0.0);
    for (size_t p = 0; p < pointCount; ++p) {
        std::array<double, 3> d;
        for (size_t j = 0; j < 3; ++j) d[j] = (*cols[j])[p] - pca.mean[j];
        for (size_t r = 0; r < 3; ++r) {
            for (size_t c = 0; c < 3; ++c) cov[r + c * 3] += d[r] * d[c];
        }
    }
    for (double& v : cov) v /= static_cast<double>(pointCount > 1 ? pointCount - 1 : 1);

    symeigen::SymEigenResult eig;
    pca.eigvec.assign(3, std::vector<double>(3, 0.0));
    if (!symeigen::symEigenDecomposeJacobi(cov, 3, eig)) {
        throw std::runtime_error("SH DC PCA: eigendecomposition failed");
    }
    std::vector<std::pair<double, size_t>> eigPairs(3);
    for (size_t i = 0; i < 3; ++i) eigPairs[i] = {eig.eigenvalues[i], i};
    std::sort(eigPairs.rbegin(), eigPairs.rend());
    const double scale = (top10Corr > 0.5) ? 1.25 : 2.25;
    for (size_t j = 0; j < 3; ++j) {
        for (size_t i = 0; i < 3; ++i) pca.eigvec[j][i] = eig.eigenvectors[i + eigPairs[j].second * 3] * scale;
    }

    constexpr size_t kBlockPoints = 16384;
    uvgutils::parallelFor((pointCount + kBlockPoints - 1) / kBlockPoints, p_->nbThreads, [&](size_t block) {
        for (size_t p = block * kBlockPoints; p < std::min(pointCount, (block + 1) * kBlockPoints); ++p) {
            std::array<double, 3> x;
            for (size_t j = 0; j < 3; ++j) x[j] = (*cols[j])[p] - pca.mean[j];
            for (size_t j = 0; j < 3; ++j) {
                double y = 0.0;
                for (size_t i = 0; i < 3; ++i) y += pca.eigvec[j][i] * x[i];
                (*cols[j])[p] = static_cast<float>(y / (scale * scale));
            }
        }
    });
    return pca;
}

}  // namespace uvgformat::adaptation
