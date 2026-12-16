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

#include "adaptation/gsScalePowerTransform.hpp"

#include <algorithm>
#include <cmath>
#include <functional>

#include "utils/parameters.hpp"
#include "uvgutils/parallelFor.hpp"
#include "uvgutils/threadqueue.hpp"

namespace uvgformat::adaptation {

namespace {

// Values processed per parallel task.
constexpr size_t kBlockValues = 65536;

size_t blockCount(size_t n) { return (n + kBlockValues - 1) / kBlockValues; }

// Sorts values: chunks sorted in parallel, then merged pairwise (the merges of a round in parallel). Gives the same
// sequence as std::sort (equal floats are indistinguishable).
void parallelSort(std::vector<float>& values) {
    const size_t chunkCount = std::min(p_->nbThreads, std::max(size_t(1), values.size() / kBlockValues));
    std::vector<size_t> bounds(chunkCount + 1);
    for (size_t c = 0; c <= chunkCount; ++c) bounds[c] = values.size() * c / chunkCount;
    uvgutils::parallelFor(chunkCount, chunkCount, [&](size_t c) {
        std::sort(values.begin() + static_cast<std::ptrdiff_t>(bounds[c]), values.begin() + static_cast<std::ptrdiff_t>(bounds[c + 1]));
    });
    for (size_t width = 1; width < chunkCount; width *= 2) {
        const size_t mergeCount = (chunkCount + 2 * width - 1) / (2 * width);
        uvgutils::parallelFor(mergeCount, p_->nbThreads, [&](size_t m) {
            const size_t first = m * 2 * width;
            const size_t middle = std::min(first + width, chunkCount);
            const size_t last = std::min(first + 2 * width, chunkCount);
            if (middle < last) {
                std::inplace_merge(values.begin() + static_cast<std::ptrdiff_t>(bounds[first]),
                                   values.begin() + static_cast<std::ptrdiff_t>(bounds[middle]),
                                   values.begin() + static_cast<std::ptrdiff_t>(bounds[last]));
            }
        });
    }
}

double normalizeToUnit(double value, double minV, double maxV) {
    if (maxV <= minV) {
        return 0.0;
    }
    return std::clamp((value - minV) / (maxV - minV), 0.0, 1.0);
}

void metricsForPower(double power, uint32_t numBins, double Q, double valRange, double valMin, size_t N,
                     double sumWeights, double log10MaxVal, const std::vector<float>& xSorted,
                     const std::vector<double>& prefixW1, const std::vector<double>& prefixW2,
                     const std::vector<double>& prefixW3, double& outPsnr, double& outEntropy) {
    const double invP = 1.0 / power;
    std::vector<size_t> splitIdx(numBins - 1);
    for (uint32_t k = 1; k < numBins; ++k) {
        const double edgeVal = std::pow((k - 0.5) / Q, invP);
        splitIdx[k - 1] = static_cast<size_t>(
            std::lower_bound(xSorted.begin(), xSorted.end(), static_cast<float>(edgeVal)) - xSorted.begin());
    }
    std::vector<size_t> starts(numBins), ends(numBins);
    starts[0] = 0;
    ends[numBins - 1] = N;
    for (uint32_t k = 1; k < numBins; ++k) {
        starts[k] = splitIdx[k - 1];
        ends[k - 1] = splitIdx[k - 1];
    }

    double entropy = 0.0;
    for (uint32_t k = 0; k < numBins; ++k) {
        const size_t count = ends[k] - starts[k];
        if (count > 0) {
            const double prob = static_cast<double>(count) / static_cast<double>(N);
            entropy -= prob * std::log2(std::max(prob, 1e-12));
        }
    }

    double totalWeightedError = 0.0;
    for (uint32_t q = 0; q < numBins; ++q) {
        const size_t l = starts[q];
        const size_t r = ends[q];
        if (l >= r) {
            continue;
        }
        const double s1 = prefixW1[r] - prefixW1[l];
        const double s2 = prefixW2[r] - prefixW2[l];
        const double s3 = prefixW3[r] - prefixW3[l];
        const double qNorm = std::max(std::min(static_cast<double>(q) / Q, 1.0), 1e-7);
        const double rec = std::exp(std::pow(qNorm, invP) * valRange + valMin);
        totalWeightedError += s3 - 2.0 * rec * s2 + rec * rec * s1;
    }
    const double weightedMse = totalWeightedError / sumWeights;
    outPsnr = 20.0 * (log10MaxVal - 0.5 * std::log10(std::max(weightedMse, 1e-12)));
    outEntropy = entropy;
}

double findBestPowerFromGrid(const std::vector<float>& powerGrid, double baselineRate, double baselinePsnr,
                             uint32_t numBins, double Q, double valRange, double valMin, size_t N,
                             double sumWeights, double log10MaxVal, const std::vector<float>& xSorted,
                             const std::vector<double>& prefixW1, const std::vector<double>& prefixW2,
                             const std::vector<double>& prefixW3, double rateMin, double ratePtp, double psnrMin,
                             double psnrPtp, bool useNormParams, double& outRateMin, double& outRatePtp,
                             double& outPsnrMin, double& outPsnrPtp) {
    std::vector<double> psnrVals(powerGrid.size()), rateVals(powerGrid.size());
    for (size_t i = 0; i < powerGrid.size(); ++i) {
        metricsForPower(powerGrid[i], numBins, Q, valRange, valMin, N, sumWeights, log10MaxVal, xSorted, prefixW1,
                        prefixW2, prefixW3, psnrVals[i], rateVals[i]);
    }
    std::vector<double> rateGain, psnrDrop;
    std::vector<float> validPowers;
    for (size_t i = 0; i < powerGrid.size(); ++i) {
        const double rg = baselineRate - rateVals[i];
        if (rg > 0.0) {
            rateGain.push_back(rg);
            psnrDrop.push_back(baselinePsnr - psnrVals[i]);
            validPowers.push_back(powerGrid[i]);
        }
    }
    if (validPowers.empty()) {
        return -1.0;
    }
    if (!useNormParams) {
        outRateMin = *std::min_element(rateGain.begin(), rateGain.end());
        const double rMax = *std::max_element(rateGain.begin(), rateGain.end());
        outRatePtp = rMax - outRateMin + 1e-12;
        outPsnrMin = *std::min_element(psnrDrop.begin(), psnrDrop.end());
        const double pMax = *std::max_element(psnrDrop.begin(), psnrDrop.end());
        outPsnrPtp = pMax - outPsnrMin + 1e-12;
    } else {
        outRateMin = rateMin;
        outRatePtp = ratePtp;
        outPsnrMin = psnrMin;
        outPsnrPtp = psnrPtp;
    }
    double bestScore = -1e18;
    float bestPower = validPowers[0];
    for (size_t i = 0; i < validPowers.size(); ++i) {
        const double score = (rateGain[i] - outRateMin) / outRatePtp - (psnrDrop[i] - outPsnrMin) / outPsnrPtp;
        if (score > bestScore) {
            bestScore = score;
            bestPower = validPowers[i];
        }
    }
    return static_cast<double>(bestPower);
}

}  // anonymous namespace

double findOptimalScalePower(const std::vector<double>& normalizedAllChannels, uint32_t bitDepth, double valMin,
                             double valMax) {
    if (normalizedAllChannels.empty()) {
        return 4.0;
    }
    const uint32_t numBins = 1u << bitDepth;
    const double Q = static_cast<double>(numBins - 1);
    const double valRange = valMax - valMin;
    const size_t N = normalizedAllChannels.size();

    std::vector<float> xSorted(N);
    uvgutils::parallelFor(blockCount(N), p_->nbThreads, [&](size_t block) {
        for (size_t i = block * kBlockValues; i < std::min(N, (block + 1) * kBlockValues); ++i) {
            xSorted[i] = static_cast<float>(normalizedAllChannels[i]);
        }
    });
    parallelSort(xSorted);

    // SIMD candidate: exp here and pow in the quantization below need a vector math library (SLEEF, SVML), whose results
    // can differ from libm in the last bit: the scale power and the quantized values could change.
    std::vector<double> wSorted(N);
    uvgutils::parallelFor(blockCount(N), p_->nbThreads, [&](size_t block) {
        for (size_t i = block * kBlockValues; i < std::min(N, (block + 1) * kBlockValues); ++i) {
            wSorted[i] = std::exp(xSorted[i] * valRange + valMin);
        }
    });
    double sumWeights = 0.0;
    for (double w : wSorted) {
        sumWeights += w;
    }
    const double log10MaxVal = std::log10(wSorted.back());

    std::vector<double> prefixW1(N + 1, 0.0), prefixW2(N + 1, 0.0), prefixW3(N + 1, 0.0);
    for (size_t i = 0; i < N; ++i) {
        const double w = wSorted[i];
        prefixW1[i + 1] = prefixW1[i] + w;
        prefixW2[i + 1] = prefixW2[i] + w * w;
        prefixW3[i + 1] = prefixW3[i] + w * w * w;
    }

    double baselinePsnr, baselineRate;
    metricsForPower(1.0, numBins, Q, valRange, valMin, N, sumWeights, log10MaxVal, xSorted, prefixW1, prefixW2,
                    prefixW3, baselinePsnr, baselineRate);

    constexpr int kCoarseN = 40;
    std::vector<float> coarseGrid(kCoarseN);
    for (int i = 0; i < kCoarseN; ++i) {
        coarseGrid[i] = static_cast<float>(3.5 + (4.5 / (kCoarseN - 1)) * i);
    }
    double cRateMin, cRatePtp, cPsnrMin, cPsnrPtp;
    const double coarsePower =
        findBestPowerFromGrid(coarseGrid, baselineRate, baselinePsnr, numBins, Q, valRange, valMin, N, sumWeights,
                              log10MaxVal, xSorted, prefixW1, prefixW2, prefixW3, 0, 0, 0, 0, false, cRateMin,
                              cRatePtp, cPsnrMin, cPsnrPtp);
    if (coarsePower < 0.0) {
        return 3.5;
    }

    constexpr int kFineN = 20;
    const double fLo = std::max(3.5, coarsePower - 0.3);
    const double fHi = std::min(8.0, coarsePower + 0.3);
    std::vector<float> fineGrid(kFineN);
    for (int i = 0; i < kFineN; ++i) {
        fineGrid[i] = static_cast<float>(fLo + (fHi - fLo) / (kFineN - 1) * i);
    }
    double fRateMin, fRatePtp, fPsnrMin, fPsnrPtp;
    const double finePower =
        findBestPowerFromGrid(fineGrid, baselineRate, baselinePsnr, numBins, Q, valRange, valMin, N, sumWeights,
                              log10MaxVal, xSorted, prefixW1, prefixW2, prefixW3, cRateMin, cRatePtp, cPsnrMin,
                              cPsnrPtp, true, fRateMin, fRatePtp, fPsnrMin, fPsnrPtp);
    const double optimal = (finePower < 0.0) ? coarsePower : finePower;
    return std::round(optimal * 100.0) / 100.0;
}

PlsNodes computePlsNodesFromPower(double power, uint32_t bitDepth) {
    constexpr double kSThresh = 0.60;
    constexpr double kMaxStepRatio = 8.0;
    const uint32_t N = (1u << bitDepth) - 1u;  // as TMC2: the last step size is derived from the maximum quantized value

    PlsNodes nodes{};
    nodes.x1 = std::max(0.005, std::min(0.49, std::pow(kSThresh, power)));
    const double dx1 = nodes.x1;
    const double dx2 = 1.0 - nodes.x1;
    nodes.n1 = static_cast<int>(std::max(1.0, std::ceil(dx1 * N / (dx1 + kMaxStepRatio * dx2))));
    const int n2 = static_cast<int>(N) - nodes.n1;
    nodes.step1 = dx1 / nodes.n1;
    nodes.step2 = dx2 / std::max(1, n2);
    return nodes;
}

ScalePowerTransformResult applyForwardScalePowerTransform(const std::array<const std::vector<float>*, 3>& channels,
                                                           const std::array<std::pair<float, float>, 3>& bounds,
                                                           uint32_t bitDepth, bool useNonUniformSubMode) {
    // Normalized values of the 3 channels one after the other.
    std::vector<size_t> offsets = {0, channels[0]->size(), channels[0]->size() + channels[1]->size()};
    std::vector<double> normAll(offsets[2] + channels[2]->size());
    for (int ch = 0; ch < 3; ++ch) {
        const std::vector<float>& values = *channels[ch];
        uvgutils::parallelFor(blockCount(values.size()), p_->nbThreads, [&](size_t block) {
            for (size_t i = block * kBlockValues; i < std::min(values.size(), (block + 1) * kBlockValues); ++i) {
                normAll[offsets[ch] + i] = normalizeToUnit(values[i], bounds[ch].first, bounds[ch].second);
            }
        });
    }

    const double power = findOptimalScalePower(normAll, bitDepth, bounds[0].first, bounds[0].second);
    const uint32_t maxVal = (1u << bitDepth) - 1u;
    const PlsNodes pls = useNonUniformSubMode ? computePlsNodesFromPower(power, bitDepth) : PlsNodes{};

    ScalePowerTransformResult result;
    result.power = power;
    for (int ch = 0; ch < 3; ++ch) {
        const size_t n = channels[ch]->size();
        result.quantized[ch].resize(n);
        uvgutils::parallelFor(blockCount(n), p_->nbThreads, [&](size_t block) {
        for (size_t i = block * kBlockValues; i < std::min(n, (block + 1) * kBlockValues); ++i) {
            const double norm = normalizeToUnit((*channels[ch])[i], bounds[ch].first, bounds[ch].second);
            const double pwr = std::clamp(std::pow(norm, power), 0.0, 1.0);  // scaling factor is always 1.0, a no-op
            int q;
            if (useNonUniformSubMode) {
                if (pwr < pls.x1) {
                    // TMC2 GS quantizeScales lets a value just below x1 round to n1 (= x1); clamping it to n1 - 1 (default)
                    // differs from TMC2 on ~0.1 % of the scale samples but measured better: without the clamp, BD-rate
                    // +0.33 % on 7 CTC sequences, +2.1 % on gymnast (plan uvgvpcc-gs-paper 2026-12-10-1200, T6).
                    q = static_cast<int>(std::round(pwr / pls.step1));
                    q = std::clamp(q, 0, p_->scalePlsClampFirstSegment ? pls.n1 - 1 : static_cast<int>(maxVal));
                } else {
                    q = pls.n1 + static_cast<int>(std::round((pwr - pls.x1) / pls.step2));
                    q = std::clamp(q, pls.n1, static_cast<int>(maxVal));
                }
            } else {
                q = static_cast<int>(std::round(pwr * maxVal));
                q = std::clamp(q, 0, static_cast<int>(maxVal));
            }
            result.quantized[ch][i] = static_cast<uint16_t>(q);
        }
        });
    }
    return result;
}

}  // namespace uvgformat::adaptation
