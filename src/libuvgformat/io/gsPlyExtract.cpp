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

#include "io/gsPlyExtract.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <mutex>
#include <optional>
#include <numeric>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "adaptation/gsQuantization.hpp"
#include "io/plyColumns.hpp"
#include "uvgutils/log.hpp"
#include "uvgutils/parallelFor.hpp"
#include "uvgutils/threadqueue.hpp"
#include "utils/parameters.hpp"
#include "uvgformat/uvgFrame.hpp"
#include "uvgformat/uvgFramePayload.hpp"

#if defined(UVG_ENABLE_IMPORTANCE_SCORES)
#include "uvgimportance/importance.hpp"
#endif

namespace uvgformat {

namespace {

// All 3DGS attribute property names loaded from the PLY (normals excluded).
// clang-format off
const std::vector<std::string> kGsAttrNames = {
    "f_dc_0", "f_dc_1", "f_dc_2",
    "f_rest_0",  "f_rest_1",  "f_rest_2",  "f_rest_3",  "f_rest_4",
    "f_rest_5",  "f_rest_6",  "f_rest_7",  "f_rest_8",  "f_rest_9",
    "f_rest_10", "f_rest_11", "f_rest_12", "f_rest_13", "f_rest_14",
    "f_rest_15", "f_rest_16", "f_rest_17", "f_rest_18", "f_rest_19",
    "f_rest_20", "f_rest_21", "f_rest_22", "f_rest_23", "f_rest_24",
    "f_rest_25", "f_rest_26", "f_rest_27", "f_rest_28", "f_rest_29",
    "f_rest_30", "f_rest_31", "f_rest_32", "f_rest_33", "f_rest_34",
    "f_rest_35", "f_rest_36", "f_rest_37", "f_rest_38", "f_rest_39",
    "f_rest_40", "f_rest_41", "f_rest_42", "f_rest_43", "f_rest_44",
    "opacity",
    "scale_0", "scale_1", "scale_2",
    "rot_0", "rot_1", "rot_2", "rot_3",
};

// NOTE: kept for parity with the pre-move gsLoader.cpp -- these two tables are not currently
// referenced anywhere (quantizeAttrSHAC in adaptation/gsQuantization.cpp derives f_rest_*
// property names itself). Left in place as part of this structural move (behavior-preserving);
// flagged separately as dead code, not removed here.
const std::vector<std::string> kGsSHACAttrNamesInterleaved = {
    "f_rest_0",  "f_rest_15", "f_rest_30",
    "f_rest_1",  "f_rest_16", "f_rest_31",
    "f_rest_2",  "f_rest_17", "f_rest_32",
    "f_rest_3",  "f_rest_18", "f_rest_33",
    "f_rest_4",  "f_rest_19", "f_rest_34",
    "f_rest_5",  "f_rest_20", "f_rest_35",
    "f_rest_6",  "f_rest_21", "f_rest_36",
    "f_rest_7",  "f_rest_22", "f_rest_37",
    "f_rest_8",  "f_rest_23", "f_rest_38",
    "f_rest_9",  "f_rest_24", "f_rest_39",
    "f_rest_10", "f_rest_25", "f_rest_40",
    "f_rest_11", "f_rest_26", "f_rest_41",
    "f_rest_12", "f_rest_27", "f_rest_42",
    "f_rest_13", "f_rest_28", "f_rest_43",
    "f_rest_14", "f_rest_29", "f_rest_44"};

const std::vector<std::string> kGsSHACAttrNames = {
    "f_rest_0",  "f_rest_1",  "f_rest_2",  "f_rest_3",  "f_rest_4",
    "f_rest_5",  "f_rest_6",  "f_rest_7",  "f_rest_8",  "f_rest_9",
    "f_rest_10", "f_rest_11", "f_rest_12", "f_rest_13", "f_rest_14",

    "f_rest_15", "f_rest_16", "f_rest_17", "f_rest_18", "f_rest_19",
    "f_rest_20", "f_rest_21", "f_rest_22", "f_rest_23", "f_rest_24",
    "f_rest_25", "f_rest_26", "f_rest_27", "f_rest_28", "f_rest_29",

    "f_rest_30", "f_rest_31", "f_rest_32", "f_rest_33", "f_rest_34",
    "f_rest_35", "f_rest_36", "f_rest_37", "f_rest_38", "f_rest_39",
    "f_rest_40", "f_rest_41", "f_rest_42", "f_rest_43", "f_rest_44"};
// clang-format on

// Rows converted together: a block of rows stays in cache while all its properties are extracted.
constexpr size_t kBlockRows = 4096;

size_t blockCount(size_t n) { return (n + kBlockRows - 1) / kBlockRows; }

// Importance scores of one frame (TMC2 GS readImportanceScores): one value per line in the PLY order, blank lines skipped.
// The file or folder name of a printf pattern (parameter `name`) for a frame number.
std::string patternPath(const std::string& pattern, const char* name, size_t frameNumber) {
    const int len = std::snprintf(nullptr, 0, pattern.c_str(), frameNumber);  // NOLINT(cppcoreguidelines-pro-type-vararg)
    if (len < 0) {
        throw std::runtime_error(std::string("loadGaussianSplat: invalid ") + name + " pattern '" + pattern + "'.");
    }
    std::string path(static_cast<size_t>(len), '\0');
    std::snprintf(path.data(), path.size() + 1, pattern.c_str(), frameNumber);  // NOLINT(cppcoreguidelines-pro-type-vararg)
    return path;
}

std::vector<double> readImportanceScores(size_t frameNumber, size_t pointCount) {
    const std::string fileName = patternPath(p_->importanceScoresPath, "importanceScoresPath", frameNumber);
    std::ifstream ifs(fileName);
    if (!ifs.is_open()) {
        throw std::runtime_error("loadGaussianSplat: cannot open the importance scores file " + fileName);
    }
    std::vector<double> scores;
    scores.reserve(pointCount);
    std::string line;
    while (std::getline(ifs, line)) {
        if (line.find_first_not_of(" \t\r\n") == std::string::npos) {
            continue;
        }
        scores.push_back(std::stod(line));
    }
    if (scores.size() != pointCount) {
        throw std::runtime_error("loadGaussianSplat: " + std::to_string(scores.size()) + " importance scores in " + fileName +
                                 " for " + std::to_string(pointCount) + " Gaussians.");
    }
    uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>("UVGFORMAT", "loadGaussianSplat: importance scores from " + fileName + "\n");
    return scores;
}

#if defined(UVG_ENABLE_IMPORTANCE_SCORES)
// Importance scores computed from the training views of the frame's colmap folder (importanceColmapPath): the scores of
// the importance-scores tool (release_mpeg156 + dependencies/mpeg-gsc-importance patches) on the PLY with the gsTools
// camera positions, from the PLY values as read (before any splat is dropped).
std::vector<double> computeImportanceScores(size_t frameNumber,
                                            const std::vector<std::array<double, 3>>& rawGeo,
                                            const std::unordered_map<std::string, std::vector<float>>& rawAttrs) {
    const auto start = std::chrono::steady_clock::now();
    const std::string sparseDir = patternPath(p_->importanceColmapPath, "importanceColmapPath", frameNumber);
    const std::vector<uvgimportance::View> views = uvgimportance::readColmap(sparseDir);

    const size_t n = rawGeo.size();
    std::vector<float> x(n);
    std::vector<float> y(n);
    std::vector<float> z(n);
    for (size_t i = 0; i < n; ++i) {  // the PLY floats, exactly (read as double)
        x[i] = static_cast<float>(rawGeo[i][0]);
        y[i] = static_cast<float>(rawGeo[i][1]);
        z[i] = static_cast<float>(rawGeo[i][2]);
    }
    const auto column = [&](const char* name) {
        const auto it = rawAttrs.find(name);
        if (it == rawAttrs.end()) {
            throw std::runtime_error(std::string("loadGaussianSplat: importance scores need the property ") + name + ".");
        }
        return it->second.data();
    };
    uvgimportance::GaussianColumns g;
    g.count = n;
    g.x = x.data();
    g.y = y.data();
    g.z = z.data();
    g.opacity = column("opacity");
    g.scale = {column("scale_0"), column("scale_1"), column("scale_2")};
    g.rot = {column("rot_0"), column("rot_1"), column("rot_2"), column("rot_3")};
    const std::vector<float> scores = uvgimportance::computeScores(g, views, p_->nbThreads, static_cast<float>(p_->importanceDownscaleFactor),
                                                                    static_cast<int>(p_->importanceDownscaleMinWidth));

    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    uvgutils::Logger::log<uvgutils::LogLevel::INFO>("UVGFORMAT", "Importance scores of frame " + std::to_string(frameNumber) + ": " +
                                                                     std::to_string(views.size()) + " views from " + sparseDir + ", " +
                                                                     std::to_string(seconds) + " s.\n");
    // float -> double is exact. The importanceScoresPath route reads the tool's text (9 significant digits), a
    // monotone one-to-one map of the floats: the zero test and the sort (the decisions) see the same order.
    return {scores.begin(), scores.end()};
}
#endif

// Drops the splats with a non-finite position or attribute value and, with importance scores, the splats of score 0 (TMC2 GS
// pruning of the Gaussians whose adaptive SH bit depth is 0). The scores are compacted too.
void dropPoints(std::vector<std::array<double, 3>>& rawGeo, std::unordered_map<std::string, std::vector<float>>& rawAttrs,
                std::vector<double>& scores) {
    const size_t n = rawGeo.size();
    std::vector<const float*> columns;
    for (const auto& entry : rawAttrs) {
        columns.push_back(entry.second.data());
    }
    const bool prune = !scores.empty();
    std::vector<uint8_t> keep(n, 1);
    std::vector<size_t> nonFinitePerBlock(blockCount(n), 0);
    std::vector<size_t> prunedPerBlock(blockCount(n), 0);
    uvgutils::parallelFor(nonFinitePerBlock.size(), p_->nbThreads, [&](size_t block) {
        for (size_t i = block * kBlockRows; i < std::min(n, (block + 1) * kBlockRows); ++i) {
            bool finite = std::isfinite(rawGeo[i][0]) && std::isfinite(rawGeo[i][1]) && std::isfinite(rawGeo[i][2]);
            for (size_t c = 0; finite && c < columns.size(); ++c) {
                finite = std::isfinite(columns[c][i]);
            }
            if (!finite) {
                keep[i] = 0;
                ++nonFinitePerBlock[block];
            } else if (prune && !(scores[i] > 0.0)) {
                keep[i] = 0;
                ++prunedPerBlock[block];
            }
        }
    });
    const size_t nonFinite = std::accumulate(nonFinitePerBlock.begin(), nonFinitePerBlock.end(), size_t(0));
    const size_t pruned = std::accumulate(prunedPerBlock.begin(), prunedPerBlock.end(), size_t(0));
    if (nonFinite > 0) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
            "UVGFORMAT", "loadGaussianSplat: dropped " + std::to_string(nonFinite) +
                             " splat(s) with a non-finite position or attribute value.\n");
    }
    if (prune) {
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>(
            "UVGFORMAT", "loadGaussianSplat: pruned " + std::to_string(pruned) + " of " + std::to_string(n) +
                             " splat(s) with an importance score of 0.\n");
    }
    if (nonFinite + pruned == 0) {
        return;
    }

    auto compact = [&keep, n](auto& vec) {
        size_t w = 0;
        for (size_t i = 0; i < n; ++i) {
            if (keep[i]) {
                vec[w++] = std::move(vec[i]);
            }
        }
        vec.resize(w);
    };
    compact(rawGeo);
    for (auto& entry : rawAttrs) {
        compact(entry.second);
    }
    if (!scores.empty()) {
        compact(scores);
    }

    if (rawGeo.empty()) {
        throw std::runtime_error("loadGaussianSplat: no splat left after dropping the non-finite and the zero-importance ones.");
    }
}

// Adaptive SH quantization from the importance scores, as TMC2 GS 28.0 adaptiveQuantizationMode 1 (percentile groups,
// PCCAdaptation.cpp computeImportanceStats / deriveParamsFromImportanceStats / computeGroupIdsPercentile /
// pruneAndGroupAdaptiveQuantization). Statistics of the non-zero scores choose the SH bit shifts of 4 groups and the
// percentiles splitting the non-zero scores (sorted by decreasing score) into them; the score-0 Gaussians form a fifth
// group of shift shBitDepth (0 bits, pruned). TMC2 then removes the empty groups and
// merges the groups of equal shift, which changes no point's shift: the per-point shift is all the encoder needs.
struct ImportanceGroupParams {
    std::vector<int> bitshifts;
    std::vector<int> thresholds;  // percentiles of the non-zero scores
};

ImportanceGroupParams deriveImportanceGroupParams(const std::vector<double>& scores) {
    constexpr double kCvConcentrated = 2.5;   // TMC2 kStatsCvConcentratedThreshold
    constexpr double kCvHeavyTail = 5.0;      // kStatsCvHeavyTailThreshold
    constexpr double kPRatioFlat = 30.0;      // kStatsPRatioFlatThreshold
    constexpr double kPRatioSpread = 300.0;   // kStatsPRatioSpreadThreshold

    std::vector<double> nz;
    for (const double s : scores) {
        if (s > 0.0) nz.push_back(s);
    }
    double cv = 0.0;
    double p80OverP20 = 0.0;
    if (nz.size() >= 2) {
        double sum = 0.0;
        for (const double s : nz) sum += s;
        const double mean = sum / static_cast<double>(nz.size());
        double var = 0.0;
        for (const double s : nz) var += (s - mean) * (s - mean);
        var /= static_cast<double>(nz.size());
        cv = mean > 0.0 ? std::sqrt(var) / mean : 0.0;
        std::sort(nz.begin(), nz.end());
        const auto pct = [&](double p) {
            const double idx = (p / 100.0) * static_cast<double>(nz.size() - 1);
            const auto lo = static_cast<size_t>(std::floor(idx));
            const auto hi = static_cast<size_t>(std::ceil(idx));
            if (lo == hi) return nz[lo];
            const double frac = idx - static_cast<double>(lo);
            return nz[lo] * (1.0 - frac) + nz[hi] * frac;
        };
        const double p20 = pct(20.0);
        p80OverP20 = p20 > 0.0 ? pct(80.0) / p20 : 0.0;
    }

    ImportanceGroupParams out;
    if (cv < kCvConcentrated) {
        return {{0, 0, 2, 3}, {50, 75, 90}};  // nearly uniform importance
    }
    if (cv > kCvHeavyTail && p80OverP20 > kPRatioSpread) {
        out.bitshifts = (p80OverP20 > 500) ? std::vector<int>{0, 2, 3, 5} : std::vector<int>{0, 1, 3, 5};
    } else if (cv >= kCvConcentrated && p80OverP20 > 160.0) {
        out.bitshifts = {0, 1, 2, 4};
    } else if (cv > 4.0 && p80OverP20 > kPRatioFlat) {
        out.bitshifts = {0, 1, 2, 4};
    } else {
        out.bitshifts = {0, 0, 2, 3};
    }
    out.thresholds = (p80OverP20 > 0.0 && p80OverP20 < kPRatioFlat) ? std::vector<int>{65, 80, 95} : std::vector<int>{20, 50, 80};
    uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>(
        "UVGFORMAT", "Importance scores: cv " + std::to_string(cv) + ", p80/p20 " + std::to_string(p80OverP20) + ".\n");
    return out;
}

// TMC2 computes the statistics once, on the first frame, and keeps them for the sequence.
const ImportanceGroupParams& importanceGroupParams(const std::vector<double>& scores) {
    static std::mutex mutex;
    static std::optional<ImportanceGroupParams> cached;
    const std::lock_guard<std::mutex> lock(mutex);
    if (!cached) {
        cached = deriveImportanceGroupParams(scores);
    }
    return *cached;
}

// Per-point SH bit shift (rpdu_sh_bitdepth_delta) from the importance scores of the kept points.
std::vector<uint8_t> shBitDepthDeltas(const std::vector<double>& scores, int shBitDepth) {
    const ImportanceGroupParams& params = importanceGroupParams(scores);
    const int numPercentileGroups = static_cast<int>(params.thresholds.size()) + 1;
    std::vector<int> shifts(params.bitshifts.begin(),
                            params.bitshifts.begin() + std::min<std::ptrdiff_t>(numPercentileGroups, static_cast<std::ptrdiff_t>(params.bitshifts.size())));
    while (static_cast<int>(shifts.size()) < numPercentileGroups) {
        shifts.push_back(shifts.empty() ? shBitDepth : shifts.back());
    }

    std::vector<uint8_t> deltas(scores.size(), static_cast<uint8_t>(shBitDepth));  // score 0: 0 bits
    std::vector<size_t> nonzero;
    for (size_t i = 0; i < scores.size(); ++i) {
        if (scores[i] > 0) nonzero.push_back(i);
    }
    // Same sort as TMC2 (not stable): the order of equal scores, and so the group of the points at a threshold, is the
    // one std::sort gives for this input order.
    std::sort(nonzero.begin(), nonzero.end(), [&scores](size_t a, size_t b) { return scores[a] > scores[b]; });
    std::vector<size_t> groupCount(static_cast<size_t>(numPercentileGroups) + 1, 0);
    size_t prevIdx = 0;
    for (size_t g = 0; g <= params.thresholds.size(); ++g) {
        size_t end = nonzero.size();
        if (g < params.thresholds.size()) {
            end = static_cast<size_t>(std::round(params.thresholds[g] / 100.0 * static_cast<double>(nonzero.size())));
            end = std::max(prevIdx, std::min(end, nonzero.size()));
        }
        const auto delta = static_cast<uint8_t>(std::clamp(shifts[g], 0, shBitDepth));
        for (size_t j = prevIdx; j < end; ++j) deltas[nonzero[j]] = delta;
        groupCount[g] = end - prevIdx;
        prevIdx = end;
    }
    groupCount.back() = scores.size() - nonzero.size();
    std::string log = "Adaptive SH quantization: points per SH bit shift";
    for (size_t g = 0; g < groupCount.size(); ++g) {
        log += " " + std::to_string(g < shifts.size() ? shifts[g] : shBitDepth) + ":" + std::to_string(groupCount[g]);
    }
    uvgutils::Logger::log<uvgutils::LogLevel::INFO>("UVGFORMAT", log + ".\n");
    return deltas;
}

}  // anonymous namespace

std::shared_ptr<uvgFrame> loadGaussianSplat(miniply::PLYReader& reader,
                                             const uint8_t* vertexRows,
                                             bool swapBytes,
                                             const std::string& filePath,
                                             size_t frameNumber) {
    if (p_->geoPrecisionInput == 0 || p_->attrPrecisionInput == 0) {
        throw std::runtime_error(
            "uvgformat::loadGaussianSplat: Both geoPrecisionInput and attrPrecisionInput must be set (> 0) before loading a Gaussian Splat file.");
    }

    auto result = std::make_shared<uvgFrame>();
    result->frameNumber = frameNumber;
    result->sourcePath = filePath;

    const size_t n = reader.element()->count;

    uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>(
        "UVGFORMAT", "loadGaussianSplat: " + std::to_string(n) + " splats from " + filePath + "\n");

    // -------------------------------------------------------------------------
    std::array<uint32_t, 3> posIdx{};
    if (!reader.find_pos(posIdx.data())) {
        throw std::runtime_error("loadGaussianSplat: position properties (x,y,z) not found in " + filePath);
    }
    std::vector<std::array<double, 3>> rawGeo(n);

    // -------------------------------------------------------------------------
    std::unordered_map<std::string, std::vector<float>> rawAttrs;
    std::vector<std::pair<uint32_t, float*>> attrColumns;  // (property index, destination)
    for (const auto& attrName : kGsAttrNames) {
        const uint32_t propIdx = reader.find_property(attrName.c_str());
        if (propIdx == miniply::kInvalidIndex) {
            continue;  // Property absent in this file (e.g. normals-less variant).
        }
        rawAttrs[attrName].resize(n);
        attrColumns.emplace_back(propIdx, rawAttrs[attrName].data());
    }

    if (vertexRows != nullptr) {
        // One pass over the rows, by blocks converted in parallel, with the conversions of miniply.
        const miniply::PLYElement& elem = *reader.element();
        uvgutils::parallelFor(blockCount(n), p_->nbThreads, [&](size_t block) {
            const size_t first = block * kBlockRows;
            const size_t count = std::min(kBlockRows, n - first);
            const uint8_t* rows = vertexRows + first * elem.rowStride;
            for (size_t c = 0; c < 3; ++c) {
                const miniply::PLYProperty& prop = elem.properties[posIdx[c]];
                convertStridedColumn<double>(prop.type, swapBytes, rows + prop.offset, count, elem.rowStride, &rawGeo[first][c], 3);
            }
            for (const auto& [propIdx, dst] : attrColumns) {
                const miniply::PLYProperty& prop = elem.properties[propIdx];
                convertStridedColumn<float>(prop.type, swapBytes, rows + prop.offset, count, elem.rowStride, dst + first, 1);
            }
        });
    } else {
        reader.extract_properties(posIdx.data(), 3, miniply::PLYPropertyType::Double, rawGeo.data());
        for (const auto& [propIdx, dst] : attrColumns) {
            reader.extract_properties(&propIdx, 1, miniply::PLYPropertyType::Float, dst);
        }
    }

    // Importance scores index the rows of the PLY: read and applied before any splat is dropped or reordered.
    std::vector<double> importanceScores;
    if (!p_->importanceScoresPath.empty()) {
        importanceScores = readImportanceScores(frameNumber, n);
    }
#if defined(UVG_ENABLE_IMPORTANCE_SCORES)
    if (!p_->importanceColmapPath.empty()) {
        importanceScores = computeImportanceScores(frameNumber, rawGeo, rawAttrs);
    }
#endif
    dropPoints(rawGeo, rawAttrs, importanceScores);
    if (!importanceScores.empty()) {
        result->adaptMeta.shBitDepthDelta = shBitDepthDeltas(importanceScores, static_cast<int>(p_->attrPrecisionInput));
    }

    adaptation::adapt(rawGeo, rawAttrs, result->payload, result->adaptMeta);

    return result;
}

}  // namespace uvgformat
