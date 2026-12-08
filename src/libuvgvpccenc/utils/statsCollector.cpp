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


#include "statsCollector.hpp"
#include "parameters.hpp"

#include <cassert>
#include <stdexcept>

using namespace uvgvpcc_enc;

void StatsCollector::init(std::size_t frameID) {
    const std::lock_guard<std::mutex> lock(mutex_);
    // Init the stats_ container number to the frameID.
    // Check if there is memory allocation for the new data
        // Size should be = max(frameID)
        // if stats_=[s1, s2, s3] and frame 5 comes :
            // 1- frame 4 exists
            // 2- resize to stats_=[s1, s2, s3, _, _]
            // 3- fill with the new data : stats_=[s1, s2, s3, _, s5]
    if(stats_.size() <= frameID) {
        stats_.resize(frameID+1);
    }


    // Resize the vectors to the number of iterations
    const size_t refineIterations = p_->refineSegmentationIterationCount;
    for(auto& statContainer : stats_){
        if(!statContainer.hasBeenInitialized){
            statContainer.skippedVoxels.resize(refineIterations);
            statContainer.ppiChange.resize(refineIterations);
            statContainer.NoEdge.resize(refineIterations);
            statContainer.IndirectEdge.resize(refineIterations);
            statContainer.SingleEdge.resize(refineIterations);
            statContainer.MultiEdge.resize(refineIterations);
            statContainer.scoreComputations.resize(refineIterations);
            statContainer.NoEdge_R.resize(refineIterations);
            statContainer.IndirectEdge_R.resize(refineIterations);
            statContainer.SingleEdge_R.resize(refineIterations);
            statContainer.MultiEdge_R.resize(refineIterations);
            
            statContainer.hasBeenInitialized = true;
        }
    }
}
void StatsCollector::collectData(size_t frameId, DataId id, size_t data) {
    const std::lock_guard<std::mutex> lock(mutex_);

    assert(frameId < stats_.size());
    if (frameId >= stats_.size()) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("STATS COLLECTOR",
            "Try to collect data for frame "  + std::to_string(frameId) + " but 'stats_' does not seem to have been prepared for this frame yet ; init() for this frame must be call earlier.\n");
        return;   // init() was not called for this frame
    }
    auto& s = stats_[frameId];

    auto inc = [data](std::vector<size_t>& v) {
        assert(data < v.size());
        if (data < v.size()) v[data]++;
    };

    switch (id) {
        case DataId::NumberOfPoints:     s.NumberOfPoints     = data; break;
        case DataId::NumberOfVoxels:     s.numberOfVoxels     = data; break;
        case DataId::NumberOfVoxelsRS:   s.numberOfVoxelsRS   = data; break;
        case DataId::NumberOfPatches:    s.numberOfPatches    = data; break;
        case DataId::NumberOfLostPoints: s.numberOfLostPoints = data; break;

        case DataId::SkippedVoxels:      inc(s.skippedVoxels);     break;
        case DataId::ScoreComputations:  inc(s.scoreComputations); break;
        case DataId::NoEdge:             inc(s.NoEdge);            break;
        case DataId::IndirectEdge:       inc(s.IndirectEdge);      break;
        case DataId::SingleEdge:         inc(s.SingleEdge);        break;
        case DataId::MultiEdge:          inc(s.MultiEdge);         break;
        case DataId::NoEdge_R:           inc(s.NoEdge_R);          break;
        case DataId::IndirectEdge_R:     inc(s.IndirectEdge_R);    break;
        case DataId::SingleEdge_R:       inc(s.SingleEdge_R);      break;
        case DataId::MultiEdge_R:        inc(s.MultiEdge_R);       break;
        case DataId::PpiChange:          inc(s.ppiChange);         break;
    }
}

namespace {

void removeJsonFooter(const std::string& filename) {
    std::ifstream in(filename);
    if (!in.is_open()) return;

    std::string content(
        (std::istreambuf_iterator<char>(in)),
        std::istreambuf_iterator<char>()
    );
    in.close();

    // Find the last occurence of "]"
    const auto pos = content.rfind(']');
    if (pos == std::string::npos) return;

    content.erase(pos);

    std::ofstream out(filename, std::ios::trunc);
    out << content;
    out.close();
}

}  // anonymous namespace

void StatsCollector::writeToFile(const std::string& filename, const size_t gofId) const {
    const std::lock_guard<std::mutex> lock(mutex_);
    /* ---------------------------------------------------------
     * 1) Open the JSON file
     * --------------------------------------------------------- */
    if (gofId == 0) {
        // Create the file if needed, or truncate it if it exists.
        std::ofstream out(filename, std::ios::trunc);
        if (!out.is_open()) {
            throw std::runtime_error("Unable to open file: " + filename);
        }
        out << "{\n  \"frames\": [\n";
        out.close();
    } else {
        // Create the file if it does not exist.
        if (!std::ifstream(filename).good()) {
            std::ofstream init(filename);
            init << "{\n  \"frames\": [\n";
            init.close();
        } else {
            removeJsonFooter(filename);
        }

        std::ofstream out(filename, std::ios::app);
        out << ",\n";
        out.close();
    }

    std::ofstream out(filename, std::ios::app);

    /* ---------------------------------------------------------
     * 2) Write the frames of the GOF
     * --------------------------------------------------------- */
    const size_t start = gofId * p_->sizeGOF;
    const size_t end   = std::min(stats_.size(), (gofId + 1) * p_->sizeGOF);

    for (size_t i = start; i < end; ++i) {
        const auto& s = stats_[i];

        out << "    {\n";
        out << "      \"NumberOfPoints\": "    << s.NumberOfPoints    << ",\n";
        out << "      \"numberOfVoxels\": "     << s.numberOfVoxels     << ",\n";
        out << "      \"numberOfVoxelsRS\": "   << s.numberOfVoxelsRS   << ",\n";

        /* -------- Skipped voxels -------- */
        out << "      \"skippedVoxels\": [";
        for (size_t j = 0; j < s.skippedVoxels.size(); ++j) {
            out << s.skippedVoxels[j];
            if (j + 1 < s.skippedVoxels.size()) out << ", ";
        }
        out << "],\n";

        /* -------- Class histogram -------- */
        out << "      \"classHistogram\": {\n";

        auto writeArray = [&](const std::string& name,
                              const std::vector<size_t>& v,
                              bool last) {
            out << "        \"" << name << "\": [";
            for (size_t j = 0; j < v.size(); ++j) {
                out << v[j];
                if (j + 1 < v.size()) out << ", ";
            }
            out << "]";
            if (!last) out << ",";
            out << "\n";
        };

        writeArray("NoEdge",       s.NoEdge,       false);
        writeArray("IndirectEdge", s.IndirectEdge, false);
        writeArray("SingleEdge",   s.SingleEdge,   false);
        writeArray("MultiEdge",    s.MultiEdge,    true);

        out << "      },\n";

        /* -------- Score computations -------- */
        out << "      \"scoreComputations\": [";
        for (size_t j = 0; j < s.scoreComputations.size(); ++j) {
            out << s.scoreComputations[j];
            if (j + 1 < s.scoreComputations.size()) out << ", ";
        }
        out << "],\n";

        /* -------- Class refinement -------- */
        out << "      \"classRefined\": {\n";
        writeArray("NoEdgeRefined",       s.NoEdge_R,       false);
        writeArray("IndirectEdgeRefined", s.IndirectEdge_R, false);
        writeArray("SingleEdgeRefined",   s.SingleEdge_R,   false);
        writeArray("MultiEdgeRefined",    s.MultiEdge_R,    true);
        out << "      },\n";

        /* -------- PPI changes -------- */
        out << "      \"ppiChange\": [";
        for (size_t j = 0; j < s.ppiChange.size(); ++j) {
            out << s.ppiChange[j];
            if (j + 1 < s.ppiChange.size()) out << ", ";
        }
        out << "],\n";

        /* -------- Patches & lost points -------- */
        out << "      \"numberOfPatches\": "    << s.numberOfPatches    << ",\n";
        out << "      \"numberOfLostPoints\": " << s.numberOfLostPoints << "\n";
        out << "    }";

        if (i + 1 < end) out << ",";
        out << "\n";
    }

    /* ---------------------------------------------------------
     * 3) Close the JSON file
     * --------------------------------------------------------- */
    out << "  ]\n";
    out << "}\n";
    out.close();
}

StatsCollector& stats = StatsCollector::instance();