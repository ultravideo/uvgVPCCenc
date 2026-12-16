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
 * SOFTWARE EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 * INCLUDING NEGLIGENCE OR OTHERWISE ARISING IN ANY WAY OUT OF THE USE OF THIS
 ****************************************************************************/

#include "mapEncodingStrategy.hpp"

#include <algorithm>
#include <array>
#include <memory>
#include <numeric>
#include <span>
#include <vector>

#include "encoderKvazaar.hpp"
#include "uvgutils/parallelFor.hpp"
#include "uvgutils/threadqueue.hpp"
#include "utils/constants.hpp"
#include "utils/gsMapPacking.hpp"
#include "utils/parameters.hpp"
#include "utils/types.hpp"

namespace uvgvpccgs_enc {

// --- UnpackedMapEncodingStrategy ---

void UnpackedMapEncodingStrategy::initEncoders(EncoderArray& encoders) {
    for (auto& ptr : encoders) {
        ptr = std::make_unique<EncoderKvazaar>();
    }
}

void UnpackedMapEncodingStrategy::encodeGOF(std::shared_ptr<GOF> gof, EncoderArray& encoders) {
    const int numShLevels = shLevelCount(gof);
    for (size_t i = 0; i < encoders.size(); ++i) {
        // SH bands beyond numShLevels were never allocated/written (mapGeneration.cpp leaves
        // them empty) -- skip encoding them entirely rather than encoding an all-zero stream.
        const bool isTruncatedShBand = i >= kMapShBase && i < kMapShBase + 16 && i >= kMapShBase + static_cast<size_t>(numShLevels);
        if (isTruncatedShBand) {
            continue;
        }
        encoders[i]->encodeGOFMaps(gof, i);
    }
}

// ---------------------------------------------------------------------------
// Shared helper
// ---------------------------------------------------------------------------

/// Gathers slot `slot`'s already-packed canvas directly from each frame -- no assembly copy:
/// mapGeneration.cpp's writePatch() writes straight into this buffer at its final position.
static std::vector<std::span<uint16_t>> gatherSlotFrames(const std::shared_ptr<GOF>& gof, size_t slot) {
    std::vector<std::span<uint16_t>> spans;
    spans.reserve(gof->frames.size());
    for (const auto& frame : gof->frames) {
        spans.emplace_back((*frame->frameMapSlot)[slot]);
    }
    return spans;
}

// --- PackedAllTogetherStrategy ---
// TODO: make sure grid mathces implicit packing when enabled
void PackedAllTogetherStrategy::initEncoders(EncoderArray& encoders) {
    encoders[0] = std::make_unique<EncoderKvazaar>();
    // encoders[1..MAX_GS_MAP_SIZE-1] unused
}

void PackedAllTogetherStrategy::encodeGOF(std::shared_ptr<GOF> gof, EncoderArray& encoders) {
    const size_t W = p_->mapWidth;
    const size_t H = gof->mapHeightGOF;
    const int numShLevels = shLevelCount(gof);

    auto spans = gatherSlotFrames(gof, 0);
    const SlotDimensions dims = slotDimensions(0, numShLevels, W, H);

    auto* kvazaar = static_cast<EncoderKvazaar*>(encoders[0].get());
    kvazaar->encode(spans, EncoderKvazaar::slotMasks(gof, 0), dims.width, dims.height, 0, gof->bitstreamMaps[0]);
}

// --- GroupedPackedStrategy ---
// TODO: make sure grid mathces implicit packing when enabled
// Slot layout (must match the attribute layout in writeGSV3cUnits/vps.cpp and gsMapPacking.cpp):
//   slot 0 → geometry
//   slot 1 → non-SH attributes: opacity, scale, rotation (fixed 3x1, unaffected by SH truncation)
//   slot 2 → spherical harmonics levels actually present (0..numShLevels-1)
void GroupedPackedStrategy::initEncoders(EncoderArray& encoders) {
    encoders[0] = std::make_unique<EncoderKvazaar>();  // geometry
    encoders[1] = std::make_unique<EncoderKvazaar>();  // non-SH attrs
    encoders[2] = std::make_unique<EncoderKvazaar>();  // SH attrs
    // encoders[3..MAX_GS_MAP_SIZE-1] unused
}

void GroupedPackedStrategy::encodeGOF(std::shared_ptr<GOF> gof, EncoderArray& encoders) {
    const size_t W = p_->mapWidth;
    const size_t H = gof->mapHeightGOF;
    const int numShLevels = shLevelCount(gof);

    // The 3 streams are encoded concurrently, largest first, each Kvazaar encoder with its full thread count: a
    // single intra frame only parallelises over CTU rows (WPP), which leaves most CPUs idle on the smaller maps when
    // they are encoded one after the other (lego on 20 CPUs: 1.58 -> 1.03 s). Splitting the thread count between the
    // streams is slower. At most attributeEncodingNbThread streams at a time (-t 1 stays single-threaded). The bitstreams
    // do not depend on the thread count or the order.
    static constexpr std::array<size_t, 3> kStreamOrder = {2, 1, 0};
    uvgutils::parallelFor(kStreamOrder.size(), p_->attributeEncodingNbThread, [&](size_t orderIndex) {
        const size_t slot = kStreamOrder[orderIndex];
        if (slot == 0) {
            // Stream 0: geometry alone (W × H)
            encoders[0]->encodeGOFMaps(gof, 0);
            return;
        }
        // Stream 1: non-SH attributes in 3×1 grid (3W × H); stream 2: spherical harmonics, only the levels actually present
        auto spans = gatherSlotFrames(gof, slot);
        const SlotDimensions dims = slotDimensions(slot, numShLevels, W, H);
        auto* kvazaar = static_cast<EncoderKvazaar*>(encoders[slot].get());
        kvazaar->encode(spans, EncoderKvazaar::slotMasks(gof, slot), dims.width, dims.height, slot, gof->bitstreamMaps[slot]);
    });
}

// --- Factory ---

std::unique_ptr<IMapEncodingStrategy> makeMapEncodingStrategy() {
    const auto& mode = p_->packingMode;
    if (mode == "all")     return std::make_unique<PackedAllTogetherStrategy>();
    if (mode == "grouped") return std::make_unique<GroupedPackedStrategy>();
    return std::make_unique<UnpackedMapEncodingStrategy>();
}

}  // namespace uvgvpccgs_enc
