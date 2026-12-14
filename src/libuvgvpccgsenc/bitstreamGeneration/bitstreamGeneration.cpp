/*****************************************************************************
 * This file is part of uvgVPCCenc V-PCC encoder.
 *
 * Copyright (c) 2024-present, Tampere University, ITU/ISO/IEC, project contributors
 * All rights reserved.
 ****************************************************************************/

#include "bitstreamGeneration.hpp"
#include "vps.hpp"
#include "atlas_context.hpp"

#include "uvgutils/log.hpp"
#include "video_sub_bitstream.hpp"

/// \file Entry point for the whole bitstream generation process.

namespace uvgvpccgs_enc {

void BitstreamGeneration::createV3CGOFBitstream(const std::shared_ptr<uvgvpccgs_enc::GOF>& gofUVG, uvgv3cbitstream::v3c_unit_stream* output) {
    uvgutils::Logger::log<uvgutils::LogLevel::INFO>("BITSTREAM GENERATION",
                                                    "GOF " + std::to_string(gofUVG->gofId) + " : Create V3C GOF bitstream using uvgVPCC.\n");
    // --------------- Generate VPS ---------------
    auto v3c_parameter_set = std::make_unique<vps>(gofUVG);

    // --------------- Generate atlas context -------------------
    auto atlas = std::make_unique<atlas_context>();
    atlas->initialize_atlas_context(gofUVG);
    v3c_parameter_set->setPtlFromContent(gofUVG, *atlas);

    for (auto& frame : gofUVG->frames) {
        frame.reset();  // Release memory
    }

    uvgv3cbitstream::V3cGof gof;
    gof.gof_id = gofUVG->gofId;
    gof.n_frames = gofUVG->nbFrames;
    gof.vps = std::move(v3c_parameter_set);
    gof.atlas = std::move(atlas);

    for (auto& bitstreamMap : gofUVG->bitstreamMaps) {
        if (bitstreamMap.empty()) continue;  // packed mode: only bitstreamMaps[0] is populated
        std::vector<uvgv3cbitstream::nal_info> nals;
        byteStreamToSampleStream(bitstreamMap, 4, nals, false);
        gof.vd.push_back(std::make_unique<std::vector<uint8_t>>(std::move(bitstreamMap)));
    }
    const std::vector<uvgv3cbitstream::SerializedUnit> serialized_units = uvgv3cbitstream::writeGSV3cUnits(gof, p_->singleParamSets);


    uvgv3cbitstream::v3c_unit_batch batch;
    batch.v3c_units.reserve(serialized_units.size());
    for (const auto& unit : serialized_units) {
        auto data = std::make_unique<char[]>(unit.len);
        std::copy_n(unit.data.get(), static_cast<std::ptrdiff_t>(unit.len), data.get());
        batch.v3c_units.emplace_back(static_cast<uvgv3cbitstream::VUT>(unit.type), unit.len, std::move(data));
    }
    output->io_mutex.lock();
    output->v3c_unit_batches.push(std::move(batch));
    output->io_mutex.unlock();

    output->available_chunks.release();
}

}  // namespace uvgvpccgs_enc
