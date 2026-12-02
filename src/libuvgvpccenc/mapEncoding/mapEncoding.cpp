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

/// \file Entry point for the map encoding process.

#include "mapEncoding.hpp"

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include "abstract2DMapEncoder.hpp"
#include "encoderKvazaar.hpp"
#if LINK_FFMPEG
#include "encoderFFmpeg.hpp"
#endif

#include "utils/parameters.hpp"
#include "uvgutils/log.hpp"
#include "utils/types.hpp"

using namespace uvgvpcc_enc;

namespace {

std::unique_ptr<Abstract2DMapEncoder> occupancyMapDSEncoder;
std::unique_ptr<Abstract2DMapEncoder> geometryMapEncoder;
std::unique_ptr<Abstract2DMapEncoder> attributeMapEncoder;

bool usesEncoder(const std::string& encoderName) {
    return p_->occupancyEncoderName == encoderName || p_->geometryEncoderName == encoderName || p_->attributeEncoderName == encoderName;
}

// The encoder names are checked by verifyConfig, FFmpeg included when the build does not have it.
std::unique_ptr<Abstract2DMapEncoder> createEncoder(const ENCODER_TYPE& encoderType, const std::string& encoderName,
                                                    [[maybe_unused]] const std::string& ffmpegCommandLine) {
    if (encoderName == "Kvazaar") {
        return std::make_unique<EncoderKvazaar>(encoderType);
    }
#if LINK_FFMPEG
    if (encoderName == "FFmpeg") {
        return std::make_unique<EncoderFFmpeg>(encoderType, ffmpegCommandLine);
    }
#endif
    throw std::logic_error("Unknown 2D encoder '" + encoderName + "', refused by verifyConfig.");
}

}  // anonymous namespace

bool MapEncoding::isFFmpegAvailable() {
#if LINK_FFMPEG
    return true;
#else
    return false;
#endif
}

void MapEncoding::initializeStaticParameters() {
    if (usesEncoder("Kvazaar")) {
        EncoderKvazaar::initializeLogCallback();
    }
#if LINK_FFMPEG
    if (usesEncoder("FFmpeg")) {
        EncoderFFmpeg::initializeLogCallback();
    }
#endif
}

void MapEncoding::initializeEncoderPointers() {
    occupancyMapDSEncoder = createEncoder(OCCUPANCY, p_->occupancyEncoderName, p_->occupancyFFmpeg);
    geometryMapEncoder = createEncoder(GEOMETRY, p_->geometryEncoderName, p_->geometryFFmpeg);
    attributeMapEncoder = createEncoder(ATTRIBUTE, p_->attributeEncoderName, p_->attributeFFmpeg);

    // The VPS signals one codec group for the three videos (ptl_profile_codec_group_idc).
    const uint8_t occupancyGroup = occupancyMapDSEncoder->codecGroupIdc();
    const uint8_t geometryGroup = geometryMapEncoder->codecGroupIdc();
    const uint8_t attributeGroup = attributeMapEncoder->codecGroupIdc();
    if (geometryGroup != occupancyGroup || attributeGroup != occupancyGroup) {
        throw std::invalid_argument(
            "The occupancy, geometry and attribute videos must use the same video codec, as V-PCC signals a single codec group for the three "
            "videos. Their codec groups (0 AVC, 1 HEVC) are: occupancy " + std::to_string(occupancyGroup) + ", geometry " +
            std::to_string(geometryGroup) + ", attribute " + std::to_string(attributeGroup) + ". Kvazaar codes HEVC.");
    }
}

uint8_t MapEncoding::codecGroupIdc() { return occupancyMapDSEncoder->codecGroupIdc(); }

void MapEncoding::encodeGOFOccupancyMaps(const std::shared_ptr<uvgvpcc_enc::GOF>& gof) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("MAP ENCODING", "Encode occupancy maps of GOF " + std::to_string(gof->gofId) + ".\n");
    occupancyMapDSEncoder->encodeGOFMaps(gof);
}

void MapEncoding::encodeGOFGeometryMaps(const std::shared_ptr<uvgvpcc_enc::GOF>& gof) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("MAP ENCODING", "Encode geometry maps of GOF " + std::to_string(gof->gofId) + ".\n");
    geometryMapEncoder->encodeGOFMaps(gof);
}

void MapEncoding::encodeGOFAttributeMaps(const std::shared_ptr<uvgvpcc_enc::GOF>& gof) {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("MAP ENCODING", "Encode attribute maps of GOF " + std::to_string(gof->gofId) + ".\n");
    attributeMapEncoder->encodeGOFMaps(gof);
}
