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

/// \file Main file of the uvgVPCCenc library. Implements the public API.

#include "utils/types.hpp"
#include "uvgvpccenc/uvgvpccenc.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cassert>
#include <chrono>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <iterator>
#include <memory>
#include <mutex>
#include <ostream>
#include <regex>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include "bitstreamGeneration/bitstreamGeneration.hpp"
#include "mapEncoding/mapEncoding.hpp"
#include "mapGeneration/mapGeneration.hpp"
#include "patchGeneration/patchGeneration.hpp"
#include "patchGeneration/utilsPatchGeneration.hpp"
#include "patchPacking/patchPacking.hpp"
#include "utils/constants.hpp"
#include "utils/fileExport.hpp"
#include "utils/parameters.hpp"
#include "utils/preset.hpp"
#include "uvgutils/jobManagement.hpp"
#include "uvgutils/log.hpp"
#include "utils/commonMemory.hpp"

namespace uvgvpcc_enc {

namespace {

Parameters param;
// Map storing all parameters intending to change the state of the encoder from outside of the library.
CommonMemory commonMemory;
std::unordered_map<std::string, std::string> apiInputParameters;
bool errorInAPI = false;

// Life cycle of the encoder: setParameter -> initializeEncoder -> encodeFrame... -> emptyFrameQueue -> stopEncoder.
enum class EncoderState { Created, Initialized, Flushed, Stopped };
EncoderState encoderState = EncoderState::Created;
// Serializes encodeFrame and emptyFrameQueue: the frame and GOF bookkeeping of encodeFrame is not thread-safe.
std::mutex apiCallMutex;

void createDirectory(const std::string& path) {
    std::filesystem::path dirPath(path);
    if (!std::filesystem::exists(dirPath)) {
        if (std::filesystem::create_directory(dirPath)) {
            uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>("UTILS", "Directory created: " + path + ".\n");
        } else {
            throw std::runtime_error("Failed to create directory: " + path);
        }
    } else {
        uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>("UTILS", "Directory already exists: " + path + ".\n");
    }
}

struct ThreadHandler {
    size_t gofId;
    std::shared_ptr<GOF> currentGOF;
    // Constrained patch packing without inter patch packing (LD): the packing job of the previous frame of the current GOF.
    std::shared_ptr<uvgutils::Job> previousFramePackingJob;
};

ThreadHandler g_threadHandler;

void initializeStaticParameters() {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("API", "Initialize static parameters.\n");
    MapEncoding::initializeStaticParameters();
}

void initializeStaticFunctionPointers() {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("API", "Initialize static function pointers.\n");
    MapEncoding::initializeEncoderPointers();
}

inline bool isPowerOfTwo(size_t x) {
    return x && ((x & (x - 1)) == 0);
}

void verifyConfig() {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("VERIFY CONFIG", "Verify the parameter configuration.\n");
    if (p_->timerLog && p_->intermediateFilesDir.empty()) {
        throw std::invalid_argument(
            "The job timeline needs to be exported (timerLog=true) but no intermediate files directory has been set (intermediateFilesDir "
            "parameter is empty).");
    }

    // TMC2 decodes the V3C units from one VPS to the next as one GOF, with new parameter sets and one video sub-bitstream per map type,
    // while each GOF has its own 2D videos: the VPS and the atlas parameter sets must be sent with every GOF.
    if (p_->singleParamSets) {
        throw std::invalid_argument(
            "singleParamSets is not supported by the point cloud encoder: the parameter sets are sent with every GOF, each GOF having its own "
            "2D videos, as TMC2 decodes them.");
    }

    // Each map type has its own 2D encoder. An FFmpeg encoder exists only in a build with ENABLE_FFMPEG and takes its settings from the
    // FFmpeg command line of its map; the three videos must share a V-PCC codec group (MapEncoding::initializeEncoderPointers).
    const auto verifyMapEncoder = [](const std::string& mapName, const std::string& encoderName, const std::string& ffmpegCommandLine) {
        if (encoderName == "FFmpeg" && !MapEncoding::isFFmpegAvailable()) {
            throw std::invalid_argument("The " + mapName + " video is coded with FFmpeg ('" + mapName +
                                        "EncoderName=FFmpeg'), but this build of uvgVPCCenc has no FFmpeg 2D encoder: configure it with "
                                        "-DENABLE_FFMPEG=ON.");
        }
        if (encoderName == "FFmpeg" && ffmpegCommandLine.empty()) {
            throw std::invalid_argument("The " + mapName + " video is coded with FFmpeg but the parameter '" + mapName +
                                        "FFmpeg' is empty: it gives the encoder and its options, for example '" + mapName +
                                        "FFmpeg=-c:v libx265 -preset medium'.");
        }
        if (encoderName != "FFmpeg" && !ffmpegCommandLine.empty()) {
            throw std::invalid_argument("The parameter '" + mapName + "FFmpeg' is set but the " + mapName + " video is coded with " +
                                        encoderName + ": add '" + mapName + "EncoderName=FFmpeg'.");
        }
    };
    verifyMapEncoder("occupancy", p_->occupancyEncoderName, p_->occupancyFFmpeg);
    verifyMapEncoder("geometry", p_->geometryEncoderName, p_->geometryFFmpeg);
    verifyMapEncoder("attribute", p_->attributeEncoderName, p_->attributeFFmpeg);

    // Each map can have its own 2D encoder: the QP is checked against the range of the encoder of its map. Kvazaar accepts [0, 51] whatever
    // the bit depth (HM accepts down to -6 * (bitDepth - 8)). The occupancy map has no QP: it is always lossless.
    auto verifyKvazaarQp = [](const std::string& encoderName, const std::string& qpName, const size_t qp) {
        if (encoderName == "Kvazaar" && qp > 51) {
            throw std::invalid_argument("The parameter '" + qpName + "' (" + std::to_string(qp) +
                                        ") is out of the QP range of Kvazaar, the encoder of this map: [0, 51].");
        }
    };
    verifyKvazaarQp(p_->geometryEncoderName, "geometryEncodingQp", p_->geometryEncodingQp);
    verifyKvazaarQp(p_->attributeEncoderName, "attributeEncodingQp", p_->attributeEncodingQp);

    for (const auto& [map, bypass, masked] : {std::tuple{std::string("geometry"), p_->geometryBypassBgFill, geometryVideoMasked()},
                                              std::tuple{std::string("attribute"), p_->attributeBypassBgFill, attributeVideoMasked()}}) {
        if (bypass && !masked) {
            uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
                "VERIFY CONFIG", "The parameter '" + map + "BypassBgFill' leaves the unoccupied blocks of the " + map +
                                     " maps unfilled. The " + map + " video is not masked (" + map +
                                     "MaskEncoding): the encoder spends bits on them.\n");
        }
    }

    if (p_->maskedResidual != "pocs" && !geometryVideoMasked() && !attributeVideoMasked()) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
            "VERIFY CONFIG", "The parameter 'maskedResidual' is used only with 'geometryMaskEncoding' or 'attributeMaskEncoding'. It is "
                             "ignored.\n");
    }

    if (p_->groupDilation && !p_->doubleLayer) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
            "VERIFY CONFIG", "The parameter 'groupDilation' has no effect in single layer (doubleLayer=false): it acts on the two layers "
                             "of the maps.\n");
    }

    if (p_->groupDilation && p_->doubleLayer && apiInputParameters.find("groupDilation") != apiInputParameters.end() &&
        geometryVideoMasked() && attributeVideoMasked()) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
            "VERIFY CONFIG", "The parameter 'groupDilation' has no effect with 'geometryMaskEncoding' and 'attributeMaskEncoding': the "
                             "background pixels it changes are not coded in the masked geometry and attribute videos.\n");
    }

    // Kvazaar is built for the bit depths 8 and 10 (KVZ_BIT_DEPTHS in dependencies/kvazaar/kvazaar.cmake). The FFmpeg videos are coded at
    // 8 bits (adaptToFFmpegEncoders).
    auto verifyEncodingBitDepth = [](const std::string& bitDepthName, const size_t bitDepth) {
        if (bitDepth != 8 && bitDepth != 10) {
            throw std::invalid_argument("The parameter '" + bitDepthName + "' (" + std::to_string(bitDepth) + ") must be 8 or 10.");
        }
    };
    verifyEncodingBitDepth("geometryEncodingBitDepth", p_->geometryEncodingBitDepth);
    verifyEncodingBitDepth("attributeEncodingBitDepth", p_->attributeEncodingBitDepth);

    if (p_->sizeGOF > p_->maxConcurrentFrames) {
        throw std::runtime_error("The parameter 'maxConcurrentFrames' (" + std::to_string(p_->maxConcurrentFrames) +
                                 ") is lower than the parameter 'sizeGOF' (" + std::to_string(p_->sizeGOF) +
                                 "). It will lead to a deadlock. This is not a valid configuration. Set 'maxConcurrentFrames' to a value "
                                 "greater or equal to 'sizeGOF'.");
    }

    if (p_->sizeGOF == 0) {
        throw std::runtime_error("The parameter 'sizeGOF' (" + std::to_string(p_->sizeGOF) + ") cannot be equal to 0.");
    }

    if (p_->gpaTresholdIoU < 0 || p_->gpaTresholdIoU > 1) {
        throw std::runtime_error("The parameter 'gpaTresholdIoU' has been set to " + std::to_string(p_->gpaTresholdIoU) +
                                 ". This is not a valid value. The threshold should be between 0 and 1.");
    }

    if (p_->gpaTresholdIoU == 1.0) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("VERIFY CONFIG", "The parameter 'gpaTresholdIoU' has been set to " +
                                                                                std::to_string(p_->gpaTresholdIoU) +
                                                                                ". This means that no patches will be matched.");
    }

    if (p_->sizeGOP2DEncoding != 8 && p_->sizeGOP2DEncoding != 16) {
        throw std::runtime_error("The parameter 'sizeGOP2DEncoding' has been set to " +
                                 std::to_string(static_cast<int>(p_->sizeGOP2DEncoding)) +
                                 " which is not a valid. Currently, this parameter is only link to Kvazaar. This encoder accept "
                                 "only a GOP size of 8 or 16. The GOP size is here link to the size of the inter coding pyramid. Lots of "
                                 "other configurations are possible but they are not yet configurable through the uvgVPCCenc interface, but "
                                 "within the encoderKvazaar.cpp file directly.");
    }

    if (!p_->geometryEncodingPuDepthInter.empty()) {
        // One depth range for all the pictures, the form uvgVPCCenc passes to Kvazaar (pu-depth-inter also takes one range per GOP layer)
        const std::string& depths = p_->geometryEncodingPuDepthInter;
        if (!std::regex_match(depths, std::regex("[0-3]-[0-3]")) || depths[0] > depths[2]) {
            throw std::runtime_error("The parameter 'geometryEncodingPuDepthInter' has been set to '" + depths +
                                     "': it takes a range 'min-max' of inter block depths, with 0 <= min <= max <= 3 (0 for 64x64 blocks, 3 "
                                     "for 8x8 blocks), or nothing to keep the value of the Kvazaar preset.");
        }
    }

    if (p_->occupancyEncodingFormat != "YUV420" || p_->geometryEncodingFormat != "YUV420") {
        throw std::runtime_error("The occupancy and geometry videos are coded in YUV420 only ('occupancyEncodingFormat' = '" +
                                 p_->occupancyEncodingFormat + "', 'geometryEncodingFormat' = '" + p_->geometryEncodingFormat + "').");
    }
    if (p_->attributeEncodingFormat != "YUV420" && p_->attributeEncodingFormat != "RGB444") {
        throw std::runtime_error("The parameter 'attributeEncodingFormat' has been set to '" + p_->attributeEncodingFormat +
                                 "': it takes YUV420 or RGB444.");
    }
    if (p_->attributeEncodingFormat == "RGB444" &&
        (p_->occupancyEncoderName != "Kvazaar" || p_->geometryEncoderName != "Kvazaar" || p_->attributeEncoderName != "Kvazaar")) {
        // The HEVC444 codec group covers the three videos, and the FFmpeg encoders code YUV420 only.
        throw std::runtime_error("The parameter 'attributeEncodingFormat' RGB444 needs the three videos coded with Kvazaar.");
    }

    if ((p_->geometryEncodingMode == "LD" || p_->attributeEncodingMode == "LD") && p_->interPatchPacking) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
            "VERIFY CONFIG",
            "You choose to encode the geometry or attribute maps in low-delay mode (LD), but the inter patch packing is on "
            "('interPatchPacking=true'). It packs the patches of a GOF using all its frames, so the encoder waits for the whole GOF.\n");
    }

    // The low-delay GOP of the double layer ("lp-g2d2t2") skips a reference picture. Kvazaar never finishes the encoding when such a GOP
    // meets an intra picture inside the video, so each GOF video must hold only its first intra picture.
    const bool kvazaarLowDelayDoubleLayer = p_->doubleLayer && ((p_->geometryEncodingMode == "LD" && p_->geometryEncoderName == "Kvazaar") ||
                                                                (p_->attributeEncodingMode == "LD" && p_->attributeEncoderName == "Kvazaar"));
    if (kvazaarLowDelayDoubleLayer && p_->intraFramePeriod != 0 && p_->intraFramePeriod < 2 * p_->sizeGOF) {
        throw std::runtime_error("In LD mode with double layer, Kvazaar does not support an intra picture inside the GOF video: the "
                                 "intraFramePeriod (" + std::to_string(p_->intraFramePeriod) +
                                 ") must be 0 (only the first frame) or greater or equal to 2 * sizeGOF (" + std::to_string(2 * p_->sizeGOF) + ").");
    }

    if ((p_->geometryEncodingMode == "RA" || p_->attributeEncodingMode == "RA") && !p_->interPatchPacking) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
            "VERIFY CONFIG",
            "You choose to encode the geometry or attribute maps using Random Acess mode. However, you didn't activate "
            "the inter patch packing. ('interPatchPacking=false')\n");
    }

    if (p_->occupancyEncodingIsLossless == 0) {
        throw std::runtime_error(
            "The occupancy maps should not be encoded in lossy mode. (At least, this is a very dangerous things to try.)");
    }

    // The map dimensions are multiples of the patch packing block size because the single atlas tile must be (ISO/IEC 23090-5, tile
    // partition). Both values are powers of two, so the largest one is a multiple of the other.
    const size_t requiredAlignment = std::max(8 * p_->occupancyMapDSResolution, p_->patchPackingBlockSize);
    auto validateMapDimension = [&](const std::string& paramName, size_t value) {
        // ISO/IEC 23090-5: the atlas tile partitions are at least 64 samples wide and high, and the atlas is a single tile.
        if (value < 64) {
            throw std::invalid_argument("The parameter '" + paramName + "' (" + std::to_string(value) +
                                        ") must be at least 64, the smallest atlas tile dimension allowed by ISO/IEC 23090-5.");
        }
        // Kvazaar crashes when a picture dimension is larger than 65536 (tested with this version). HEVC levels allow at most 16888.
        if (value > 65536) {
            throw std::invalid_argument("The parameter '" + paramName + "' (" + std::to_string(value) +
                                        ") is larger than 65536, the largest picture dimension supported by the 2D encoder.");
        }
        if (value > 16888) {
            uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
                "API", "The parameter '" + paramName + "' (" + std::to_string(value) +
                           ") is larger than 16888, the largest picture dimension of the HEVC levels: decoders may refuse the bitstream.\n");
        }
        if (value % requiredAlignment != 0) {
            const size_t nextValidValue = uvgutils::roundUp(value, requiredAlignment);
            throw std::runtime_error(
                "Invalid " + paramName + " (" + std::to_string(value) + "). "
                "To avoid padding in Kvazaar, all map dimensions (including the downscaled occupancy map) must be multiples of 8, "
                "and ISO/IEC 23090-5 requires multiples of the patchPackingBlockSize. With occupancyMapDSResolution set to " +
                std::to_string(p_->occupancyMapDSResolution) + " and patchPackingBlockSize set to " +
                std::to_string(p_->patchPackingBlockSize) + ", " + paramName + " must be a multiple of " + std::to_string(requiredAlignment) + 
                " (next valid value: " + std::to_string(nextValidValue) + ")."
            );
        }
    };

    validateMapDimension("minimumMapHeight", p_->minimumMapHeight);
    validateMapDimension("mapWidth", p_->mapWidth);


    if (p_->intraFramePeriod != 0) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
            "VERIFY CONFIG",
            "The parameter 'intraFramePeriod' is set. One 2D encoder instance is created for each uvgVPCCenc GOF, so the intraFramePeriod "
            "has an effect only when smaller than the number of video frames of a GOF (sizeGOF, or 2 * sizeGOF for the geometry and "
            "attribute maps in double layer). It is ignored in AI mode.\n");
    }

    if (p_->intraFramePeriod % p_->sizeGOP2DEncoding != 0) {
        throw std::runtime_error("The intraFramePeriod (" + std::to_string(p_->intraFramePeriod) +
                                 ") needs to be a multiple of the GOP length ('sizeGOP2DEncoding'=" + std::to_string(p_->sizeGOP2DEncoding) +
                                 "). C.f. Kvazaar configuration.");
    }

    // In RA mode, each GOF is encoded by a new 2D encoder instance, so each video starts with an intra frame followed by hierarchical GOPs
    // of sizeGOP2DEncoding frames. When the remaining frames are not a multiple of the GOP size, the last GOP of each GOF is cut: its
    // frames keep the QP offsets and references of the GOP table, without the GOP anchor frame.
    const auto logGOPFit = [&](const std::string& mapName, const std::string& mode, size_t nbVideoFrames) {
        if (mode != "RA") {
            return;
        }
        const size_t nbFramesAfterIntra = nbVideoFrames - 1;
        const std::string frameCount = std::to_string(nbVideoFrames) + (nbVideoFrames == 1 ? " frame" : " frames");
        if (nbFramesAfterIntra < p_->sizeGOP2DEncoding) {
            uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>(
                "VERIFY CONFIG", "The " + mapName + " video of a GOF holds " + frameCount + ": not even one complete 2D encoding GOP of " + std::to_string(p_->sizeGOP2DEncoding) +
                                     " frames after the intra frame.\n");
        } else if (nbFramesAfterIntra % p_->sizeGOP2DEncoding != 0) {
            uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>(
                "VERIFY CONFIG", "The " + mapName + " video of a GOF holds " + frameCount + ": the last 2D encoding GOP of " +
                                     std::to_string(p_->sizeGOP2DEncoding) + " frames is cut to " +
                                     std::to_string(nbFramesAfterIntra % p_->sizeGOP2DEncoding) + " frames.\n");
        }
    };
    const size_t nbLayers = p_->doubleLayer ? 2 : 1;
    logGOPFit("occupancy", p_->occupancyEncodingMode, p_->sizeGOF);
    logGOPFit("geometry", p_->geometryEncodingMode, nbLayers * p_->sizeGOF);
    logGOPFit("attribute", p_->attributeEncodingMode, nbLayers * p_->sizeGOF);

    if (p_->exportIntermediateFiles && p_->intermediateFilesDir.empty()) {
        throw std::runtime_error(
            "Intermediate files need to be exported (exportIntermediateFiles=true) but no intermediate files directory has been set "
            "(intermediateFilesDir parameter is empty).");
    }

    if (p_->exportStatistics && p_->intermediateFilesDir.empty()) {
        throw std::runtime_error(
            "Statistics need to be exported (exportStatistics=true) but no intermediate files directory has been set "
            "(intermediateFilesDir parameter is empty).");
    }    

    // The refine segmentation neighbourhoods are squared distances (inclusive) in adjacentPointsSearchFlatOffsets, at least 1 (the 6 face
    // neighbours).
    const auto verifyRSNeighbourhood = [](const std::string& name, const size_t squaredDistance) {
        if (squaredDistance == 0 || squaredDistance >= adjacentPointsSearchFlatOffsets.size()) {
            throw std::runtime_error("The " + name + " (" + std::to_string(squaredDistance) + ") is a squared distance between 1 and " +
                                     std::to_string(adjacentPointsSearchFlatOffsets.size() - 1) + ".");
        }
    };
    verifyRSNeighbourhood("refineSegmentationMaxNNVoxelDistanceLUT", p_->refineSegmentationMaxNNVoxelDistanceLUT);
    verifyRSNeighbourhood("refineSegmentationIDEVDist", p_->refineSegmentationIDEVDist);
    if (p_->useLPS) {
        verifyRSNeighbourhood("LPSRSVoxelDistancePropagation", p_->LPSRSVoxelDistancePropagation);
    }

    if (p_->refineSegmentationIDEVDist > p_->refineSegmentationMaxNNVoxelDistanceLUT) {
        throw std::runtime_error("The refineSegmentationIDEVDist (" +
                                 std::to_string(p_->refineSegmentationIDEVDist) +
                                 ") needs to be smaller or equal to the refineSegmentationMaxNNVoxelDistanceLUT (" +
                                 std::to_string(p_->refineSegmentationMaxNNVoxelDistanceLUT) + ").");
    }

    if (p_->LPSRSVoxelDistancePropagation > p_->refineSegmentationMaxNNVoxelDistanceLUT) {
        throw std::runtime_error("The LPSRSVoxelDistancePropagation (" +
                                 std::to_string(p_->LPSRSVoxelDistancePropagation) +
                                 ") needs to be smaller or equal to the refineSegmentationMaxNNVoxelDistanceLUT (" +
                                 std::to_string(p_->refineSegmentationMaxNNVoxelDistanceLUT) + ").");
    }

    if (p_->lowDelayBitstream && !p_->encoderInfoSEI) {
        throw std::runtime_error(
            "Low delay bitstream (lowDelayBitstream=true) is an experimental feature. It needs the library parameter 'encoderInfoSEI=true' "
            "to work properly.");
    }

    if (p_->lowDelayBitstream && p_->encoderInfoSEI) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("VERIFY CONFIG",
                                                           "Low delay bitstream (lowDelayBitstream=true) is an experimental feature. "
                                                           "The generated bitstream will probably not be decoded by TMC2.\n");
    }

    if (p_->sizeGOF > MAX_GOF_SIZE) {
        throw std::runtime_error("The sizeGOF (" +
                                 std::to_string(p_->sizeGOF) +
                                 ") is bigger than the compilation constant MAX_GOF_SIZE (" +
                                 std::to_string(MAX_GOF_SIZE) + ").");        
    }

    // The per-GOF buffers have MAX_GOF_SIZE entries per frame type: a large compilation constant inflates them and slows down the encoding.
    if constexpr (MAX_GOF_SIZE >= 64) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
            "VERIFY CONFIG", "The compilation constant MAX_GOF_SIZE (" + std::to_string(MAX_GOF_SIZE) +
                                 ") is large: the per-GOF buffers are sized for it, which increases the memory use and slows down the "
                                 "encoding. Keep it close to the largest sizeGOF actually used.\n");
    }

    if (p_->PSmaxAllowedDist2RawPointsDetection >= adjacentPointsSearchFlatOffsets.size()) {
    throw std::runtime_error("The PSmaxAllowedDist2RawPointsDetection (" +
        std::to_string(p_->PSmaxAllowedDist2RawPointsDetection) +
        ") must be smaller than the size of adjacentPointsSearchFlatOffsets (" +
        std::to_string(adjacentPointsSearchFlatOffsets.size()) + ").");
    }
    if (p_->PSMaxPropagationDistance >= adjacentPointsSearchFlatOffsets.size()) {
    throw std::runtime_error("The PSMaxPropagationDistance (" +
        std::to_string(p_->PSMaxPropagationDistance) +
        ") must be smaller than the size of adjacentPointsSearchFlatOffsets (" +
        std::to_string(adjacentPointsSearchFlatOffsets.size()) + ").");
    }   

    
    if (p_->geoBitDepthInput < p_->geoBitDepthShiftVoxel) {
        throw std::runtime_error("The geoBitDepthInput (" +
            std::to_string(p_->geoBitDepthInput) +
            ") is smaller than the geoBitDepthShiftVoxel (" +
            std::to_string(p_->geoBitDepthShiftVoxel) + ")."); 
    }    
        
    if (p_->geoBitDepthInput < p_->geoBitDepthShiftRS) {
        throw std::invalid_argument("The geoBitDepthInput (" + std::to_string(p_->geoBitDepthInput) + ") is smaller than the geoBitDepthShiftRS (" +
                                    std::to_string(p_->geoBitDepthShiftRS) + ").");
    }

    if (p_->geoBitDepthShiftRS < p_->geoBitDepthShiftVoxel) {
        throw std::runtime_error("The geoBitDepthShiftRS (" +
            std::to_string(p_->geoBitDepthShiftRS) +
            ") is smaller than the geoBitDepthShiftVoxel (" +
            std::to_string(p_->geoBitDepthShiftVoxel) + ")."); 
    }

    if (p_->geoBitDepthShiftVoxel == p_->geoBitDepthShiftRS) {
        if(p_->useLPS && p_->LPSRSVoxelDistancePropagation == 1) {
            uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("VERIFY CONFIG",
                                                               "The geoBitDepthShiftVoxel (" +
                std::to_string(p_->geoBitDepthShiftVoxel) +
                ") is equal to the geoBitDepthShiftRS (" +
                std::to_string(p_->geoBitDepthShiftRS) + "). Refine segmentation voxels are the core of the refine segmentation. Currently, the algorithm works on the point level (or the grid-based voxel level) not on RS voxels. Expect lower coding efficiency.\n" +
                "In this situation with active LPS, LPSRSVoxelDistancePropagation (1) might be higher than 1 for better performances.\n");          
        }
        else {
            uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("VERIFY CONFIG",
                                                               "The geoBitDepthShiftVoxel (" +
                std::to_string(p_->geoBitDepthShiftVoxel) +
                ") is equal to the geoBitDepthShiftRS (" +
                std::to_string(p_->geoBitDepthShiftRS) + "). Refine segmentation voxels are the core of the refine segmentation. Currently, the algorithm works on the point level (or the grid-based voxel level) not on RS voxels. Expect lower coding efficiency.\n");
        }  
    }

    if (!isPowerOfTwo(p_->occupancyMapDSResolution)) {
        throw std::runtime_error("The occupancyMapDSResolution (" + std::to_string(p_->occupancyMapDSResolution) + ") must be a power of 2.\n");         
    }
    if (p_->patchPackingBlockSize == 1) {
        throw std::runtime_error("The patchPackingBlockSize (" + std::to_string(p_->patchPackingBlockSize) + ") can't be 1.\n");         
    }   
    // ISO/IEC 23090-5: asps_log2_patch_packing_block_size is coded on 3 bits.
    if (p_->patchPackingBlockSize > 128) {
        throw std::runtime_error("The patchPackingBlockSize (" + std::to_string(p_->patchPackingBlockSize) +
                                 ") must be at most 128: its log2 is coded on 3 bits (ISO/IEC 23090-5).\n");
    }
    if (!isPowerOfTwo(p_->patchPackingBlockSize)) {
        throw std::runtime_error("The patchPackingBlockSize (" + std::to_string(p_->patchPackingBlockSize) + ") must be a power of 2.\n");         
    }          
    if (!isPowerOfTwo(p_->peakPerBlockBlockSize)) {
        throw std::runtime_error("The peakPerBlockBlockSize (" + std::to_string(p_->peakPerBlockBlockSize) + ") must be a power of 2.\n");         
    }

    if (p_->peakPerBlockBlockSize > p_->occupancyMapDSResolution) {
        throw std::runtime_error("The peakPerBlockBlockSize (" +
            std::to_string(p_->peakPerBlockBlockSize) +
            ") is greater than the occupancyMapDSResolution (" +
            std::to_string(p_->occupancyMapDSResolution) + "). The peak per block filtering works on blocks smaller or equal to the occupancy map downscaling blocks.");            
    }

    // The decoder assigns each patch packing block to one patch. A downscaled occupancy block spanning several patch packing blocks would
    // mark pixels of a neighbouring patch as occupied.
    if (p_->occupancyMapDSResolution > p_->patchPackingBlockSize) {
        throw std::runtime_error("The occupancyMapDSResolution (" + std::to_string(p_->occupancyMapDSResolution) +
                                 ") is greater than the patchPackingBlockSize (" + std::to_string(p_->patchPackingBlockSize) +
                                 "). An occupancy block must lie in a single patch packing block.");
    }

    // The geometry maps are 8-bit: the second layer, up to surfaceThickness above the first one, must stay below 256.
    if (p_->surfaceThickness > 254) {
        throw std::runtime_error("The surfaceThickness (" + std::to_string(p_->surfaceThickness) +
                                 ") must be at most 254, the geometry maps being 8-bit.");
    }

    // The maps are 8-bit.
    if (p_->mapGenerationBackgroundValueGeometry > 255 || p_->mapGenerationBackgroundValueAttribute > 255) {
        throw std::runtime_error("The background values of the geometry (" + std::to_string(p_->mapGenerationBackgroundValueGeometry) +
                                 ") and attribute (" + std::to_string(p_->mapGenerationBackgroundValueAttribute) +
                                 ") maps must be at most 255, the maps being 8-bit.");
    }

    if (isLosslessPreset(p_->presetName) && p_->occupancyMapDSResolution != 1) {
        throw std::runtime_error("The presetName (" +
            toString(p_->presetName) +
            ") is lossless but the occupancyMapDSResolution (" +
            std::to_string(p_->occupancyMapDSResolution) + ") is different from 1.");            
    }

    if (isLosslessPreset(p_->presetName) && p_->attributeEncodingFormat != "RGB444") {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("VERIFY CONFIG",
            "The preset is lossless but 'attributeEncodingFormat' is " + p_->attributeEncodingFormat + ": the geometry is decoded exactly, "
            "the colours are not (RGB to YUV 4:2:0 conversion).\n");
    }

    if (p_->applyRSOnInternalVoxels == true && p_->useSBPA == false) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("VERIFY CONFIG",
    "SBPA is disabled (useSBPA=false), but 'applyRSOnInternalVoxels' is set to true. "
            "This parameter is ignored when SBPA is disabled, so whether it is true or false has no effect on the encoding.\n");
    }

    if (p_->PSMaxPropagationDistance == 0 && p_->useLPS == false) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("VERIFY CONFIG",
        "'PSMaxPropagationDistance' is set to 0 while LPS is disabled (useLPS=false). "
        "This disables propagation during the iterative PS patch creation stage. "
        "This is likely unintended: each connected component generated will contain only a single point and will therefore be discarded.\n");
    }

    if (p_->PSMaxPropagationDistance == 0 && p_->useLPS == true) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("VERIFY CONFIG",
        "'PSMaxPropagationDistance' is set to 0 while LPS is enable (useLPS=true). "
        "This disables propagation during the iterative LPS patch creation stage, "
        "except for the first iteration, which uses 'LPSRSVoxelDistancePropagation'. "
        "This is likely unintended: each connected component generated during the "
        "iterative stage will contain only a single point and will therefore be discarded.\n");
    }    

    if (p_->useLosslessPS) {
        if(!p_->useLPS && p_->PSminPointCountPerCC > 0) {
            uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("VERIFY CONFIG","While not using LPS ('p_->useLPS' is set to false), 'useLosslessPS' is set to true, but 'PSminPointCountPerCC' is set to a value greater than 0 (" + std::to_string(p_->PSminPointCountPerCC) + "). This configuration is contradictory and may result in loss patch segmentation.");
        }
        if(p_->useLPS && p_->LPSminNAPValuePerCC > 0) {
            uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("VERIFY CONFIG","While using LPS ('p_->useLPS' is set to true), 'useLosslessPS' is set to true, but 'LPSminNAPValuePerCC' is set to a value greater than 0 (" + std::to_string(p_->LPSminNAPValuePerCC) + "). This configuration is contradictory and may result in loss patch segmentation.");
        }        
    }

    // minLevel 0 disables the depth quantization. Otherwise the bitstream signals log2(minLevel), and the patch depth offset is quantized
    // by minLevel; the depths are coded relative to it in 8-bit geometry maps, so a step larger than the 256 values of a map would leave
    // depths that the maps cannot hold.
    if (p_->minLevel != 0) {
        if (!std::has_single_bit(p_->minLevel) || static_cast<size_t>(std::countr_zero(p_->minLevel)) >= p_->geoBitDepthInput) {
            throw std::invalid_argument("The minLevel (" + std::to_string(p_->minLevel) +
                                        ") must be 0 (no depth quantization) or a power of two smaller than 2^geoBitDepthInput "
                                        "(geoBitDepthInput = " + std::to_string(p_->geoBitDepthInput) + ").");
        }
        if (std::countr_zero(p_->minLevel) > 8) {
            throw std::invalid_argument("The minLevel (" + std::to_string(p_->minLevel) +
                                        ") must be at most 256, the depth range of the 8-bit geometry maps.");
        }
    }

    const size_t hardwareThreads = std::thread::hardware_concurrency();
    for (const auto& [name, value] : {std::pair<std::string, size_t>{"nbThreads", p_->nbThreads},
                                      {"nbThreadPCPart", p_->nbThreadPCPart},
                                      {"occupancyEncodingNbThread", p_->occupancyEncodingNbThread},
                                      {"geometryEncodingNbThread", p_->geometryEncodingNbThread},
                                      {"attributeEncodingNbThread", p_->attributeEncodingNbThread}}) {
        if (hardwareThreads != 0 && value > hardwareThreads) {
            uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("API", "The parameter '" + name + "' (" + std::to_string(value) +
                                                                          ") is larger than the number of hardware threads (" +
                                                                          std::to_string(hardwareThreads) + ").\n");
        }
    }

    if(p_->discardInternalVoxels && p_->applyRSOnInternalVoxels) {
       throw std::runtime_error("discardInternalVoxels and applyRSOnInternalVoxels are both set to true, which is not a valid configuration. If you discard the internal points, you should not compute their PPIs.");            
    }

}

void setInputGeoPrecision() {
    auto geoBitDepthInputIt = apiInputParameters.find("geoBitDepthInput");
    if (geoBitDepthInputIt == apiInputParameters.end()) {
        throw std::runtime_error("The parameter 'geoBitDepthInput' has to be defined.");
    }

    // geoBitDepthInput has been defined by the application
    setParameterValue("geoBitDepthInput", geoBitDepthInputIt->second, false);
    uvgutils::Logger::log<uvgutils::LogLevel::INFO>("API",
                                                    "The geoBitDepthInput is set to '" + std::to_string(p_->geoBitDepthInput) + "'.\n");
}

void setPreset() {
    auto presetNameIt = apiInputParameters.find("presetName");
    if (presetNameIt != apiInputParameters.end()) {  // presetName has been defined by the application
        setParameterValue("presetName", presetNameIt->second, false);
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>("API", "The presetName is set to '" + toString(p_->presetName) + "'.\n");
    } else {  // presetName is not defined by the application. Use the default preset name.
        setParameterValue("presetName", "fast", false);
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>("API", "The presetName is set by default to '" + toString(p_->presetName) + "'.\n");
    }
    applyPreset(param);
}

void setRate() {
    auto rateIt = apiInputParameters.find("rate");
    if (rateIt != apiInputParameters.end()) {  // rate has been defined by the application
        // Here is the expected format: rate=[geometryQP]-[attributeQP]-[occupancyResolution] c.f. ctc rate config files in TMC2
        std::smatch matches;
        if (std::regex_match(rateIt->second, matches, std::regex(R"((\d+)-(\d+)-(\d+))"))) {
            try {
                setParameterValue("geometryEncodingQp", matches[1], false);
                setParameterValue("attributeEncodingQp", matches[2], false);
                if(isLosslessPreset(p_->presetName) && matches[3] != "1") {
                    uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
                        "API", "The 'rate' is set to '" + rateIt->second + "' but the preset is lossless, in which the occupancy map is "
                                   "not downscaled: 'occupancyMapDSResolution' is set to 1 instead of " + matches[3].str() + ".\n");
                    setParameterValue("occupancyMapDSResolution", "1", false);
                } else {
                    setParameterValue("occupancyMapDSResolution", matches[3], false);
                }
            } catch (const std::invalid_argument& e) {
                uvgutils::Logger::log<uvgutils::LogLevel::FATAL>(
                    "LIBRARY", "A problem occurred when assigning the values from the 'rate' parameter. Here is the full match: '" +
                                   matches[0].str() + "'\n");
                throw;
            }
        } else {
            throw std::invalid_argument(
                "The value assigned to the parameter 'rate' does not have a correct format. Here is the given value: '" + rateIt->second +
                "'. The expected format is the following: '[geometryQP]-[attributeQP]-[occupancyResolution]' Here is a correct usage: "
                "'rate=16-22-2'.");
        }
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>("API", "The rate used is '" + rateIt->second + "'.\n");
    } else {  // The rate is not set by the application. Use the default rate which is rate=16-22-2 (R5)
        try {
            setParameterValue("geometryEncodingQp", "16", false);
            setParameterValue("attributeEncodingQp", "22", false);
            
            if(isLosslessPreset(p_->presetName)) {
                setParameterValue("occupancyMapDSResolution", "1", false);
            } else {
                setParameterValue("occupancyMapDSResolution", "2", false);
            }
        } catch (const std::invalid_argument& e) {
            uvgutils::Logger::log<uvgutils::LogLevel::FATAL>("API",
                                                             "A problem occurred when assigning the values from the 'rate' parameter.\n");
            throw;
        }
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>(
            "API", "The rate is not defined in the library command line. The default rate used is '16-22-2'.\n");
    }
}

void setLogParameters() {
    bool defaultErrorsAreFatalValue;
    auto errorsAreFatalIt = apiInputParameters.find("errorsAreFatal");
    if (errorsAreFatalIt != apiInputParameters.end()) {  // errorsAreFatal has been defined by the application
        setParameterValue("errorsAreFatal", errorsAreFatalIt->second, false);
        defaultErrorsAreFatalValue = false;
    } else {  // errorsAreFatal default value
        setParameterValue("errorsAreFatal", std::to_string(uvgutils::errorsAreFatalDefaultValue), false);
        defaultErrorsAreFatalValue = true;
    }
    uvgutils::Logger::setErrorsAreFatal(p_->errorsAreFatal);

    auto logLevelIt = apiInputParameters.find("logLevel");
    if (logLevelIt != apiInputParameters.end()) {  // logLevel has been defined by the application
        setParameterValue("logLevel", logLevelIt->second, false);
        uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>("API", "The logLevel is set to '" + p_->logLevel + "'.\n");
    } else {  // logLevel default value
        setParameterValue("logLevel", uvgutils::LogLevelStr[static_cast<size_t>(uvgutils::logLevelDefaultValue)], false);
        uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>("API", "The logLevel is set by default to '" + p_->logLevel + "'.\n");
    }
    uvgutils::Logger::setLogLevel(static_cast<uvgutils::LogLevel>(std::distance(
        std::begin(uvgutils::LogLevelStr), std::find(std::begin(uvgutils::LogLevelStr), std::end(uvgutils::LogLevelStr), p_->logLevel))));

    if (defaultErrorsAreFatalValue) {
        uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>(
            "API", "The parameter 'errorsAreFatal' is set by default to '" + std::string(p_->errorsAreFatal ? "True" : "False") + "'.\n");
    } else {
        uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>(
            "API", "The parameter 'errorsAreFatal' is set to '" + std::string(p_->errorsAreFatal ? "True" : "False") + "'.\n");
    }
}

// The encoding mode (AI, RA or LD, RA by default) is a pseudo-preset, applied with the preset (applyPreset, utils/preset.cpp).
void setMode() {
    auto modeIt = apiInputParameters.find("mode");
    if (modeIt != apiInputParameters.end()) {  // mode has been defined by the application
        setParameterValue("mode", modeIt->second, false);
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>("API", "The encoding mode is set to '" + toString(p_->mode) + "'.\n");
    } else {  // mode is not defined by the application. Use the default mode.
        setParameterValue("mode", "RA", false);
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>("API", "The encoding mode is set by default to '" + toString(p_->mode) + "'.\n");
    }
}

// The intermediate files, the statistics and the job timeline are all written in the intermediate files directory.
bool usesIntermediateFilesDir() { return p_->exportIntermediateFiles || p_->exportStatistics || p_->timerLog; }

// A parameter set by 'rate' and also individually with another value is a configuration conflict: the user can't know which value wins.
// Exception: with a lossless preset, the occupancy part of the rate is ignored (see setRate), so it does not conflict.
void verifyRateConflicts() {
    const auto rateIt = apiInputParameters.find("rate");
    if (rateIt == apiInputParameters.end()) {
        return;
    }
    std::smatch matches;
    if (!std::regex_match(rateIt->second, matches, std::regex(R"((\d+)-(\d+)-(\d+))"))) {
        return;  // Already refused by setRate.
    }
    const std::array<std::pair<std::string, size_t>, 3> rateParameters{
        {{"geometryEncodingQp", 1}, {"attributeEncodingQp", 2}, {"occupancyMapDSResolution", 3}}};
    for (const auto& [name, group] : rateParameters) {
        const auto paramIt = apiInputParameters.find(name);
        if (paramIt == apiInputParameters.end() || (group == 3 && isLosslessPreset(p_->presetName))) {
            continue;
        }
        // Both values were already converted successfully by setParameterValue.
        if (std::stoull(paramIt->second) != std::stoull(matches[group].str())) {
            uvgutils::Logger::log<uvgutils::LogLevel::ERROR>(
                "API", "The parameter '" + name + "' is set to '" + paramIt->second + "' while 'rate=" + rateIt->second + "' sets it to '" +
                           matches[group].str() + "'. Set either 'rate' or the individual parameters, or give them the same values.\n");
            errorInAPI = true;
        }
    }
}

// The 2D encoding parameters of uvgVPCCenc configure Kvazaar. A video coded with FFmpeg takes its 2D encoding settings from its FFmpeg
// command line (occupancyFFmpeg, geometryFFmpeg, attributeFFmpeg) only, so:
// - a 2D encoding parameter set by the application for such a video would be ignored: it is a configuration error, as 'rate', which sets
//   the QPs of the geometry and attribute videos;
// - the 2D encoding values of the preset are adapted where they change the maps or their signalling, with an INFO message.
// The command line itself is checked by the FFmpeg encoder (EncoderFFmpeg), except the lossless coding of the occupancy video, which
// only gets a warning.
void adaptToFFmpegEncoders() {
    const auto refuse = [](const std::string& name, const std::string& reason) {
        if (apiInputParameters.find(name) != apiInputParameters.end()) {
            uvgutils::Logger::log<uvgutils::LogLevel::ERROR>("API", "The parameter '" + name + "' is set while " + reason + "\n");
            errorInAPI = true;
        }
    };
    // A preset value that does not fit the FFmpeg videos is replaced.
    const auto adaptPresetValue = [](const std::string& name, const std::string& value, const std::string& reason) {
        if (apiInputParameters.find(name) == apiInputParameters.end()) {
            setParameterValue(name, value, true);
            uvgutils::Logger::log<uvgutils::LogLevel::INFO>("API", "The parameter '" + name + "' is set to " + value + " " + reason + "\n");
        }
    };
    // The value of a refused parameter is replaced as well, when errorsAreFatal=false lets the encoding run.
    const auto replaceValue = [&adaptPresetValue](const std::string& name, const std::string& value, const std::string& reason) {
        if (apiInputParameters.find(name) != apiInputParameters.end()) {
            setParameterValue(name, value, true);
        }
        adaptPresetValue(name, value, reason);
    };

    const std::array<std::pair<std::string, std::string>, 3> mapEncoders{
        {{"occupancy", p_->occupancyEncoderName}, {"geometry", p_->geometryEncoderName}, {"attribute", p_->attributeEncoderName}}};
    for (const auto& [map, encoderName] : mapEncoders) {
        if (encoderName != "FFmpeg") {
            continue;
        }
        for (const std::string setting : {"EncodingPreset", "EncodingQp", "EncodingIsLossless", "EncodingBitDepth"}) {
            refuse(map + setting, "the " + map + " video is coded with FFmpeg, which takes its 2D encoding settings from '" + map +
                                      "FFmpeg' only: give this setting in the FFmpeg command line (see the README).");
        }
    }
    if (p_->geometryEncoderName == "FFmpeg") {
        refuse("geometryEncodingPuDepthInter", "the geometry video is coded with FFmpeg: this Kvazaar setting does not apply to it.");
    }
    if (p_->occupancyEncoderName == "FFmpeg") {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
            "API", "The occupancy video is coded with FFmpeg: its command line must make a lossless coding (with libx265: "
                   "'-x265-params lossless=1'). uvgVPCCenc does not check it, and a decoder reconstructs the occupancy map of a lossy "
                   "video without notice.\n");
    }

    const bool geometryFFmpeg = p_->geometryEncoderName == "FFmpeg";
    const bool attributeFFmpeg = p_->attributeEncoderName == "FFmpeg";
    if (geometryFFmpeg || attributeFFmpeg) {
        refuse("rate", "the geometry or attribute video is coded with FFmpeg: 'rate' sets the QPs of the Kvazaar videos. Set "
                       "'occupancyMapDSResolution', the QP of a Kvazaar video with its parameter (geometryEncodingQp, "
                       "attributeEncodingQp), and the QP of an FFmpeg video in its command line (see the README for the CTC rates).");
    }
    for (const auto& [map, isFFmpeg, bitDepth] : {std::tuple{std::string("geometry"), geometryFFmpeg, p_->geometryEncodingBitDepth},
                                                  std::tuple{std::string("attribute"), attributeFFmpeg, p_->attributeEncodingBitDepth}}) {
        if (isFFmpeg && bitDepth != 8) {
            replaceValue(map + "EncodingBitDepth", "8", "instead of the preset value: the FFmpeg encoders code the maps at 8 bits.");
        }
    }
    if (geometryFFmpeg && p_->geometryEncodingIsLossless) {
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>(
            "API", "The preset codes the geometry video losslessly: give the lossless option in 'geometryFFmpeg'.\n");
    }
    if (attributeFFmpeg && p_->attributeEncodingIsLossless) {
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>(
            "API", "The preset codes the attribute video losslessly: give the lossless option in 'attributeFFmpeg'.\n");
    }

    // The occupancy-masked coding is a Kvazaar feature.
    for (const auto& [map, isFFmpeg, masked, bypass] :
         {std::tuple{std::string("geometry"), geometryFFmpeg, p_->geometryMaskEncoding, p_->geometryBypassBgFill},
          std::tuple{std::string("attribute"), attributeFFmpeg, p_->attributeMaskEncoding, p_->attributeBypassBgFill}}) {
        if (!isFFmpeg) {
            continue;
        }
        const std::string reason = "the " + map + " video is coded with FFmpeg, and the occupancy-masked coding is a Kvazaar feature.";
        refuse(map + "MaskEncoding", reason);
        if (masked) {
            replaceValue(map + "MaskEncoding", "false", "instead of the preset value: " + reason);
        }
        if (bypass) {
            adaptPresetValue(map + "BypassBgFill", "false",
                             "instead of the preset value: an FFmpeg encoder codes the unoccupied blocks of the " + map +
                                 " maps, which the background filling makes cheap.");
        }
    }
    if (geometryFFmpeg && attributeFFmpeg) {
        const std::string reason = "neither the geometry nor the attribute video is coded with Kvazaar, the only 2D encoder that uses it.";
        refuse("maskedResidual", reason);
        if (p_->maskedResidual != "pocs") {
            replaceValue("maskedResidual", "pocs", "(its default value) instead of the preset value: no video is masked.");
        }
    }
    if (p_->occupancyEncoderName == "FFmpeg" && geometryFFmpeg && attributeFFmpeg) {
        const std::string reason = "no video is coded with Kvazaar, the only 2D encoder that uses it.";
        refuse("sizeGOP2DEncoding", reason);
        refuse("encoderInfoSEI", reason);
    }
}

void parseUvgvpccParameters() {
    // Special parameters need to be handle first
    setLogParameters();
    setInputGeoPrecision();
    setMode();
    setPreset();
    setRate();

    // Now that the preset is applied, all other parameters set by the application can overwrite the preset values.
    for (const auto& paramPair : apiInputParameters) {
        if (paramPair.first == "presetName" || paramPair.first == "geoBitDepthInput" || paramPair.first == "rate" ||
            paramPair.first == "logLevel" || paramPair.first == "errorsAreFatal" || paramPair.first == "mode") {
            // Those parameters have been handled at the top of this function
            continue;
        }
        setParameterValue(paramPair.first, paramPair.second, false);
    }
    verifyRateConflicts();
    adaptToFFmpegEncoders();

    // Kvazaar masks only 4:2:0 and 4:0:0 videos.
    if (p_->attributeEncodingFormat == "RGB444" && p_->attributeMaskEncoding) {
        if (apiInputParameters.find("attributeMaskEncoding") != apiInputParameters.end()) {
            throw std::invalid_argument("The parameter 'attributeMaskEncoding' is set while 'attributeEncodingFormat' is RGB444: Kvazaar "
                                        "masks only 4:2:0 and 4:0:0 videos.");
        }
        setParameterValue("attributeMaskEncoding", "false", true);
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>(
            "API", "The parameter 'attributeMaskEncoding' is set to false instead of the preset value: Kvazaar masks only 4:2:0 and 4:0:0 "
                   "videos, and the attribute video is RGB 4:4:4.\n");
        if (p_->attributeBypassBgFill && apiInputParameters.find("attributeBypassBgFill") == apiInputParameters.end()) {
            setParameterValue("attributeBypassBgFill", "false", true);
            uvgutils::Logger::log<uvgutils::LogLevel::INFO>(
                "API", "The parameter 'attributeBypassBgFill' is set to false instead of the preset value: the attribute video is not "
                       "masked, its unoccupied blocks are coded, which the background filling makes cheap.\n");
        }
    }

    // The background of a video coded without the occupancy mask costs bits: identical in both layers, it is cheaper.
    if (p_->doubleLayer && !p_->groupDilation && apiInputParameters.find("groupDilation") == apiInputParameters.end() &&
        (!geometryVideoMasked() || !attributeVideoMasked())) {
        setParameterValue("groupDilation", "true", true);
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>(
            "API", "The parameter 'groupDilation' is set to true: the geometry or the attribute video is coded without the occupancy "
                   "mask, and the group dilation makes its background identical in both layers.\n");
    }

    if (p_->nbThreads == 0) {
        const std::string detectedThreadNumber = std::to_string(std::thread::hardware_concurrency());
        uvgutils::Logger::log<uvgutils::LogLevel::INFO>(
            "API", "'nbThreads' is set to 0. The number of threads used by uvgVPCCenc is then the detected number of threads: " +
                       detectedThreadNumber + "\n");
        setParameterValue("nbThreads", detectedThreadNumber, false);
    }
    // The point cloud jobs and the three 2D encoders of the GOFs in flight run at the same time: they share the 'nbThreads' budget.
    const std::string pcPartThreadNumber = std::to_string(std::max(size_t(1), p_->nbThreads / 2));
    const std::string mapEncodingThreadNumber = std::to_string(std::max(size_t(1), (p_->nbThreads + 2) / 3));
    if (p_->nbThreadPCPart == 0) {
        uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>("API",
                                                        "'nbThreadPCPart' is set to 0. The number of thread used for the Point Cloud "
                                                        "part of uvgVPCC is then half of 'nbThreads': " +
                                                            pcPartThreadNumber + "\n");
        setParameterValue("nbThreadPCPart", pcPartThreadNumber, false);
    }
    if (p_->maxConcurrentFrames == 0) {
        const std::string maxConcurrentFrames = std::to_string(std::max(p_->nbThreads, p_->sizeGOF));
        uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>("API",
                                                        "'maxConcurrentFrames' is set to 0 (default value). The maximum number of frames processed in "
                                                        "parallel by uvgVPCCenc corresponds to the maximum value between 'nbThreads' (" +
                                                            std::to_string(p_->nbThreads) + ") and the GOF size (" + std::to_string(p_->sizeGOF) +
                                                            ") : " + maxConcurrentFrames + ".\n");
        setParameterValue("maxConcurrentFrames", maxConcurrentFrames, false);
    }
    if (p_->occupancyEncodingNbThread == 0) {
        uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>("API",
                                                         "'occupancyEncodingNbThread' is set to 0. The number of thread used for the "
                                                         "occupancy video 2D encoding is then a third of 'nbThreads' (rounded up): " +
                                                             mapEncodingThreadNumber + "\n");
        setParameterValue("occupancyEncodingNbThread", mapEncodingThreadNumber, false);
    }
    if (p_->geometryEncodingNbThread == 0) {
        uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>("API",
                                                         "'geometryEncodingNbThread' is set to 0. The number of thread used for the "
                                                         "geometry video 2D encoding is then a third of 'nbThreads' (rounded up): " +
                                                             mapEncodingThreadNumber + "\n");
        setParameterValue("geometryEncodingNbThread", mapEncodingThreadNumber, false);
    }
    if (p_->attributeEncodingNbThread == 0) {
        uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>("API",
                                                         "'attributeEncodingNbThread' is set to 0. The number of thread used for the "
                                                         "attribute video 2D encoding is then a third of 'nbThreads' (rounded up): " +
                                                             mapEncodingThreadNumber + "\n");
        setParameterValue("attributeEncodingNbThread", mapEncodingThreadNumber, false);
    }

    if (usesIntermediateFilesDir() && p_->intermediateFilesDirTimeStamp) {
        uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>(
            "API", "'intermediateFilesDirTimeStamp' is true, so a time stamp is added to the 'intermediateFilesDir' path.\n");

        std::time_t now = std::time(nullptr);
        std::tm* localTime = std::localtime(&now);

        std::ostringstream oss;
        oss << std::setfill('0') << std::setw(2) << (localTime->tm_year % 100) << std::setw(2) << (localTime->tm_mon + 1) << std::setw(2)
            << localTime->tm_mday << std::setw(2) << localTime->tm_hour << std::setw(2) << localTime->tm_min << std::setw(2)
            << localTime->tm_sec;

        std::string dir = p_->intermediateFilesDir;
        if (!dir.empty() && dir.back() == '/') {
            dir.pop_back();  // Remove trailing slash
        }

        setParameterValue("intermediateFilesDir", dir + oss.str(), false);
    }    

    if (p_->attributeBgFill == AttributeBgFill::BBPE) {
        const size_t gqp = p_->geometryEncodingQp;
        const size_t aqp = p_->attributeEncodingQp;
        const size_t oqp = p_->occupancyMapDSResolution;
        if (p_->blockSizeBBPE == 0 && (p_->geometryEncoderName == "FFmpeg" || p_->attributeEncoderName == "FFmpeg")) {
            setParameterValue("blockSizeBBPE", "8", false);
            uvgutils::Logger::log<uvgutils::LogLevel::INFO>(
                "API", "'blockSizeBBPE' is 0 (default value), which chooses it from the rate, but a QP is set in an FFmpeg command line: "
                       "'blockSizeBBPE' is set to 8. Set it to the value of the CTC rate the QPs follow (see the README).\n");
        } else if (p_->blockSizeBBPE == 0) {
             uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>(
                    "API", "'attributeBgFill' is set to 'bbpe' and 'blockSizeBBPE' is set to 0 (default value). The 'blockSizeBBPE' therefore depends on the selected rate.\n");
            if (gqp == 32 && aqp == 42 && oqp == 4) {setParameterValue("blockSizeBBPE", "16", false);}
            else if (gqp == 28 && aqp == 37 && oqp == 4) {setParameterValue("blockSizeBBPE", "16", false);}
            else if (gqp == 24 && aqp == 32 && oqp == 4) {setParameterValue("blockSizeBBPE", "8", false);}
            else if (gqp == 20 && aqp == 27 && oqp == 4) {setParameterValue("blockSizeBBPE", "8", false);}
            else if (gqp == 16 && aqp == 22 && oqp == 2) {setParameterValue("blockSizeBBPE", "8", false);}
            else {
                setParameterValue("blockSizeBBPE", "8", false);
                uvgutils::Logger::log<uvgutils::LogLevel::WARNING>(
                    "API", "'attributeBgFill' is set to 'bbpe' and 'blockSizeBBPE' is set to 0 (default value). The 'blockSizeBBPE' therefore depends on the selected rate. However, the selected rate is not one of the 5 rates from the CTC for V-PCC (R1--R5). 'blockSizeBBPE' is therefore set to 8. Here are the chosen qps which do not match one of the five V-PCC rate: [" + std::to_string(gqp) + "," + std::to_string(aqp) + "," + std::to_string(oqp) + "]\n");
            }
        }
    }
}

static void initializeContext() {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("API", "Initialize context.\n");
    uvgutils::JobManager::initThreadQueue(p_->nbThreadPCPart);
    if (p_->timerLog) {
        uvgutils::JobManager::threadQueue->enableJobTimeline();
    }
    g_threadHandler.gofId = 0;
}

}  // anonymous namespace

const Parameters* p_ = &param;

/// @brief Create the context of the uvgVPCCenc encoder. Parse the input parameters and verify if the given configuration is valid. Initialize
/// static parameters and function pointers.
void API::initializeEncoder() {
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("API", "Initialize the encoder.\n");
    if (encoderState != EncoderState::Created) {
        throw std::logic_error(
            "The API function 'initializeEncoder' can only be called once. Encoding a second sequence in the same process is not supported.");
    }
    uvgvpcc_enc::initializeParameterMap(param);
    parseUvgvpccParameters();
    if (errorInAPI && p_->errorsAreFatal)
        throw std::runtime_error(
            "An error occurred while handling application input parameters. If you want to not stop the execution of the program when an "
            "error is detected, set the parameter 'errorsAreFatal' to 'False'.");
    verifyConfig();
    initializeStaticParameters();
    initializeStaticFunctionPointers();
    initializeContext();
    if (usesIntermediateFilesDir()) {
        if (!p_->intermediateFilesDirTimeStamp) {
            FileExport::cleanIntermediateFiles();
        }
        std::filesystem::create_directories(p_->intermediateFilesDir);
    }

    encoderState = EncoderState::Initialized;
}

/// @brief The only way to modify the exposed uvgVPCCenc parameters is by calling this function.
/// @param parameterName Name of the parameter. All exposed parameters are listed in the object parameterMap defined in
/// lib/utils/parameters.cpp
/// @param parameterValue The value of the parameter written as a string. Setting a parameter twice is allowed only with the same value.
void API::setParameter(const std::string& parameterName, const std::string& parameterValue) {
    if (encoderState != EncoderState::Created) {
        throw std::logic_error("The API function 'setParameter' can't be called after the API function 'initializeEncoder'.");
    }
    const auto alreadySet = apiInputParameters.find(parameterName);
    if (alreadySet != apiInputParameters.end()) {
        if (alreadySet->second != parameterValue) {
            uvgutils::Logger::log<uvgutils::LogLevel::ERROR>("API", "The parameter '" + parameterName +
                                                                        "' is set twice with different values: '" + alreadySet->second +
                                                                        "' and '" + parameterValue + "'.\n");
            errorInAPI = true;
        }
        return;
    }
    apiInputParameters.emplace(parameterName, parameterValue);
}

/// @brief Entry point of the uvgVPCCenc library. Take as input a uvgFrame. Create all the jobs for processing this frame. This function
/// also handles the GOF processing.
/// @param uvgframe User-supplied point cloud frame (uvgformat::uvgFrame).
/// @param output GOF bitstream
void API::encodeFrame(std::shared_ptr<uvgformat::uvgFrame> uvgframe, v3c_unit_stream* output) {
    const std::lock_guard<std::mutex> lock(apiCallMutex);
    switch (encoderState) {
        case EncoderState::Created:
            throw std::logic_error("The API function 'encodeFrame' can't be called before the API function 'initializeEncoder'.");
        case EncoderState::Flushed:
            throw std::logic_error(
                "The API function 'encodeFrame' can't be called after the API function 'emptyFrameQueue', which ends the sequence.");
        case EncoderState::Stopped:
            throw std::logic_error("The API function 'encodeFrame' can't be called after the API function 'stopEncoder'.");
        case EncoderState::Initialized:
            break;
    }
    static size_t nextFrameId = 0;
    static std::shared_ptr<std::counting_semaphore<UINT16_MAX>> conccurentFrameSem =
        std::make_shared<std::counting_semaphore<UINT16_MAX>>(std::min(p_->maxConcurrentFrames, size_t(UINT16_MAX)));

    if (uvgframe == nullptr) {
        throw std::invalid_argument("encodeFrame: the frame argument is a null pointer (empty std::shared_ptr<uvgformat::uvgFrame>).");
    }
    if (output == nullptr) {
        throw std::invalid_argument("encodeFrame: the output argument is a null pointer (v3c_unit_stream*).");
    }

    uvgutils::JobManager::threadQueue->rethrowJobException();
    // The frames in flight of a failed encoding may never be released, so the wait is regularly interrupted to check for a job exception.
    while (!conccurentFrameSem->try_acquire_for(std::chrono::milliseconds(10))) {
        uvgutils::JobManager::threadQueue->rethrowJobException();
    }

    if (!std::holds_alternative<uvgformat::GeometryRgb>(uvgframe->payload)) {
        conccurentFrameSem->release();
        throw std::invalid_argument("encodeFrame: the frame payload must be GeometryRgb (geometry and RGB attributes).");
    }
    const auto& payload = std::get<uvgformat::GeometryRgb>(uvgframe->payload);
    if (payload.geometry.size() != payload.attribute.size()) {
        conccurentFrameSem->release();
        throw std::invalid_argument("encodeFrame: the frame has " + std::to_string(payload.geometry.size()) + " points but " +
                                    std::to_string(payload.attribute.size()) + " attribute values.");
    }
    if (payload.geometry.empty()) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("API", "Frame " + std::to_string(nextFrameId) + " has no point.\n");
    }

    auto frame = std::make_shared<FrameContext>(nextFrameId++, std::move(uvgframe));
    frame->conccurentFrameSem = conccurentFrameSem;

    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("API", "Encoding frame " + std::to_string(frame->frameId) + "\n");
    std::shared_ptr<uvgutils::Job> initGOFMG = nullptr;
    // The occupancy, geometry and attribute maps of a GOF are encoded by three independent jobs.
    std::array<std::shared_ptr<uvgutils::Job>, 3> encodeGOFJobs;

    if (frame->frameId % p_->sizeGOF == 0) {
        // The current frame is the first of its GOF. Create all GOF related jobs.
        g_threadHandler.currentGOF = std::make_shared<GOF>(g_threadHandler.gofId++);
        g_threadHandler.currentGOF->nbFrames = 0;
        g_threadHandler.currentGOF->mapHeightGOF = p_->minimumMapHeight;
        g_threadHandler.currentGOF->mapHeightDSGOF = p_->minimumMapHeight / p_->occupancyMapDSResolution;
        std::shared_ptr<uvgutils::Job> ppJob = nullptr;
        if (p_->interPatchPacking) {
            ppJob = JOBG(g_threadHandler.currentGOF->gofId, 3, PatchPacking::gofPatchPacking, g_threadHandler.currentGOF);
        }
        initGOFMG = JOBG(g_threadHandler.currentGOF->gofId, 3, MapGeneration::initGOFMapGeneration, g_threadHandler.currentGOF);
        encodeGOFJobs = {JOBG(g_threadHandler.currentGOF->gofId, 5, MapEncoding::encodeGOFOccupancyMaps, g_threadHandler.currentGOF),
                         JOBG(g_threadHandler.currentGOF->gofId, 5, MapEncoding::encodeGOFGeometryMaps, g_threadHandler.currentGOF),
                         JOBG(g_threadHandler.currentGOF->gofId, 5, MapEncoding::encodeGOFAttributeMaps, g_threadHandler.currentGOF)};
        auto bsJob = JOBG(g_threadHandler.currentGOF->gofId, 5, BitstreamGeneration::createV3CGOFBitstream, g_threadHandler.currentGOF, output);

        if (p_->interPatchPacking) {
            initGOFMG->addDependency(ppJob);
        }
        for (const auto& encodeJob : encodeGOFJobs) {
            encodeJob->addDependency(initGOFMG);
            bsJob->addDependency(encodeJob);
        }
        if (g_threadHandler.currentGOF->gofId > 0) {
            bsJob->addDependency(
                uvgutils::JobManager::getJob(g_threadHandler.currentGOF->gofId - 1, TO_STRING(BitstreamGeneration::createV3CGOFBitstream)));
        }
    } else {
        initGOFMG = uvgutils::JobManager::getJob(g_threadHandler.currentGOF->gofId, TO_STRING(MapGeneration::initGOFMapGeneration));
        const size_t gofId = g_threadHandler.currentGOF->gofId;
        encodeGOFJobs = {uvgutils::JobManager::getJob(gofId, TO_STRING(MapEncoding::encodeGOFOccupancyMaps)),
                         uvgutils::JobManager::getJob(gofId, TO_STRING(MapEncoding::encodeGOFGeometryMaps)),
                         uvgutils::JobManager::getJob(gofId, TO_STRING(MapEncoding::encodeGOFAttributeMaps))};
    }

    // Previous frame of the GOF, read here by the main thread: the frame list of the GOF grows while the jobs run.
    const std::shared_ptr<FrameContext> previousFrameInGOF =
        g_threadHandler.currentGOF->frames.empty() ? nullptr : g_threadHandler.currentGOF->frames.back();
    g_threadHandler.currentGOF->frames.push_back(frame);
    g_threadHandler.currentGOF->nbFrames++;
    frame->gof = g_threadHandler.currentGOF;
    frame->gofId = g_threadHandler.currentGOF->gofId;
    g_threadHandler.currentGOF->setFrameMemoryPtrs(frame);

    auto patchGen = JOBF(g_threadHandler.currentGOF->gofId, frame->frameId, 0, PatchGeneration::generateFramePatches, frame);

    if (p_->interPatchPacking) {
        uvgutils::JobManager::getJob(g_threadHandler.currentGOF->gofId, TO_STRING(PatchPacking::gofPatchPacking))->addDependency(patchGen);
    } else if (p_->constrainedPatchPacking) {
        // Each frame is packed after the previous frame of its GOF, whose patch positions it reuses (causal, as TMC2 constrainedPack).
        auto patchPack = JOBF(g_threadHandler.currentGOF->gofId, frame->frameId, 1, PatchPacking::frameConstrainedPatchPacking, frame,
                              previousFrameInGOF);
        patchPack->addDependency(patchGen);
        if (previousFrameInGOF != nullptr) {
            patchPack->addDependency(g_threadHandler.previousFramePackingJob);
        }
        g_threadHandler.previousFramePackingJob = patchPack;
        initGOFMG->addDependency(patchPack);
    } else {
        auto patchPack = JOBF(g_threadHandler.currentGOF->gofId, frame->frameId, 1, PatchPacking::frameIntraPatchPacking, frame);

        patchPack->addDependency(patchGen);
        initGOFMG->addDependency(patchPack);
    }

    auto mapGen = JOBF(g_threadHandler.currentGOF->gofId, frame->frameId, 4, MapGeneration::generateFrameMaps, frame);

    mapGen->addDependency(initGOFMG);
    for (const auto& encodeJob : encodeGOFJobs) {
        encodeJob->addDependency(mapGen);
    }

    uvgutils::JobManager::submitCurrentFrameJobs();
    if (g_threadHandler.currentGOF->nbFrames == p_->sizeGOF) {
        uvgutils::JobManager::submitCurrentGOFJobs();
    }
}

/// @brief This function is called when all frames to be processed have been sent to the encoder. Wait for all remaining jobs to be executed,
/// then release the last GOF.
void API::emptyFrameQueue() {
    const std::lock_guard<std::mutex> lock(apiCallMutex);
    if (encoderState == EncoderState::Created || encoderState == EncoderState::Stopped) {
        throw std::logic_error("The API function 'emptyFrameQueue' can only be called between 'initializeEncoder' and 'stopEncoder'.");
    }
    encoderState = EncoderState::Flushed;
    if (g_threadHandler.currentGOF != nullptr) {
        if (g_threadHandler.currentGOF->nbFrames < p_->sizeGOF) {
            uvgutils::JobManager::submitCurrentGOFJobs();
        }
        uvgutils::JobManager::threadQueue->waitForJob(
            uvgutils::JobManager::getJob(g_threadHandler.currentGOF->gofId, TO_STRING(BitstreamGeneration::createV3CGOFBitstream)));
        g_threadHandler.currentGOF.reset();
    }
    uvgutils::JobManager::threadQueue->rethrowJobException();
    if (p_->timerLog) {
        FileExport::exportJobTimeline(uvgutils::JobManager::threadQueue->takeJobTimeline());
    }

    
}

/// @brief Insure a proper end of the encoder execution.
/// Calling it before 'initializeEncoder' or a second time does nothing.
void API::stopEncoder() {
    if (encoderState == EncoderState::Initialized || encoderState == EncoderState::Flushed) {
        uvgutils::JobManager::threadQueue->stop();
    }
    if (encoderState != EncoderState::Created) {
        encoderState = EncoderState::Stopped;
    }
}
}  // namespace uvgvpcc_enc
