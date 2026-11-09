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

/// \file Interface between uvgVPCCenc and the 2D encoder Kvazaar that implement the 'abstract2DMapEncoder'.

#include "encoderKvazaar.hpp"

#include <kvazaar.h>

#include <cassert>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "abstract2DMapEncoder.hpp"
#include "catchLibLog.hpp"
#include "utils/fileExport.hpp"
#include "utils/parameters.hpp"
#include "utils/types.hpp"

using namespace uvgvpcc_enc;

void EncoderKvazaar::initializeLogCallback() { kvazaar_log_callback = static_cast<lib_log_callback>(kvazaar_lib_log_callback); }

namespace {

void setMapList(const std::shared_ptr<uvgvpcc_enc::GOF>& gof, std::vector<std::reference_wrapper<std::vector<uint8_t>>>& mapList,
                const ENCODER_TYPE& encoderType) {
    mapList.reserve(gof->nbFrames);
    if (encoderType == OCCUPANCY) {
        for (const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame : gof->frames) {
            mapList.emplace_back(*frame->occupancyMapDS);
        }
        // bitstream = &gof->bitstreamOccupancy;

    } else if (encoderType == GEOMETRY) {
        for (const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame : gof->frames) {
            mapList.emplace_back(*frame->geometryMapL1);
            if (p_->doubleLayer) {
                mapList.emplace_back(*frame->geometryMapL2);
            }
        }
        // bitstream = &gof->bitstreamGeometry;

    } else if (encoderType == ATTRIBUTE) {
        for (const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame : gof->frames) {
            mapList.emplace_back(*frame->attributeMapL1);
            if (p_->doubleLayer) {
                mapList.emplace_back(*frame->attributeMapL2);
            }
        }
        // bitstream = &gof->bitstreamAttribute;
    } else {
        assert(false);
    }
}

void setBitstream(const std::shared_ptr<uvgvpcc_enc::GOF>& gof, std::vector<uint8_t>& bitstream, const ENCODER_TYPE& encoderType) {
    switch (encoderType) {
        case OCCUPANCY:
            bitstream = gof->bitstreamOccupancy;
            break;
        case GEOMETRY:
            bitstream = gof->bitstreamGeometry;
            break;
        case ATTRIBUTE:
            bitstream = gof->bitstreamAttribute;
            break;
        default:
            assert(false);
    }
}

std::vector<uint8_t>& getBitstream(const std::shared_ptr<uvgvpcc_enc::GOF>& gof, const ENCODER_TYPE& encoderType) {
    switch (encoderType) {
        case OCCUPANCY:
            return gof->bitstreamOccupancy;
            break;
        case GEOMETRY:
            return gof->bitstreamGeometry;
            break;
        case ATTRIBUTE:
            return gof->bitstreamAttribute;
            break;
        default:
            assert(false);
            static std::vector<uint8_t> dummy;
            return dummy;
    }
}

// Kvazaar config_parse returns 0 for an unknown option or an invalid value. The options and their values are set by uvgVPCCenc from
// parameters already validated by verifyConfig, so a failure is a programming error.
void setKvazaarOption(kvz_api* api, kvz_config* config, const char* name, const std::string& value) {
    [[maybe_unused]] const int parsed = api->config_parse(config, name, value.c_str());
    assert(parsed != 0 && "Kvazaar config_parse failed: unknown option or invalid value.");
}

void setKvazaarConfig(kvz_api* api, kvz_config* config, const size_t& width, const size_t& height, const ENCODER_TYPE& encoderType) {
    // Kvazaar bug: config_parse is not thread-safe. In src/cfg.c, parse_pu_depth_list() and parse_array() split their argument with strtok(),
    // whose position is shared by all the threads of the process. When several encoders parse their configuration at the same time (the three
    // map encoders of a GOF run in parallel), the PU depth ranges set by the preset can be corrupted, e.g. pu_depth_intra.min = {2, 7, ...}.
    // No prediction is then searched at depth 3, and search_cu() splits the CU forever until a stack overflow (segfault).
    // Fixed upstream by Kvazaar commit d7d2818 (strtok_r), which is not in the pinned commit. Remove this mutex once the pinned commit has it.
    static std::mutex configMutex;
    const std::lock_guard<std::mutex> lock(configMutex);
    // Basic config
    setKvazaarOption(api, config, "enable-logging", "1");  // TODO(lf) what about performance ? It should depends on the log level
    setKvazaarOption(api, config, "psnr", "0");
    setKvazaarOption(api, config, "hash", "none");
    setKvazaarOption(api, config, "width", std::to_string(width));
    setKvazaarOption(api, config, "height", std::to_string(height));
    if(!p_->encoderInfoSEI) {
        setKvazaarOption(api, config, "info", "none");
    }

    // Map-specific settings
    switch (encoderType) {
        case OCCUPANCY:
            setKvazaarOption(api, config, "threads", std::to_string(p_->occupancyEncodingNbThread));
            setKvazaarOption(api, config, "preset", p_->occupancyEncodingPreset);
            if (p_->occupancyEncodingIsLossless) {
                setKvazaarOption(api, config, "lossless", "1");
            } else {
                throw std::runtime_error("Kvazaar encoder : uvgVPCCenc currently supports only lossless encoding for the occupancy map.\n");
            }

            if (p_->occupancyEncodingFormat == "YUV420") {
                setKvazaarOption(api, config, "input-format", "P420");
            } else {
                throw std::runtime_error(
                    "Kvazaar encoder : uvgVPCCenc currently supports only YUV420 encoding for the occupancy map. The given faulty format is: "
                    "'" +
                    p_->occupancyEncodingFormat + "'.\n");
            }

            if (p_->occupancyEncodingMode == "AI") {
                setKvazaarOption(api, config, "period", "1");
                setKvazaarOption(api, config, "gop", "0");
            } else if (p_->occupancyEncodingMode == "RA") {
                setKvazaarOption(api, config, "period", std::to_string(p_->intraFramePeriod));
                setKvazaarOption(api, config, "gop", std::to_string(p_->sizeGOP2DEncoding));
            } else {
                throw std::runtime_error("EncoderKvazaar: This occupancy map encoding mode is unknown : " + p_->occupancyEncodingMode +
                                         ". Only AI and RA are currently available.");
            }
            break;

        case GEOMETRY:
            setKvazaarOption(api, config, "threads", std::to_string(p_->geometryEncodingNbThread));
            setKvazaarOption(api, config, "preset", p_->geometryEncodingPreset);
            setKvazaarOption(api, config, "qp", std::to_string(p_->geometryEncodingQp));
            if (p_->geometryEncodingIsLossless) {
                setKvazaarOption(api, config, "lossless", "1");
            }
            if (p_->geometryEncodingFormat == "YUV420") {
                setKvazaarOption(api, config, "input-format", "P420");
            } else {
                throw std::runtime_error(
                    "Kvazaar encoder : uvgVPCCenc currently supports only YUV420 encoding for the geometry map. The given faulty format is: "
                    "'" +
                    p_->geometryEncodingFormat + "'.\n");
            }
            if (p_->geometryEncodingMode == "AI") {
                if (p_->doubleLayer) {
                    setKvazaarOption(api, config, "period", "2");
                } else {
                    setKvazaarOption(api, config, "period", "1");
                }
                setKvazaarOption(api, config, "gop", "0");
            } else if (p_->geometryEncodingMode == "RA") {
                setKvazaarOption(api, config, "period", std::to_string(p_->intraFramePeriod));
                setKvazaarOption(api, config, "gop", std::to_string(p_->sizeGOP2DEncoding));
            } else {
                throw std::runtime_error("EncoderKvazaar: This geometry map encoding mode is unknown : " + p_->geometryEncodingMode +
                                         ". Only AI and RA are currently available.");
            }

            // lf : advice from Joose (lossless relevant if at least rd 2) //TODO(lf) test it for occupancy map
            if (p_->geometryEncodingIsLossless && (
                    p_->geometryEncodingPreset == "ultrafast" ||
                    p_->geometryEncodingPreset == "superfast" ||
                    p_->geometryEncodingPreset == "veryfast" ||
                    p_->geometryEncodingPreset == "faster" ||
                    p_->geometryEncodingPreset == "fast" ||
                    p_->geometryEncodingPreset == "medium" ||
                    p_->geometryEncodingPreset == "slow"
                )) {
                setKvazaarOption(api, config, "rd", "2");
            }

            break;

        case ATTRIBUTE:
            setKvazaarOption(api, config, "threads", std::to_string(p_->attributeEncodingNbThread));
            setKvazaarOption(api, config, "preset", p_->attributeEncodingPreset);
            setKvazaarOption(api, config, "qp", std::to_string(p_->attributeEncodingQp));
            if (p_->attributeEncodingIsLossless) {
                setKvazaarOption(api, config, "lossless", "1");
            }

            if (p_->attributeEncodingFormat == "YUV420") {
                setKvazaarOption(api, config, "input-format", "P420");
            } else {
                throw std::runtime_error(
                    "Kvazaar encoder : uvgVPCCenc supports only YUV420 encoding for the attribute map. The given faulty format is: '" +
                    p_->attributeEncodingFormat + "'.\n");
            }

            if (p_->attributeEncodingMode == "AI") {
                if (p_->doubleLayer) {
                    setKvazaarOption(api, config, "period", "2");
                } else {
                    setKvazaarOption(api, config, "period", "1");
                }
                setKvazaarOption(api, config, "gop", "0");
            } else if (p_->attributeEncodingMode == "RA") {
                setKvazaarOption(api, config, "period", std::to_string(p_->intraFramePeriod));
                setKvazaarOption(api, config, "gop", std::to_string(p_->sizeGOP2DEncoding));
            } else {
                throw std::runtime_error("EncoderKvazaar: This attribute map encoding mode is unknown : " + p_->attributeEncodingMode +
                                         ". Only AI and RA are currently available.");
            }

            // lf : advice from Joose
            if (p_->attributeEncodingPreset == "veryslow") {
                setKvazaarOption(api, config, "rd", "4");
                setKvazaarOption(api, config, "full-intra-search", "1");
                setKvazaarOption(api, config, "intra-chroma-search", "1");
            }
            
            // lf : advice from Joose (lossless relevant if at least rd 2) //TODO(lf) test it for occupancy map
            if (p_->attributeEncodingIsLossless && (
                    p_->attributeEncodingPreset == "ultrafast" ||
                    p_->attributeEncodingPreset == "superfast" ||
                    p_->attributeEncodingPreset == "veryfast" ||
                    p_->attributeEncodingPreset == "faster" ||
                    p_->attributeEncodingPreset == "fast" ||
                    p_->attributeEncodingPreset == "medium" ||
                    p_->attributeEncodingPreset == "slow"
                )) {
                setKvazaarOption(api, config, "rd", "2");
            }

            break;

        default:
            assert(false);
    }
}

void encodeVideoKvazaar(const std::vector<std::reference_wrapper<std::vector<uint8_t>>>& mapList, kvz_api* api, kvz_config* config,
                        const size_t width, const size_t height, std::vector<uint8_t>& bitstream, const std::string& encoderName) {
    // TODO(lf): bitstream.reserve(...)
    kvz_encoder* cpu_enc = api->encoder_open(config);
    if (cpu_enc == nullptr) {
        throw std::runtime_error(encoderName +
                                 ": Failed to open Kvazaar encoder.");  // TODO(lf): suggest to use log level debug to see Kvazaar log
    };

    kvz_data_chunk* chunks_out = nullptr;
    kvz_picture* pic = nullptr;
    uint32_t len_out = 0;
    size_t frameCountIn = 0;
    size_t frameCountOut = 0;
    const size_t sizeMap = width * height;
    while (frameCountOut < mapList.size()) {
        pic = nullptr;
        if (frameCountIn < mapList.size()) {
            pic = api->picture_alloc(static_cast<int32_t>(width), static_cast<int32_t>(height));
            if (pic == nullptr) {
                throw std::runtime_error(encoderName + ": Failed to allocate Kvazaar picture.");
            };

            // All maps are already converted to YUV420 at this moment, even occupancy and geometry maps.
            std::vector<uint8_t>& map = mapList[frameCountIn].get();
            pic->y = pic->data[0] = map.data();
            pic->u = pic->data[1] = &map[sizeMap];
            pic->v = pic->data[2] = &map[sizeMap + (sizeMap >> 2U)];
            ++frameCountIn;
        }
        api->encoder_encode(cpu_enc, pic, &chunks_out, &len_out, nullptr, nullptr, nullptr);  // kvazaar gateway
        api->picture_free(pic);                                                               // Do nothing if pic == nullptr

        if (chunks_out == nullptr) {
            continue;
        }
        for (kvz_data_chunk* chunk = chunks_out; chunk != nullptr; chunk = chunk->next) {
            bitstream.insert(bitstream.end(), &chunk->data[0], &chunk->data[chunk->len]);
        }
        api->chunk_free(chunks_out);  // finaly makes chunks_out = nullptr;
        ++frameCountOut;
    }
    api->encoder_close(cpu_enc);
}

}  // anonymous namespace

void EncoderKvazaar::encodeGOFMaps(const std::shared_ptr<uvgvpcc_enc::GOF>& gof) {
    std::string encoderName;  // For log and debug
    switch (encoderType_) {
        case OCCUPANCY:
            encoderName = "Kvazaar occupancy map encoder";
            break;
        case GEOMETRY:
            encoderName = "Kvazaar geometry map encoder";
            break;
        case ATTRIBUTE:
            encoderName = "Kvazaar attribute map encoder";
            break;
        default:
            assert(false);
    }

    kvz_api* api = const_cast<kvz_api*>(kvz_api_get(8));  // NOLINT(cppcoreguidelines-pro-type-const-cast)
    kvz_config* config = api->config_alloc();

    if (config == nullptr) {
        throw std::runtime_error(encoderName + ": Failed to allocate Kvazaar config.");
    };

    if (api->config_init(config) == 0) {
        throw std::runtime_error(encoderName + ": Failed to initialize Kvazaar config.");
    }

    const size_t width = encoderType_ == OCCUPANCY ? p_->mapWidth / p_->occupancyMapDSResolution : p_->mapWidth;
    const size_t height = encoderType_ == OCCUPANCY ? gof->mapHeightDSGOF : gof->mapHeightGOF;
    setKvazaarConfig(api, config, width, height, encoderType_);

    std::vector<std::reference_wrapper<std::vector<uint8_t>>> mapList;
    setMapList(gof, mapList, encoderType_);

    std::vector<uint8_t>& bitstream = getBitstream(gof, encoderType_);

    encodeVideoKvazaar(mapList, api, config, width, height, bitstream, encoderName);

    api->config_destroy(config);

    if (p_->exportIntermediateFiles) {
        switch (encoderType_) {
            case OCCUPANCY:
                FileExport::exportOccupancyBitstream(gof, bitstream, ".hevc");
                break;
            case GEOMETRY:
                FileExport::exportGeometryBitstream(gof, bitstream, ".hevc");
                break;
            case ATTRIBUTE:
                FileExport::exportAttributeBitstream(gof, bitstream, ".hevc");
                break;
            default:
                assert(false);
        }
    }
}
