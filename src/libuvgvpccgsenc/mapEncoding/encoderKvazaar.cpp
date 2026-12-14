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

/// \file Interface between uvgVPCCgsenc and Kvazaar implementing the Abstract2DMapEncoder interface.

#include "encoderKvazaar.hpp"

#include <kvazaar.h>

#include <algorithm>
#include <chrono>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include "catchLibLog.hpp"
#include "utils/gsMapPacking.hpp"
#include "utils/parameters.hpp"
#include "utils/types.hpp"

void uvgvpccgs_enc::EncoderKvazaar::initializeLogCallback() {
    kvazaar_log_callback = static_cast<lib_log_callback>(gs_kvazaar_lib_log_callback);
}

using namespace uvgvpccgs_enc;

namespace {

// Sets one Kvazaar option; an unknown option or an invalid value is an error instead of being silently ignored.
void setKvazaarOption(kvz_api* api, kvz_config* config, const char* name, const std::string& value) {
    if (api->config_parse(config, name, value.c_str()) == 0) {
        throw std::runtime_error(std::string("EncoderKvazaar: Kvazaar refused the option '") + name + "=" + value + "'.");
    }
}

void setKvazaarConfig(kvz_api* api, kvz_config* config, size_t width, size_t height,
                      size_t qp, const std::string& preset, size_t nbThread, bool lossless, bool singleFrame) {
    setKvazaarOption(api, config, "enable-logging", "1");  // TODO(lf): what about performance? Depends on log level.
    setKvazaarOption(api, config, "psnr", "0");
    setKvazaarOption(api, config, "hash", "none");
    setKvazaarOption(api, config, "width", std::to_string(width));
    setKvazaarOption(api, config, "height", std::to_string(height));
    if (!p_->encoderInfoSEI) {
        setKvazaarOption(api, config, "info", "none");
    }
    setKvazaarOption(api, config, "input-bitdepth", std::to_string(p_->encoder2Dbitdepth));
    setKvazaarOption(api, config, "threads", std::to_string(nbThread));
    setKvazaarOption(api, config, "preset", preset);
    setKvazaarOption(api, config, "qp", std::to_string(qp));
    setKvazaarOption(api, config, "deblock", "0");
    if (lossless) {
        setKvazaarOption(api, config, "lossless", "1");
    }
    if (p_->maskEncoding) {
        setKvazaarOption(api, config, "mask-residual", p_->maskedResidual);  // needs the Kvazaar version with the mask patch
    }
    // Only YUV420 is currently supported for GS maps.
    setKvazaarOption(api, config, "input-format", "P420");
    // A single-frame video is coded all-intra in either mode, as TMC2 GS codes its maps: with the RA settings, Kvazaar would still apply
    // the GOP structure to its only (intra) frame, and is slower.
    if (p_->mapEncodingMode == "AI" || singleFrame) {
        setKvazaarOption(api, config, "period", "1");
        setKvazaarOption(api, config, "gop", "0");
    } else if (p_->mapEncodingMode == "RA") {
        setKvazaarOption(api, config, "period", std::to_string(p_->intraFramePeriod));
        setKvazaarOption(api, config, "gop", std::to_string(p_->sizeGOP2DEncoding));
    } else {
        throw std::runtime_error("EncoderKvazaar: Unknown map encoding mode: '" + p_->mapEncodingMode +
                                 "'. Only AI and RA are currently available.");
    }
}

// maskList: one validity map per frame of mapList (FrameContext::validSlot), or nothing to encode without a mask.
void encodeVideoKvazaar(const std::vector<std::span<uint16_t>>& mapList, const std::vector<const std::vector<uint8_t>*>& maskList,
                        kvz_api* api, kvz_config* config, const size_t width, const size_t height, std::vector<uint8_t>& bitstream,
                        const std::string& encoderName) {
    // TODO(lf): bitstream.reserve(...)
    // encoder_open (re)initialises Kvazaar's global SIMD strategy table; the map streams can be encoded concurrently
    // (mapEncodingStrategy.cpp), so two opens must not run at the same time. An open while another encoder runs stores
    // the same function pointers again (same CPU flags and bit depth).
    static std::mutex openMutex;
    kvz_encoder* cpu_enc = nullptr;
    {
        const std::lock_guard<std::mutex> lock(openMutex);
        cpu_enc = api->encoder_open(config);
    }
    if (cpu_enc == nullptr) {
        throw std::runtime_error(encoderName + ": Failed to open Kvazaar encoder.");
    }

    kvz_data_chunk* chunks_out = nullptr;
    kvz_picture* pic = nullptr;
    uint32_t len_out = 0;
    size_t frameCountIn = 0;
    size_t frameCountOut = 0;
    // GSmaps store only the Y plane; U and V are always zero (unused in map generation).
    const size_t chromaSize = (width * height) >> 2;
    std::vector<uint16_t> zeroChroma(chromaSize, 0);
    while (frameCountOut < mapList.size()) {
        pic = nullptr;
        if (frameCountIn < mapList.size()) {
            pic = api->picture_alloc(static_cast<int32_t>(width), static_cast<int32_t>(height));
            if (pic == nullptr) {
                throw std::runtime_error(encoderName + ": Failed to allocate Kvazaar picture.");
            }

            std::span<uint16_t> map = mapList[frameCountIn];
            pic->y = map.data();
            pic->u = zeroChroma.data();
            pic->v = zeroChroma.data();
            if (!maskList.empty()) {
                // picture_alloc allocates the mask (all pixels valid) with the stride of the luma plane.
                if (pic->data_mask == nullptr) {
                    throw std::runtime_error(encoderName + ": This Kvazaar version does not allocate kvz_picture::data_mask.");
                }
                const std::vector<uint8_t>& mask = *maskList[frameCountIn];
                const auto stride = static_cast<size_t>(pic->stride);
                for (size_t y = 0; y < height; ++y) {
                    std::copy_n(&mask[y * width], width, &pic->data_mask[y * stride]);
                }
            }
            ++frameCountIn;
        }
        api->encoder_encode(cpu_enc, pic, &chunks_out, &len_out, nullptr, nullptr, nullptr);  // kvazaar gateway
        api->picture_free(pic);                                                               // Does nothing if pic == nullptr

        if (chunks_out == nullptr) {
            continue;
        }
        for (kvz_data_chunk* chunk = chunks_out; chunk != nullptr; chunk = chunk->next) {
            bitstream.insert(bitstream.end(), &chunk->data[0], &chunk->data[chunk->len]);
        }
        api->chunk_free(chunks_out);  // Sets chunks_out = nullptr internally
        ++frameCountOut;
    }
    api->encoder_close(cpu_enc);
}

}  // anonymous namespace

std::vector<const std::vector<uint8_t>*> uvgvpccgs_enc::EncoderKvazaar::slotMasks(const std::shared_ptr<GOF>& gof, size_t slot) {
    std::vector<const std::vector<uint8_t>*> masks;
    if (!p_->maskEncoding) {
        return masks;
    }
    masks.reserve(gof->frames.size());
    for (const std::shared_ptr<FrameContext>& frame : gof->frames) {
        masks.push_back(&frame->validSlot[slot]);
    }
    return masks;
}

void uvgvpccgs_enc::EncoderKvazaar::encode(const std::vector<std::span<uint16_t>>& frames,
                                            const std::vector<const std::vector<uint8_t>*>& masks,
                                            size_t width, size_t height, size_t mapIndex,
                                            std::vector<uint8_t>& bitstream) {
    const std::string encoderName = "Kvazaar map(" + std::to_string(mapIndex) + ") encoder";

    // Index 0 is geometry; indices 1-19 are attributes.
    size_t qp = mapIndex == 0 ? p_->geometryEncodingQp : p_->attributeEncodingQp;
    if (mapIndex != 0 && p_->attributeShEncodingQp >= 0 && isShSlot(mapIndex)) {
        qp = static_cast<size_t>(p_->attributeShEncodingQp);
    }
    const std::string& preset = mapIndex == 0 ? p_->geometryEncodingPreset  : p_->attributeEncodingPreset;
    const size_t nbThread   = mapIndex == 0 ? p_->geometryEncodingNbThread  : p_->attributeEncodingNbThread;
    const bool lossless   = mapIndex == 0 ? p_->geometryEncodingIsLossless : p_->attributeEncodingIsLossless;

    kvz_api* api = const_cast<kvz_api*>(kvz_api_get(static_cast<int>(p_->encoder2Dbitdepth)));  // NOLINT(cppcoreguidelines-pro-type-const-cast)
    kvz_config* config = api->config_alloc();

    if (config == nullptr) {
        throw std::runtime_error(encoderName + ": Failed to allocate Kvazaar config.");
    }
    if (api->config_init(config) == 0) {
        throw std::runtime_error(encoderName + ": Failed to initialize Kvazaar config.");
    }

    setKvazaarConfig(api, config, width, height, qp, preset, nbThread, lossless, frames.size() == 1);
    const auto t0 = std::chrono::steady_clock::now();
    encodeVideoKvazaar(frames, masks, api, config, width, height, bitstream, encoderName);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    // One line per coded map: picture size, bytes and Kvazaar wall time (timing runs).
    uvgutils::Logger::log<uvgutils::LogLevel::INFO>("MAP ENCODING", "map(" + std::to_string(mapIndex) + ") " + std::to_string(width) + "x" +
                                                    std::to_string(height) + " bytes=" + std::to_string(bitstream.size()) +
                                                    " kvazaar_ms=" + std::to_string(ms) + "\n");
    api->config_destroy(config);
}

void uvgvpccgs_enc::EncoderKvazaar::encodeGOFMaps(const std::shared_ptr<uvgvpccgs_enc::GOF>& gof, size_t index) {
    std::vector<std::span<uint16_t>> frames;
    frames.reserve(gof->nbFrames);
    for (const std::shared_ptr<FrameContext>& frame : gof->frames) {
        frames.push_back(frame->GSmaps[index]);
    }
    encode(frames, slotMasks(gof, index), p_->mapWidth, gof->mapHeightGOF, index, gof->bitstreamMaps[index]);
}
