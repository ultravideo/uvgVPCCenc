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
#include <cstring>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "abstract2DMapEncoder.hpp"
#include "catchLibLog.hpp"
#include "utils/parameters.hpp"
#include "utils/types.hpp"

using namespace uvgvpcc_enc;

void EncoderKvazaar::initializeLogCallback() { kvazaar_log_callback = static_cast<lib_log_callback>(kvazaar_lib_log_callback); }

namespace {

// The decoder upsamples the downscaled occupancy map and reconstructs a point from every pixel of an occupied block, so exactly the
// pixels covered by occupied blocks matter. Other pixels are marked to be ignored by Kvazaar (0 in kvz_picture::data_mask).
// The first row of each block is expanded, the other rows are copies of it.
void setOccupancyMask(const std::vector<uint8_t>& occupancyMapDS, uint8_t* mask, const size_t width, const size_t height,
                      const size_t stride) {
    const size_t blockSize = p_->occupancyMapDSResolution;
    const size_t widthDS = width / blockSize;
    assert(width % blockSize == 0 && height % blockSize == 0);
    assert(occupancyMapDS.size() >= widthDS * (height / blockSize));

    for (size_t y = 0; y < height; y += blockSize) {
        const uint8_t* rowDS = &occupancyMapDS[(y / blockSize) * widthDS];
        uint8_t* row = &mask[y * stride];
        for (size_t xDS = 0; xDS < widthDS; ++xDS) {
            std::memset(row + xDS * blockSize, rowDS[xDS] != 0U ? 1 : 0, blockSize);
        }
        for (size_t dy = 1; dy < blockSize; ++dy) {
            std::memcpy(row + dy * stride, row, width);
        }
    }
}

// The Kvazaar presets up to "slow" use a mode search complexity ("rd") below 2.
bool isPresetRdBelow2(const std::string& preset) {
    return preset == "ultrafast" || preset == "superfast" || preset == "veryfast" || preset == "faster" || preset == "fast" ||
           preset == "medium" || preset == "slow";
}

// Low-delay GOP: each picture refers to previous pictures only. In double layer, the near and far layers of a frame are consecutive
// pictures; "lp-g2d2t2" makes each near layer refer to the previous near layer and each far layer refer to its own near layer, the far
// layers being non-reference pictures, the reference structure of TMC2 LD (hm/ctc-hm-geometry-ld.cfg and hm/ctc-hm-attribute-ld.cfg:
// GOPSize 2, references -1 and -2). With one picture per frame, "lp-g8d4t1" is a P chain with four QP layers.
// The QPs differ from TMC2 LD. Kvazaar adds the layer of the picture to the QP of every low-delay picture (qp_offset = layer, at least
// 1), and kvz_config_process_lp_gop does not reset the QP model terms (qp_model_offset, qp_model_scale) of the GOP table loaded before
// it, the RA16 table of the Kvazaar defaults: some pictures get a higher QP than their layer gives. In double layer, the near layers end
// with a higher QP than the far layers, the reverse of TMC2, which keeps the geometry at the nominal QP and codes the attribute far
// layers above the near layers. No Kvazaar option sets these offsets. To check: the README of Kvazaar gives +1 to every picture of
// "lp-g8d1t1" ("LP-GOP syntax"), while the Kvazaar command line with "--gop lp-g2d1t1" prints a higher QP for the second picture of
// each GOP, growing with the nominal QP as the QP model term of the second entry of kvz_gop_ra16 (src/gop.h).
std::string lowDelayGOP(const size_t picturesPerFrame) {
    return picturesPerFrame == 2 ? "lp-g2d2t2" : "lp-g8d4t1";
}

// Kvazaar config_parse returns 0 for an unknown option or an invalid value. The options and their values are set by uvgVPCCenc from
// parameters already validated by verifyConfig, so a failure is a programming error.
void setKvazaarOption(kvz_api* api, kvz_config* config, const char* name, const std::string& value) {
    [[maybe_unused]] const int parsed = api->config_parse(config, name, value.c_str());
    assert(parsed != 0 && "Kvazaar config_parse failed: unknown option or invalid value.");
}

// Tried: in AI mode with double layer, coding the attribute far layer frames (inter frames between the intra frames of period 2) 3 QP
// higher than the near layer, as TMC2 does, with qp = attributeEncodingQp + 3 and intra-qp-offset = -3. Not valid: with gop 0, Kvazaar
// applies the intra QP offset to all the frames, so both layers stay at the same QP. Another mechanism (per-frame QP) is needed.
// Tried: coding the occupancy and geometry maps in YUV400 (luma only). The bitrate and the speed barely change, as the constant chroma
// of these maps costs almost nothing. Not kept: ISO/IEC 23090-5 allows the monochrome format only with the HEVC444 codec group, and the
// TMC2 and uvgVPCCdec decoders do not decode 4:0:0 videos.
// The preset is set first: the options after it override its values.
void setKvazaarConfig(kvz_api* api, kvz_config* config, const MapVideo& video, const ENCODER_TYPE& encoderType, const size_t width,
                      const size_t height, const std::string& encoderName) {
    setKvazaarOption(api, config, "enable-logging", "1");
    setKvazaarOption(api, config, "psnr", "0");
    setKvazaarOption(api, config, "hash", "none");
    setKvazaarOption(api, config, "width", std::to_string(width));
    setKvazaarOption(api, config, "height", std::to_string(height));
    if (!p_->encoderInfoSEI) {
        setKvazaarOption(api, config, "info", "none");
    }
    setKvazaarOption(api, config, "threads", std::to_string(video.nbThreads));
    setKvazaarOption(api, config, "preset", video.preset);
    if (encoderType == GEOMETRY && !p_->geometryEncodingPuDepthInter.empty()) {
        setKvazaarOption(api, config, "pu-depth-inter", p_->geometryEncodingPuDepthInter);
    }

    if (video.qp) {
        setKvazaarOption(api, config, "qp", std::to_string(*video.qp));
    }
    if (video.masked) {
        setKvazaarOption(api, config, "mask-residual", p_->maskedResidual);
    }
    if (video.isLossless) {
        setKvazaarOption(api, config, "lossless", "1");
    }

    if (video.format == "YUV420") {
        setKvazaarOption(api, config, "input-format", "P420");
    } else if (video.format == "RGB444") {
        // The planes are G, B, R (mapGeneration.cpp); the VUI tells a player that the video is RGB.
        setKvazaarOption(api, config, "input-format", "P444");
        setKvazaarOption(api, config, "colormatrix", "GBR");
    } else {
        throw std::runtime_error(encoderName + ": unsupported format '" + video.format + "', refused by verifyConfig.");
    }

    // QP of each picture: the nominal QP plus the offsets of the Kvazaar GOP, which sees the near and far layers of a frame as two
    // pictures of an ordinary video. They differ from the CTC HM configurations of TMC2:
    // - AI: every picture at the nominal QP; TMC2 codes the attribute far layers above the near layers.
    // - RA: the QP hierarchy of the Kvazaar GOP (8 or 16 pictures), where the far layers take the odd positions, those of the highest
    //   QP; TMC2 keeps the geometry at the nominal QP and gives the attribute the HM hierarchy.
    // - LD: see lowDelayGOP.
    // Where to check:
    // - Kvazaar: the GOP tables kvz_gop_ra8 and kvz_gop_ra16 (src/gop.h), the low-delay GOP built by kvz_config_process_lp_gop
    //   (src/cfg.c), the QP of a picture computed in src/rate_control.c (qp_offset plus the clipped QP model term of the GOP entry),
    //   the "LP-GOP syntax" section of the Kvazaar README. The Kvazaar command line prints the QP of every picture ("POC ... QP ...").
    // - TMC2: the GOP tables (lines "FrameN", third column QPoffset) of cfg/hm/ctc-hm-{geometry,attribute}-{ai,ra,ld}.cfg of the TMC2
    //   repository, the configurations of the CTC. Read the QPs actually coded in the per-picture log of the HM encoder ("POC ... QP
    //   ..."): a QPoffset of the table does not always apply (in ctc-hm-geometry-ai.cfg, every picture is coded at the nominal QP).
    // - ISO/IEC 23090-5 specifies the decoder only: the QP of each picture is an encoder choice, not specified by the standard.
    if (video.mode == "AI") {
        // Every picture intra. In double layer, the far layer picture of a frame is predicted from its near layer picture.
        setKvazaarOption(api, config, "period", std::to_string(video.picturesPerFrame));
        setKvazaarOption(api, config, "gop", "0");
    } else if (video.mode == "RA" && !video.lowDelayInRA) {
        setKvazaarOption(api, config, "period", std::to_string(p_->intraFramePeriod));
        setKvazaarOption(api, config, "gop", std::to_string(p_->sizeGOP2DEncoding));
    } else if (video.mode == "RA" || video.mode == "LD") {
        // Low delay: each picture is predicted from previous pictures only. As bipred is on in every Kvazaar preset, the inter
        // pictures are B slices whose two reference lists hold the same previous pictures; their number is the "ref" of the Kvazaar
        // preset. In "lp-g8d4t1", d4 is the number of QP layers, without effect in lossless.
        setKvazaarOption(api, config, "period", std::to_string(p_->intraFramePeriod));
        setKvazaarOption(api, config, "gop", lowDelayGOP(video.picturesPerFrame));
    } else {
        throw std::runtime_error(encoderName + ": unknown encoding mode '" + video.mode + "'. Only AI, RA and LD are available.");
    }

    // Advice from Joose (Kvazaar): with the Kvazaar veryslow preset, the attribute video also gets the most exhaustive mode decisions.
    if (encoderType == ATTRIBUTE && video.preset == "veryslow") {
        setKvazaarOption(api, config, "rd", "4");
        setKvazaarOption(api, config, "full-intra-search", "1");
        setKvazaarOption(api, config, "intra-chroma-search", "1");
    }
    // In lossless coding the distortion is zero for every mode, so the best mode is the one that costs the fewest bits. Below rd 2,
    // Kvazaar chooses the modes with SATD, a distortion-based estimate that does not follow the coded size in lossless. rd 2 refines the
    // choice with SSE and the estimated bit cost (advice from Joose).
    if (video.isLossless && isPresetRdBelow2(video.preset)) {
        setKvazaarOption(api, config, "rd", "2");
    }
}

void encodeVideoKvazaar(const std::vector<std::reference_wrapper<std::vector<uint8_t>>>& mapList,
                        const std::vector<const std::vector<uint8_t>*>& maskList, kvz_api* api, kvz_config* config, const size_t width,
                        const size_t height, std::vector<uint8_t>& bitstream, const std::string& encoderName, const size_t bitDepth,
                        const bool shareMaps, const std::string& format) {
    kvazaarThreadLog().clear();
    kvz_encoder* cpu_enc = api->encoder_open(config);
    if (cpu_enc == nullptr) {
        throw std::runtime_error(encoderName + ": Failed to open Kvazaar encoder. Kvazaar output:\n" + kvazaarThreadLog());
    }

    kvz_data_chunk* chunks_out = nullptr;
    kvz_picture* pic = nullptr;
    uint32_t len_out = 0;
    size_t frameCountIn = 0;
    size_t frameCountOut = 0;
    const size_t sizeMap = width * height;
    const bool format444 = format == "RGB444";
    const size_t sizeChroma = format444 ? sizeMap : sizeMap >> 2U;  // samples of one chroma plane
    const size_t sizePicture = sizeMap + 2 * sizeChroma;
    while (frameCountOut < mapList.size()) {
        pic = nullptr;
        if (frameCountIn < mapList.size()) {
            pic = api->picture_alloc_csp(format444 ? KVZ_CSP_444 : KVZ_CSP_420, static_cast<int32_t>(width), static_cast<int32_t>(height));
            if (pic == nullptr) {
                throw std::runtime_error(encoderName + ": Failed to allocate Kvazaar picture.");
            };

            // The maps are already in the format of the video: YUV420 (all maps), or RGB444 planes G, B, R (attribute).
            std::vector<uint8_t>& map = mapList[frameCountIn].get();
            assert(map.size() >= sizePicture);
            if (bitDepth == 8 && !shareMaps) {
                assert(pic->stride == static_cast<int32_t>(width));
                std::memcpy(pic->fulldata, map.data(), sizePicture);
            } else if (bitDepth == 8) {
                pic->y = pic->data[0] = map.data();
                pic->u = pic->data[1] = &map[sizeMap];
                pic->v = pic->data[2] = &map[sizeMap + sizeChroma];
            } else if (bitDepth == 10) {
                // The Kvazaar API of a bit depth above 8 takes 16-bit samples at that bit depth, allocated by picture_alloc. The 8-bit
                // map samples are scaled to it, as the Kvazaar command line does for an 8-bit input (input-bitdepth) and HM from
                // InputBitDepth to InternalBitDepth. The Kvazaar library does not do it: its input bit depth (input_bitdepth) is read
                // only by the Kvazaar command line. The decoded samples are then aligned on their most significant bits, as the VPS
                // signals (MSB align flags, vps.cpp).
                // A constant shift lets the compiler vectorize it on 16-bit lanes; a shift read at run time is not known to be below 16,
                // so the samples would be widened to 32 bits, shifted, and packed back.
                constexpr unsigned shift = 10U - 8U;
                auto* dst = reinterpret_cast<uint16_t*>(pic->fulldata);  // NOLINT(cppcoreguidelines-pro-type-reinterpret-cast)
                for (size_t i = 0; i < sizePicture; ++i) {
                    dst[i] = static_cast<uint16_t>(map[i] << shift);
                }
            } else {
                throw std::logic_error(encoderName + ": Unsupported bit depth " + std::to_string(bitDepth) + ", refused by verifyConfig.");
            }
            if (!maskList.empty()) {
                if (pic->data_mask == nullptr) {
                    throw std::runtime_error(encoderName + ": This Kvazaar version does not allocate kvz_picture::data_mask.");
                }
                setOccupancyMask(*maskList[frameCountIn], pic->data_mask, width, height, static_cast<size_t>(pic->stride));
            }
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
    const std::string encoderName = "Kvazaar " + video_.name + " map encoder";  // For log and debug

    kvz_api* api = const_cast<kvz_api*>(kvz_api_get(static_cast<int>(video_.bitDepth)));  // NOLINT(cppcoreguidelines-pro-type-const-cast)
    if (api == nullptr) {
        throw std::runtime_error(encoderName + ": Kvazaar is not built for the bit depth " + std::to_string(video_.bitDepth) + ".");
    }
    kvz_config* config = api->config_alloc();
    if (config == nullptr) {
        throw std::runtime_error(encoderName + ": Failed to allocate Kvazaar config.");
    }
    if (api->config_init(config) == 0) {
        throw std::runtime_error(encoderName + ": Failed to initialize Kvazaar config.");
    }

    const size_t width = videoWidth();
    const size_t height = videoHeight(gof);
    setKvazaarConfig(api, config, video_, encoderType_, width, height, encoderName);

    const std::vector<std::reference_wrapper<std::vector<uint8_t>>> mapList = gofMaps(gof);
    const std::vector<const std::vector<uint8_t>*> maskList = gofMasks(gof);
    assert(maskList.empty() || maskList.size() == mapList.size());

    // The 8-bit maps are given to Kvazaar without a copy, except the occupancy maps when the geometry and attribute videos read them
    // for their masks (geometryMaskEncoding, attributeMaskEncoding). In lossless without a mask, Kvazaar reconstructs into its source picture (its
    // reconstructed picture is a reference to the source, kvz_image_copy_ref in encoder_set_source_picture), so it writes into the
    // occupancy maps while the geometry and attribute encoders read them: a data race, even though the written values are the same.
    // Permanent: Kvazaar may use its source picture as it does; giving it the maps without a copy is the uvgVPCCenc choice.
    const bool shareMaps = !(encoderType_ == OCCUPANCY && (geometryVideoMasked() || attributeVideoMasked()));
    encodeVideoKvazaar(mapList, maskList, api, config, width, height, gofBitstream(gof), encoderName, video_.bitDepth, shareMaps,
                       video_.format);
    api->config_destroy(config);

    exportGofBitstream(gof);
}
