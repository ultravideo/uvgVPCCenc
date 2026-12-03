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

// One occupancy map per entry of the map list, or nothing when the maps are encoded without a mask.
void setMaskList(const std::shared_ptr<uvgvpcc_enc::GOF>& gof, std::vector<const std::vector<uint8_t>*>& maskList,
                 const ENCODER_TYPE& encoderType) {
    if (encoderType == OCCUPANCY || !p_->occupancyMaskEncoding) {
        return;
    }
    maskList.reserve(gof->nbFrames * (p_->doubleLayer ? 2 : 1));
    for (const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame : gof->frames) {
        // Both layers use the same occupancy map.
        maskList.emplace_back(frame->occupancyMapDS);
        if (p_->doubleLayer) {
            maskList.emplace_back(frame->occupancyMapDS);
        }
    }
}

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

// The Kvazaar presets up to "slow" use a mode search complexity ("rd") below 2.
bool isPresetRdBelow2(const std::string& preset) {
    return preset == "ultrafast" || preset == "superfast" || preset == "veryfast" || preset == "faster" || preset == "fast" ||
           preset == "medium" || preset == "slow";
}

// Low-delay GOP of the geometry and attribute videos in LD mode: each picture refers to previous pictures only. In double layer, the
// near and far layers of a frame are consecutive pictures; "lp-g2d2t2" makes each near layer refer to the previous near layer and each far
// layer refer to its own near layer, the far layers being non-reference pictures with a higher QP, the TMC2 LD structure
// (hm/ctc-hm-geometry-ld.cfg and hm/ctc-hm-attribute-ld.cfg: GOPSize 2, references -1 and -2). In single layer, "lp-g8d4t1" is a P chain
// with four QP layers.
std::string lowDelayGOP() {
    return p_->doubleLayer ? "lp-g2d2t2" : "lp-g8d4t1";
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
void setKvazaarConfig(kvz_api* api, kvz_config* config, const size_t& width, const size_t& height, const ENCODER_TYPE& encoderType) {
    // Basic config
    setKvazaarOption(api, config, "enable-logging", "1");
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
                // In lossless coding the distortion is zero for every mode, so the best mode is the one that costs the fewest bits. Below
                // rd 2, Kvazaar chooses the modes with SATD, a distortion-based estimate that does not follow the coded size in lossless.
                // rd 2 refines the choice with SSE and the estimated bit cost, as for the lossless geometry and attribute maps below.
                if (isPresetRdBelow2(p_->occupancyEncodingPreset)) {
                    setKvazaarOption(api, config, "rd", "2");
                }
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
            } else if (p_->occupancyEncodingMode == "RA" || p_->occupancyEncodingMode == "LD") {
                setKvazaarOption(api, config, "period", std::to_string(p_->intraFramePeriod));
                // Low-delay structure, in RA and LD: each frame is predicted from previous frames only. The lossless occupancy map changes little from one
                // frame to the next, so the previous frames predict it better than the distant references of a hierarchical B structure.
                // As bipred is on in every Kvazaar preset, the inter frames are B slices whose two reference lists hold the same previous
                // frames; their number is the "ref" of the Kvazaar preset. In "lp-g8d4t1", d4 is the number of QP layers, without effect in
                // lossless. TMC2 also codes the occupancy map in low delay in random access (CTC condition ctc-random-access.cfg, HM config
                // hm/ctc-hm-occupancy-map-ld-main10.cfg: GOPSize 1, IntraPeriod -1, each P frame referring to the previous frame only).
                setKvazaarOption(api, config, "gop", "lp-g8d4t1");
            } else {
                throw std::runtime_error("EncoderKvazaar: This occupancy map encoding mode is unknown : " + p_->occupancyEncodingMode +
                                         ". Only AI, RA and LD are currently available.");
            }
            break;

        case GEOMETRY:
            setKvazaarOption(api, config, "threads", std::to_string(p_->geometryEncodingNbThread));
            setKvazaarOption(api, config, "preset", p_->geometryEncodingPreset);
            setKvazaarOption(api, config, "qp", std::to_string(p_->geometryEncodingQp));
            if (p_->occupancyMaskEncoding) {
                setKvazaarOption(api, config, "mask-residual", p_->maskedResidual);
            }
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
            } else if (p_->geometryEncodingMode == "LD") {
                setKvazaarOption(api, config, "period", std::to_string(p_->intraFramePeriod));
                setKvazaarOption(api, config, "gop", lowDelayGOP());
            } else {
                throw std::runtime_error("EncoderKvazaar: This geometry map encoding mode is unknown : " + p_->geometryEncodingMode +
                                         ". Only AI, RA and LD are currently available.");
            }

            // lf : advice from Joose (lossless relevant if at least rd 2)
            if (p_->geometryEncodingIsLossless && isPresetRdBelow2(p_->geometryEncodingPreset)) {
                setKvazaarOption(api, config, "rd", "2");
            }

            break;

        case ATTRIBUTE:
            setKvazaarOption(api, config, "threads", std::to_string(p_->attributeEncodingNbThread));
            setKvazaarOption(api, config, "preset", p_->attributeEncodingPreset);
            setKvazaarOption(api, config, "qp", std::to_string(p_->attributeEncodingQp));
            if (p_->occupancyMaskEncoding) {
                setKvazaarOption(api, config, "mask-residual", p_->maskedResidual);
            }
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
            } else if (p_->attributeEncodingMode == "LD") {
                setKvazaarOption(api, config, "period", std::to_string(p_->intraFramePeriod));
                setKvazaarOption(api, config, "gop", lowDelayGOP());
            } else {
                throw std::runtime_error("EncoderKvazaar: This attribute map encoding mode is unknown : " + p_->attributeEncodingMode +
                                         ". Only AI, RA and LD are currently available.");
            }

            // lf : advice from Joose
            if (p_->attributeEncodingPreset == "veryslow") {
                setKvazaarOption(api, config, "rd", "4");
                setKvazaarOption(api, config, "full-intra-search", "1");
                setKvazaarOption(api, config, "intra-chroma-search", "1");
            }
            
            // lf : advice from Joose (lossless relevant if at least rd 2)
            if (p_->attributeEncodingIsLossless && isPresetRdBelow2(p_->attributeEncodingPreset)) {
                setKvazaarOption(api, config, "rd", "2");
            }

            break;

        default:
            assert(false);
    }
}

void encodeVideoKvazaar(const std::vector<std::reference_wrapper<std::vector<uint8_t>>>& mapList,
                        const std::vector<const std::vector<uint8_t>*>& maskList, kvz_api* api, kvz_config* config, const size_t width,
                        const size_t height, std::vector<uint8_t>& bitstream, const std::string& encoderName, const size_t bitDepth,
                        const bool shareMaps) {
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
    while (frameCountOut < mapList.size()) {
        pic = nullptr;
        if (frameCountIn < mapList.size()) {
            pic = api->picture_alloc(static_cast<int32_t>(width), static_cast<int32_t>(height));
            if (pic == nullptr) {
                throw std::runtime_error(encoderName + ": Failed to allocate Kvazaar picture.");
            };

            // All maps are already converted to YUV420 at this moment, even occupancy and geometry maps.
            std::vector<uint8_t>& map = mapList[frameCountIn].get();
            if (bitDepth == 8 && !shareMaps) {
                assert(pic->stride == static_cast<int32_t>(width));
                std::memcpy(pic->fulldata, map.data(), sizeMap + (sizeMap >> 1U));
            } else if (bitDepth == 8) {
                pic->y = pic->data[0] = map.data();
                pic->u = pic->data[1] = &map[sizeMap];
                pic->v = pic->data[2] = &map[sizeMap + (sizeMap >> 2U)];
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
                for (size_t i = 0; i < sizeMap + (sizeMap >> 1U); ++i) {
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

    size_t bitDepth = 8;
    if (encoderType_ == GEOMETRY) {
        bitDepth = p_->geometryEncodingBitDepth;
    } else if (encoderType_ == ATTRIBUTE) {
        bitDepth = p_->attributeEncodingBitDepth;
    }
    kvz_api* api = const_cast<kvz_api*>(kvz_api_get(static_cast<int>(bitDepth)));  // NOLINT(cppcoreguidelines-pro-type-const-cast)
    if (api == nullptr) {
        throw std::runtime_error(encoderName + ": Kvazaar is not built for the bit depth " + std::to_string(bitDepth) + ".");
    }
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

    std::vector<const std::vector<uint8_t>*> maskList;
    setMaskList(gof, maskList, encoderType_);
    assert(maskList.empty() || maskList.size() == mapList.size());

    std::vector<uint8_t>& bitstream = getBitstream(gof, encoderType_);

    // The 8-bit maps are given to Kvazaar without a copy, except the occupancy maps when the geometry and attribute videos read them
    // for their masks (occupancyMaskEncoding). In lossless without a mask, Kvazaar reconstructs into its source picture (its
    // reconstructed picture is a reference to the source, kvz_image_copy_ref in encoder_set_source_picture), so it writes into the
    // occupancy maps while the geometry and attribute encoders read them: a data race, even though the written values are the same.
    // Permanent: Kvazaar may use its source picture as it does; giving it the maps without a copy is the uvgVPCCenc choice.
    const bool shareMaps = !(encoderType_ == OCCUPANCY && p_->occupancyMaskEncoding);
    encodeVideoKvazaar(mapList, maskList, api, config, width, height, bitstream, encoderName, bitDepth, shareMaps);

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
