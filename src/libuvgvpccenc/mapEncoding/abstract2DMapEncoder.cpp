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


/// \file Map-type side of the 2D encoders: the video of each map type, its maps, masks, size and bitstream.

#include "abstract2DMapEncoder.hpp"

#include <cassert>

#include "utils/fileExport.hpp"
#include "utils/parameters.hpp"

using namespace uvgvpcc_enc;

namespace {

MapVideo mapVideo(const ENCODER_TYPE& encoderType) {
    switch (encoderType) {
        case OCCUPANCY:
            // The occupancy video is coded in low delay in RA as well. The lossless occupancy map changes little from one frame to the
            // next, so the previous frames predict it better than the distant references of a hierarchical B structure. TMC2 also codes
            // the occupancy map in low delay in random access (CTC condition ctc-random-access.cfg, HM config
            // hm/ctc-hm-occupancy-map-ld-main10.cfg: GOPSize 1, IntraPeriod -1, each P frame referring to the previous frame only).
            return {"occupancy",  p_->occupancyEncodingNbThread, p_->occupancyEncodingPreset, std::nullopt,
                    p_->occupancyEncodingIsLossless, p_->occupancyEncodingFormat, p_->occupancyEncodingMode, 8, 1, false, true};
        case GEOMETRY:
            return {"geometry",   p_->geometryEncodingNbThread,  p_->geometryEncodingPreset,  p_->geometryEncodingQp,
                    p_->geometryEncodingIsLossless,  p_->geometryEncodingFormat,  p_->geometryEncodingMode,  p_->geometryEncodingBitDepth,
                    p_->doubleLayer ? 2U : 1U, p_->occupancyMaskEncoding, false};
        case ATTRIBUTE:
            return {"attribute",  p_->attributeEncodingNbThread, p_->attributeEncodingPreset, p_->attributeEncodingQp,
                    p_->attributeEncodingIsLossless, p_->attributeEncodingFormat, p_->attributeEncodingMode, p_->attributeEncodingBitDepth,
                    p_->doubleLayer ? 2U : 1U, p_->occupancyMaskEncoding, false};
    }
    assert(false);
    return {};
}

}  // anonymous namespace

Abstract2DMapEncoder::Abstract2DMapEncoder(const ENCODER_TYPE& encoderType) : encoderType_(encoderType), video_(mapVideo(encoderType)) {}

std::vector<std::reference_wrapper<std::vector<uint8_t>>> Abstract2DMapEncoder::gofMaps(const std::shared_ptr<GOF>& gof) const {
    std::vector<std::reference_wrapper<std::vector<uint8_t>>> maps;
    maps.reserve(gof->nbFrames * video_.picturesPerFrame);
    for (const std::shared_ptr<FrameContext>& frame : gof->frames) {
        switch (encoderType_) {
            case OCCUPANCY:
                maps.emplace_back(*frame->occupancyMapDS);
                break;
            case GEOMETRY:
                maps.emplace_back(*frame->geometryMapL1);
                if (video_.picturesPerFrame == 2) {
                    maps.emplace_back(*frame->geometryMapL2);
                }
                break;
            case ATTRIBUTE:
                maps.emplace_back(*frame->attributeMapL1);
                if (video_.picturesPerFrame == 2) {
                    maps.emplace_back(*frame->attributeMapL2);
                }
                break;
        }
    }
    return maps;
}

std::vector<const std::vector<uint8_t>*> Abstract2DMapEncoder::gofMasks(const std::shared_ptr<GOF>& gof) const {
    std::vector<const std::vector<uint8_t>*> masks;
    if (!video_.masked) {
        return masks;
    }
    masks.reserve(gof->nbFrames * video_.picturesPerFrame);
    for (const std::shared_ptr<FrameContext>& frame : gof->frames) {
        masks.insert(masks.end(), video_.picturesPerFrame, frame->occupancyMapDS);
    }
    return masks;
}

size_t Abstract2DMapEncoder::videoWidth() const {
    return encoderType_ == OCCUPANCY ? p_->mapWidth / p_->occupancyMapDSResolution : p_->mapWidth;
}

size_t Abstract2DMapEncoder::videoHeight(const std::shared_ptr<GOF>& gof) const {
    return encoderType_ == OCCUPANCY ? gof->mapHeightDSGOF : gof->mapHeightGOF;
}

std::vector<uint8_t>& Abstract2DMapEncoder::gofBitstream(const std::shared_ptr<GOF>& gof) const {
    switch (encoderType_) {
        case OCCUPANCY:
            return gof->bitstreamOccupancy;
        case GEOMETRY:
            return gof->bitstreamGeometry;
        case ATTRIBUTE:
            return gof->bitstreamAttribute;
    }
    assert(false);
    return gof->bitstreamOccupancy;
}

void Abstract2DMapEncoder::exportGofBitstream(const std::shared_ptr<GOF>& gof) const {
    if (!p_->exportIntermediateFiles) {
        return;
    }
    switch (encoderType_) {
        case OCCUPANCY:
            FileExport::exportOccupancyBitstream(gof, gof->bitstreamOccupancy, ".hevc");
            break;
        case GEOMETRY:
            FileExport::exportGeometryBitstream(gof, gof->bitstreamGeometry, ".hevc");
            break;
        case ATTRIBUTE:
            FileExport::exportAttributeBitstream(gof, gof->bitstreamAttribute, ".hevc");
            break;
    }
}
