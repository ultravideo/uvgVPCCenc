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

#pragma once

/// \file Abstract class defining the behaviour of any 2D encoder to be used within the uvgVPCCenc library.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "utils/types.hpp"

enum ENCODER_TYPE {OCCUPANCY, GEOMETRY, ATTRIBUTE};

/// The video of one map type, as uvgVPCCenc asks the 2D encoder to code it. The values are read once from the uvgVPCCenc parameters, so
/// a 2D encoder never selects them by map type itself.
struct MapVideo {
    std::string name;          ///< "occupancy", "geometry" or "attribute", for the logs
    size_t nbThreads;          ///< *EncodingNbThread
    std::string preset;        ///< *EncodingPreset, a preset of the 2D encoder
    std::optional<size_t> qp;  ///< *EncodingQp; none for the occupancy video, always lossless (verifyConfig)
    bool isLossless;           ///< *EncodingIsLossless
    std::string format;        ///< *EncodingFormat
    std::string mode;          ///< *EncodingMode: AI, RA or LD
    size_t bitDepth;           ///< *EncodingBitDepth, the bit depth at which the video is coded; the maps themselves are 8-bit
    size_t picturesPerFrame;   ///< 2 for the geometry and attribute videos in double layer (near and far layer pictures), otherwise 1
    bool masked;               ///< Occupancy-masked coding (geometryMaskEncoding, attributeMaskEncoding): only the pixels of the occupied blocks matter
    bool lowDelayInRA;         ///< In RA, each picture is predicted from previous pictures only, as in LD (occupancy video, see mapVideo)
};

/// Base class of the 2D encoders, one instance per map type (occupancy, geometry and attribute). It holds what depends on the map type
/// (MapVideo, the maps of a GOF, their masks, the video size, the bitstream); a derived class holds only what depends on its 2D encoder.
/// The log callback of a 2D encoder library is static (initializeLogCallback of the derived class): it is set once for all the instances.
class Abstract2DMapEncoder {
public:
    explicit Abstract2DMapEncoder(const ENCODER_TYPE& encoderType);
    virtual ~Abstract2DMapEncoder() = default;

    virtual void encodeGOFMaps(const std::shared_ptr<uvgvpcc_enc::GOF>& gof) = 0;
    /// The V-PCC codec group of the video (ISO/IEC 23090-5 ptl_profile_codec_group_idc): 0 AVC Progressive High, 1 HEVC Main10.
    virtual uint8_t codecGroupIdc() const = 0;

protected:
    const ENCODER_TYPE encoderType_;
    const MapVideo video_;

    /// The maps of the GOF, one per picture of the video: frame after frame, near layer then far layer in double layer.
    std::vector<std::reference_wrapper<std::vector<uint8_t>>> gofMaps(const std::shared_ptr<uvgvpcc_enc::GOF>& gof) const;
    /// The downscaled occupancy map of each picture of the video, or nothing when the video is not masked. Both layers of a frame
    /// share the occupancy map of the frame.
    std::vector<const std::vector<uint8_t>*> gofMasks(const std::shared_ptr<uvgvpcc_enc::GOF>& gof) const;
    size_t videoWidth() const;
    size_t videoHeight(const std::shared_ptr<uvgvpcc_enc::GOF>& gof) const;
    /// The GOF bitstream of this video.
    std::vector<uint8_t>& gofBitstream(const std::shared_ptr<uvgvpcc_enc::GOF>& gof) const;
    /// Writes the GOF bitstream of this video in the intermediate files, when exportIntermediateFiles is set.
    void exportGofBitstream(const std::shared_ptr<uvgvpcc_enc::GOF>& gof) const;
};
