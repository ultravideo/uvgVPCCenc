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

#pragma once

/// \file Strategy interface controlling how GS attribute maps are encoded to video.
///
/// Adding a new encoding layout (e.g. per-attribute-group packing) requires only a new
/// class derived from IMapEncodingStrategy — no changes to the map generation or data layers.

#include <array>
#include <memory>

#include "utils/constants.hpp"
#include "utils/types.hpp"
#include "abstract2DMapEncoder.hpp"

namespace uvgvpccgs_enc {

class EncoderKvazaar;  // forward declaration — full type only needed in the .cpp

using EncoderArray = std::array<std::unique_ptr<Abstract2DMapEncoder>, MAX_GS_MAP_SIZE>;

class IMapEncodingStrategy {
public:
    virtual ~IMapEncodingStrategy() = default;
    virtual void initEncoders(EncoderArray& encoders) = 0;
    virtual void encodeGOF(std::shared_ptr<GOF> gof, EncoderArray& encoders) = 0;
};

/// 20 independent HEVC streams, one per GS attribute map. Each map uses its own QP/preset.
class UnpackedMapEncodingStrategy : public IMapEncodingStrategy {
public:
    void initEncoders(EncoderArray& encoders) override;
    void encodeGOF(std::shared_ptr<GOF> gof, EncoderArray& encoders) override;
};

/// Single HEVC stream encoding all 20 maps stacked into a tall video frame
/// (mapWidth × (mapHeight × 20)). Uses geometry QP/preset for the whole stream.
class PackedAllTogetherStrategy : public IMapEncodingStrategy {
public:
    void initEncoders(EncoderArray& encoders) override;
    void encodeGOF(std::shared_ptr<GOF> gof, EncoderArray& encoders) override;
};

/// Three HEVC streams:
///   encoders[0] — geometry (map 0) alone, W × H
///   encoders[1] — non-SH attributes (opacity=1, scale=18, rotation=19) packed tall, W × (H × 3)
///   encoders[2] — spherical harmonics (maps 2–17, 16 SH partitions) packed tall, W × (H × 16)
class GroupedPackedStrategy : public IMapEncodingStrategy {
public:
    void initEncoders(EncoderArray& encoders) override;
    void encodeGOF(std::shared_ptr<GOF> gof, EncoderArray& encoders) override;
};

/// Factory: selects strategy based on p_->packingMode ("none" / "all" / "grouped").
std::unique_ptr<IMapEncodingStrategy> makeMapEncodingStrategy();

}  // namespace uvgvpccgs_enc
