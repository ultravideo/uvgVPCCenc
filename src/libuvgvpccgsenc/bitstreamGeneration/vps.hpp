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

#include <cmath>

#include "utils/parameters.hpp"
#include "utils/types.hpp"
#include "v3cbitstream.hpp"

namespace uvgvpccgs_enc {

class vps : public uvgv3cbitstream::Vps {
   public:
    /* Constructor generates VPS values from p_ and gofUVG */
    explicit vps(const std::shared_ptr<uvgvpccgs_enc::GOF>& gofUVG);

    /* Sets ptl_max_decodes_idc from the video sub-bitstream count and ptl_level_idc (tier 0) from the GS level limits
       (FDIS d20 Tables H-13 to H-15, as TMC2 release-28.1): the GOF is the one-second window, at 30 frames per second.
       Called once the video sub-bitstreams and the atlas data of the GOF exist. */
    void setPtlFromContent(const std::shared_ptr<uvgvpccgs_enc::GOF>& gofUVG, const uvgv3cbitstream::AtlasContext& atlas);

   private:
    /* Fill the PTL values in VPS */
    uvgv3cbitstream::profile_tier_level fill_ptl(size_t& len) const;
};

}  // namespace uvgvpccgs_enc
