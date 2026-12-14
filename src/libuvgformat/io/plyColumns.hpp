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

/// \file Conversion of PLY property columns from raw binary vertex rows (internal), with the same static_cast
/// conversions as miniply.

#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>

#include "miniply.h"

namespace uvgformat {

template <typename Src, bool Swap>
Src readScalar(const uint8_t* src) {
    std::array<uint8_t, sizeof(Src)> bytes{};
    std::memcpy(bytes.data(), src, sizeof(Src));
    if constexpr (Swap) {
        std::reverse(bytes.begin(), bytes.end());
    }
    Src value;
    std::memcpy(&value, bytes.data(), sizeof(Src));
    return value;
}

/// @brief Convert `count` values of one property column (first value at src, one every rowStride bytes) to dst[0],
/// dst[dstStride], ...
// SIMD candidate: strided gather of one column (AVX2 gather, or loads of whole rows + shuffles for a block of rows);
// float -> float/double conversions are exact, so the output stays identical.
template <typename Dst, typename Src, bool Swap>
void convertStridedColumn(const uint8_t* src, size_t count, size_t rowStride, Dst* dst, size_t dstStride) {
    for (size_t i = 0; i < count; ++i, src += rowStride, dst += dstStride) {
        *dst = static_cast<Dst>(readScalar<Src, Swap>(src));
    }
}

template <typename Dst>
void convertStridedColumn(miniply::PLYPropertyType type, bool swap, const uint8_t* src, size_t count, size_t rowStride, Dst* dst,
                          size_t dstStride) {
    using Type = miniply::PLYPropertyType;
    const auto convert = [&]<typename Src>() {
        if (swap) {
            convertStridedColumn<Dst, Src, true>(src, count, rowStride, dst, dstStride);
        } else {
            convertStridedColumn<Dst, Src, false>(src, count, rowStride, dst, dstStride);
        }
    };
    switch (type) {
        case Type::Char: return convert.template operator()<int8_t>();
        case Type::UChar: return convert.template operator()<uint8_t>();
        case Type::Short: return convert.template operator()<int16_t>();
        case Type::UShort: return convert.template operator()<uint16_t>();
        case Type::Int: return convert.template operator()<int32_t>();
        case Type::UInt: return convert.template operator()<uint32_t>();
        case Type::Float: return convert.template operator()<float>();
        case Type::Double: return convert.template operator()<double>();
        default: throw std::runtime_error("miniply : unsupported property type");
    }
}

}  // namespace uvgformat
