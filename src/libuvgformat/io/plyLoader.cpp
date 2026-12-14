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

#include "uvgformat/uvgformat.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "adaptation/voxelization.hpp"
#include "io/gsPlyExtract.hpp"
#include "io/plyColumns.hpp"
#include "miniply.h"
#include "uvgformat/uvgFramePayload.hpp"
#include "uvgformat/uvgFrame.hpp"
#include "uvgutils/log.hpp"
#include "uvgutils/utils.hpp"
#include "utils/parameters.hpp"

namespace uvgformat {

namespace {

/// @brief Convert one property column of the raw vertex rows into one channel of dst, with the same static_cast conversion as miniply.
template <typename Dst, typename Src, bool Swap>
void convertColumn(const uint8_t* src, size_t count, size_t rowStride, uvgutils::VectorN<Dst, 3>* dst, size_t channel) {
    for (size_t i = 0; i < count; ++i, src += rowStride) {
        dst[i][channel] = static_cast<Dst>(readScalar<Src, Swap>(src));
    }
}

template <typename Dst, bool Swap>
void convertProperty(miniply::PLYPropertyType type, const uint8_t* src, size_t count, size_t rowStride, uvgutils::VectorN<Dst, 3>* dst,
                     size_t channel) {
    using Type = miniply::PLYPropertyType;
    switch (type) {
        case Type::Char: return convertColumn<Dst, int8_t, Swap>(src, count, rowStride, dst, channel);
        case Type::UChar: return convertColumn<Dst, uint8_t, Swap>(src, count, rowStride, dst, channel);
        case Type::Short: return convertColumn<Dst, int16_t, Swap>(src, count, rowStride, dst, channel);
        case Type::UShort: return convertColumn<Dst, uint16_t, Swap>(src, count, rowStride, dst, channel);
        case Type::Int: return convertColumn<Dst, int32_t, Swap>(src, count, rowStride, dst, channel);
        case Type::UInt: return convertColumn<Dst, uint32_t, Swap>(src, count, rowStride, dst, channel);
        case Type::Float: return convertColumn<Dst, float, Swap>(src, count, rowStride, dst, channel);
        case Type::Double: return convertColumn<Dst, double, Swap>(src, count, rowStride, dst, channel);
        default: throw std::runtime_error("miniply : unsupported property type");
    }
}

/// @brief Convert the three properties of indices from the raw vertex rows into dst, by blocks of rows small enough to stay in cache
/// across the three columns.
template <typename Dst>
void convertProperties(const uint8_t* rows, const miniply::PLYElement& elem, const std::array<uint32_t, 3>& indices, bool swap,
                       std::vector<uvgutils::VectorN<Dst, 3>>& dst) {
    constexpr size_t blockRows = 4096;
    const auto convert = swap ? &convertProperty<Dst, true> : &convertProperty<Dst, false>;
    for (size_t first = 0; first < dst.size(); first += blockRows) {
        const size_t count = std::min(blockRows, dst.size() - first);
        for (size_t c = 0; c < 3; ++c) {
            const miniply::PLYProperty& prop = elem.properties[indices[c]];
            convert(prop.type, rows + first * elem.rowStride + prop.offset, count, elem.rowStride, dst.data() + first, c);
        }
    }
}

}  // namespace

std::shared_ptr<uvgFrame> API::loadPly(const std::string& filePath, const size_t frameNumber) {
    if (p_ == nullptr) {
        throw std::logic_error("The API function 'loadPly' can't be called before the API function 'initializeFormat'.");
    }
    uvgutils::Logger::log<uvgutils::LogLevel::TRACE>("UVGFORMAT",
                                                     "Loading frame " + std::to_string(frameNumber) + " from " + filePath + "\n");

    if (!std::filesystem::is_regular_file(filePath)) {
        throw std::runtime_error("This path does not exist: " + filePath);
    }

    miniply::PLYReader reader(filePath.c_str());
    if (!reader.valid()) {
        throw std::runtime_error("The miniply reader failed to open " + filePath);
    }

    bool vertexElementFound = false;
    uint32_t vertexIdx = 0;
    while (reader.has_element()) {
        if (reader.element_is(miniply::kPLYVertexElement)) {
            vertexElementFound = true;
            break;
        }
        reader.next_element();
        ++vertexIdx;
    }

    if (!vertexElementFound) {
        throw std::runtime_error("miniply : No vertex element (miniply::kPLYVertexElement) was found in this file : " + filePath);
    }

    // Auto-detect 3D Gaussian Splatting files by the presence of the f_dc_0 property (loadGaussianSplat).
    const bool isGaussianSplat = reader.find_property("f_dc_0") != miniply::kInvalidIndex;

    // Fast path on binary files whose vertex element is the last one: the vertex rows, stored at the end of the file, are read in a
    // single read and converted directly into the payload, instead of being copied row by row by miniply.
    const miniply::PLYElement& vertexElem = *reader.element();
    const bool directRead = (isGaussianSplat || p_->bypassFormatConversion) && reader.file_type() != miniply::PLYFileType::ASCII &&
                            vertexElem.fixedSize && vertexIdx + 1 == reader.num_elements();
    const bool swapBytes = reader.file_type() == miniply::PLYFileType::BinaryBigEndian;
    std::unique_ptr<uint8_t[]> vertexRows;
    if (directRead) {
        const size_t nbBytes = static_cast<size_t>(vertexElem.count) * vertexElem.rowStride;
        vertexRows = std::make_unique_for_overwrite<uint8_t[]>(nbBytes);
        std::ifstream file(filePath, std::ios::binary);
        file.seekg(static_cast<std::streamoff>(std::filesystem::file_size(filePath) - nbBytes));
        if (!file.read(reinterpret_cast<char*>(vertexRows.get()), static_cast<std::streamsize>(nbBytes))) {
            throw std::runtime_error("The vertex element of " + filePath + " could not be read");
        }
    } else if (!reader.load_element()) {
        throw std::runtime_error("miniply : Vertex element did not load correctly (file: " + filePath + ")");
    }

    if (isGaussianSplat) {
        return loadGaussianSplat(reader, vertexRows.get(), swapBytes, filePath, frameNumber);
    }

    std::array<uint32_t, 3> indicesPos{};
    if (!reader.find_pos(indicesPos.data())) {
        throw std::runtime_error(
            "miniply : Position properties (x,y,z) were not located in the vertex element (file: " + filePath + ")");
    }

    std::array<uint32_t, 3> indicesCol{};
    const bool hasColor = reader.find_color(indicesCol.data());

    const size_t vertexCount = reader.element()->count;
    if (vertexCount == 0) {
        uvgutils::Logger::log<uvgutils::LogLevel::WARNING>("APPLICATION", "The input frame " + std::to_string(frameNumber) + " is empty (the .ply file vertex count is 0).\n");
    }    

    auto result = std::make_shared<uvgFrame>();
    result->frameNumber = frameNumber;
    result->sourcePath = filePath;

    // Fast path: bypass intermediate double allocation and casting, with in-place compliance check
    if (p_->bypassFormatConversion) {
        const size_t geoPrecisionInput = p_->geoPrecisionInput;
        size_t writeIdx = 0;

        if (hasColor) {
            auto& payload = result->payload.emplace<GeometryRgb>(); // Construct in-place
            payload.geometry.resize(vertexCount);
            payload.attribute.resize(vertexCount);
            if (directRead) {
                convertProperties(vertexRows.get(), vertexElem, indicesPos, swapBytes, payload.geometry);
                convertProperties(vertexRows.get(), vertexElem, indicesCol, swapBytes, payload.attribute);
            } else {
                reader.extract_properties(indicesPos.data(), 3, miniply::PLYPropertyType::UShort, payload.geometry.data());
                reader.extract_properties(indicesCol.data(), 3, miniply::PLYPropertyType::UChar, payload.attribute.data());
            }

            for (size_t i = 0; i < vertexCount; ++i) {
                const auto& pt = payload.geometry[i];
                if ((pt[0] >> geoPrecisionInput) | (pt[1] >> geoPrecisionInput) | (pt[2] >> geoPrecisionInput)) {
                    continue;
                }
                if (writeIdx != i) {
                    payload.geometry[writeIdx] = pt;
                    payload.attribute[writeIdx] = payload.attribute[i];
                }
                ++writeIdx;
            }
            if (writeIdx < vertexCount) {
                payload.geometry.resize(writeIdx);
                payload.attribute.resize(writeIdx);
            }
        } else {
            auto& payload = result->payload.emplace<GeometryOnly>(); // Construct in-place
            payload.geometry.resize(vertexCount);
            if (directRead) {
                convertProperties(vertexRows.get(), vertexElem, indicesPos, swapBytes, payload.geometry);
            } else {
                reader.extract_properties(indicesPos.data(), 3, miniply::PLYPropertyType::UShort, payload.geometry.data());
            }

            for (size_t i = 0; i < vertexCount; ++i) {
                const auto& pt = payload.geometry[i];
                if ((pt[0] >> geoPrecisionInput) | (pt[1] >> geoPrecisionInput) | (pt[2] >> geoPrecisionInput)) {
                    continue;
                }
                if (writeIdx != i) {
                    payload.geometry[writeIdx] = pt;
                }
                ++writeIdx;
            }
            if (writeIdx < vertexCount) {
                payload.geometry.resize(writeIdx);
            }
        }

        if (writeIdx < vertexCount) {
            uvgutils::Logger::log<uvgutils::LogLevel::ERROR>(
                "UVGFORMAT",
                "Frame " + std::to_string(frameNumber) + " from " + filePath +
                    " contains at least one point which does not respect the input voxel size (geoPrecisionInput = " +
                    std::to_string(geoPrecisionInput) + "). Maximum value is 2^" + std::to_string(geoPrecisionInput) +
                    "-1. All faulty points will not be processed.\n");
        }

        uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>(
            "UVGFORMAT", "Frame " + std::to_string(frameNumber) + " : path: " + filePath + 
            "\n\tpointsGeometry size: " + std::to_string(writeIdx) + 
            (hasColor ? ("\n\tpointsAttribute size: " + std::to_string(writeIdx)) : "") + "\n");
            
        return result; 
    }
    std::vector<std::array<double, 3>> rawGeo(vertexCount);
    reader.extract_properties(indicesPos.data(), 3, miniply::PLYPropertyType::Double, rawGeo.data());
    // Slow path: Read geometry as double so any coordinate type stored in the PLY is handled uniformly.
    // The adaptation step (voxelization) or the direct cast below will convert to uint16_t.
    std::vector<uvgutils::VectorN<uint8_t, 3>> rawAttr;
    if (hasColor) {
        rawAttr.resize(vertexCount);
        reader.extract_properties(indicesCol.data(), 3, miniply::PLYPropertyType::UChar, rawAttr.data());
    }

    uvgutils::Logger::log<uvgutils::LogLevel::DEBUG>(
        "UVGFORMAT", "Frame " + std::to_string(frameNumber) + " : path: " + filePath + "\n\tpointsGeometry size: " +
                         std::to_string(vertexCount) + (hasColor ? ("\n\tpointsAttribute size: " + std::to_string(vertexCount)) : "") +
                         "\n");

    if (p_->enableVoxelization) {
        result->payload = voxelize(rawGeo, hasColor ? &rawAttr : nullptr);
        return result;
    }

    // --- Non-voxelized path: direct double -> uint16_t cast ---
    // Round to nearest integer; rely on the existing compliance filter below to
    // remove any point that exceeds the geoPrecisionInput bit-depth constraint.
    const size_t geoPrecisionInput = p_->geoPrecisionInput;

    if (hasColor) {
        GeometryRgb payload;
        payload.geometry.resize(vertexCount);
        payload.attribute = std::move(rawAttr);
        for (size_t i = 0; i < vertexCount; ++i) {
            payload.geometry[i][0] = static_cast<uint16_t>(std::lround(rawGeo[i][0]));
            payload.geometry[i][1] = static_cast<uint16_t>(std::lround(rawGeo[i][1]));
            payload.geometry[i][2] = static_cast<uint16_t>(std::lround(rawGeo[i][2]));
        }
        result->payload = std::move(payload);
    } else {
        GeometryOnly payload;
        payload.geometry.resize(vertexCount);
        for (size_t i = 0; i < vertexCount; ++i) {
            payload.geometry[i][0] = static_cast<uint16_t>(std::lround(rawGeo[i][0]));
            payload.geometry[i][1] = static_cast<uint16_t>(std::lround(rawGeo[i][1]));
            payload.geometry[i][2] = static_cast<uint16_t>(std::lround(rawGeo[i][2]));
        }
        result->payload = std::move(payload);
    }

    // Filter points that violate the bit-depth constraint.
    // The non-voxelized PLY path always produces GeometryRgb or GeometryOnly (uint16_t geometry);
    // use direct access rather than std::visit to avoid instantiating the visitor for the
    // uint32_t Gaussian Splat alternatives in the variant.
    auto& geo = hasColor ? std::get<GeometryRgb>(result->payload).geometry
                         : std::get<GeometryOnly>(result->payload).geometry;

    const bool isCompliant = !std::any_of(geo.begin(), geo.end(), [geoPrecisionInput](const uvgutils::VectorN<uint16_t, 3>& point) {
        return (point[0] >> geoPrecisionInput) | (point[1] >> geoPrecisionInput) | (point[2] >> geoPrecisionInput);
    });

    if (!isCompliant) {
        uvgutils::Logger::log<uvgutils::LogLevel::ERROR>(
            "UVGFORMAT",
            "Frame " + std::to_string(frameNumber) + " from " + filePath +
                " contains at least one point which does not respect the input voxel size (geoPrecisionInput = " +
                std::to_string(geoPrecisionInput) + "). Maximum value is 2^" + std::to_string(geoPrecisionInput) +
                "-1. All faulty points will not be processed.\n");

        if (hasColor) {
            auto& rgbPayload = std::get<GeometryRgb>(result->payload);
            std::vector<uvgutils::VectorN<uint16_t, 3>> geoTmp;
            std::vector<uvgutils::VectorN<uint8_t, 3>> attrTmp;
            geoTmp.reserve(rgbPayload.geometry.size());
            attrTmp.reserve(rgbPayload.geometry.size());
            for (size_t i = 0; i < rgbPayload.geometry.size(); ++i) {
                const auto& pt = rgbPayload.geometry[i];
                if ((pt[0] >> geoPrecisionInput) | (pt[1] >> geoPrecisionInput) | (pt[2] >> geoPrecisionInput)) continue;
                geoTmp.emplace_back(pt);
                attrTmp.emplace_back(rgbPayload.attribute[i]);
            }
            rgbPayload.geometry.swap(geoTmp);
            rgbPayload.attribute.swap(attrTmp);
        } else {
            auto& geoPayload = std::get<GeometryOnly>(result->payload);
            std::vector<uvgutils::VectorN<uint16_t, 3>> geoTmp;
            geoTmp.reserve(geoPayload.geometry.size());
            for (const auto& pt : geoPayload.geometry) {
                if ((pt[0] >> geoPrecisionInput) | (pt[1] >> geoPrecisionInput) | (pt[2] >> geoPrecisionInput)) continue;
                geoTmp.emplace_back(pt);
            }
            geoPayload.geometry.swap(geoTmp);
        }
    }

    return result;
}

}  // namespace uvgformat
