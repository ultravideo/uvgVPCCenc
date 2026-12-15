/*****************************************************************************
 * This file is part of uvgVPCCenc V-PCC encoder.
 *
 * Copyright (c) 2024-present, Tampere University, ITU/ISO/IEC, project contributors
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 *
 * * Redistributions of source code must retain the above copyright notice, this
 *   list of conditions and the following disclaimer.
 *
 * * Redistributions in binary form must reproduce the above copyright notice, this
 *   list of conditions and the following disclaimer in the documentation and/or
 *   other materials provided with the distribution.
 *
 * * Neither the name of the Tampere University or ITU/ISO/IEC nor the names of its
 *   contributors may be used to endorse or promote products derived from
 *   this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR
 * ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION HOWEVER CAUSED AND ON
 * ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 ****************************************************************************/

/// \file Colmap reader (cameras.bin, images.bin) with the conversions of gsTools `camera` (mpeg-gsc-tools
/// gsTools/source/util/cameraPosition.hpp, readCameraBin / readImageBin). Compiled without FP contraction
/// (CMakeLists.txt), as gsTools: the camera positions must be the same doubles.

#include <cstdint>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#define GLM_ENABLE_EXPERIMENTAL
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "uvgimportance/importance.hpp"

namespace uvgimportance {

namespace {

// colmap camera model ids (colmap/src/colmap/sensor/models.h); the number of parameters after fx[, fy], cx, cy.
struct ModelLayout {
    bool hasFy;      // fx fy cx cy (else f cx cy)
    int extraCount;  // distortion parameters, skipped
};

ModelLayout modelLayout(int modelId) {
    switch (modelId) {
        case 0: return {false, 0};  // SIMPLE_PINHOLE
        case 1: return {true, 0};   // PINHOLE
        case 2: return {false, 1};  // SIMPLE_RADIAL
        case 3: return {false, 2};  // RADIAL
        case 4: return {true, 4};   // OPENCV
        case 5: return {true, 4};   // OPENCV_FISHEYE
        case 6: return {true, 8};   // FULL_OPENCV
        case 7: return {true, 1};   // FOV
        case 8: return {false, 1};  // SIMPLE_RADIAL_FISHEYE
        case 9: return {false, 2};  // RADIAL_FISHEYE
        default: throw std::runtime_error("readColmap: unsupported camera model " + std::to_string(modelId));
    }
}

template <typename T>
T readValue(std::ifstream& file, const std::string& fileName) {
    T value{};
    file.read(reinterpret_cast<char*>(&value), sizeof(T));  // NOLINT(cppcoreguidelines-pro-type-reinterpret-cast)
    if (!file) {
        throw std::runtime_error("readColmap: truncated file " + fileName);
    }
    return value;
}

std::string readString(std::ifstream& file, const std::string& fileName) {
    std::string str;
    char c = 0;
    while (file.read(&c, 1) && c != '\0') {
        str += c;
    }
    if (!file) {
        throw std::runtime_error("readColmap: truncated file " + fileName);
    }
    return str;
}

struct CameraData {
    int cameraId = 0;
    double focalX = 0.0;
    double focalY = 0.0;
    double centerX = 0.0;
    double centerY = 0.0;
    int width = 0;
    int height = 0;
};

std::vector<CameraData> readCameras(const std::string& fileName) {
    std::ifstream file(fileName, std::ios::binary);
    if (!file) {
        throw std::runtime_error("readColmap: cannot open " + fileName);
    }
    const auto count = readValue<uint64_t>(file, fileName);
    std::vector<CameraData> cameras;
    for (uint64_t i = 0; i < count; ++i) {
        CameraData camera;
        camera.cameraId = readValue<int>(file, fileName);
        const ModelLayout layout = modelLayout(readValue<int>(file, fileName));
        camera.width = static_cast<int>(readValue<uint64_t>(file, fileName));
        camera.height = static_cast<int>(readValue<uint64_t>(file, fileName));
        const double focalX = readValue<double>(file, fileName);
        const double focalY = layout.hasFy ? readValue<double>(file, fileName) : focalX;
        const double centerX = readValue<double>(file, fileName);
        const double centerY = readValue<double>(file, fileName);
        for (int e = 0; e < layout.extraCount; ++e) {
            readValue<double>(file, fileName);
        }
        // gsTools stores the intrinsics as float values in a double vector.
        camera.focalX = static_cast<float>(focalX);
        camera.focalY = static_cast<float>(focalY);
        camera.centerX = static_cast<float>(centerX);
        camera.centerY = static_cast<float>(centerY);
        cameras.push_back(camera);
    }
    return cameras;
}

}  // anonymous namespace

std::vector<View> readColmap(const std::string& sparseDir) {
    const std::vector<CameraData> cameras = readCameras(sparseDir + "/cameras.bin");
    const std::string fileName = sparseDir + "/images.bin";
    std::ifstream file(fileName, std::ios::binary);
    if (!file) {
        throw std::runtime_error("readColmap: cannot open " + fileName);
    }
    const auto count = readValue<uint64_t>(file, fileName);
    std::vector<View> views;
    views.reserve(count);
    for (uint64_t i = 0; i < count; ++i) {
        View view;
        view.imageId = readValue<int>(file, fileName);
        const auto qw = readValue<double>(file, fileName);
        const auto qx = readValue<double>(file, fileName);
        const auto qy = readValue<double>(file, fileName);
        const auto qz = readValue<double>(file, fileName);
        const auto tx = readValue<double>(file, fileName);
        const auto ty = readValue<double>(file, fileName);
        const auto tz = readValue<double>(file, fileName);
        view.cameraId = readValue<int>(file, fileName);
        view.name = readString(file, fileName);
        const auto points2D = readValue<uint64_t>(file, fileName);
        file.seekg(static_cast<std::streamoff>(points2D * (2 * sizeof(double) + sizeof(int64_t))), std::ios::cur);

        // As gsTools: camera centre -R^T t, with t converted to float (glm::vec3) before the double product.
        const glm::dquat quaternion(qw, qx, qy, qz);
        const glm::dvec3 position =
            -(glm::transpose(glm::mat3_cast(quaternion)) * glm::dvec3(glm::vec3(static_cast<float>(tx), static_cast<float>(ty), static_cast<float>(tz))));
        view.position = {position.x, position.y, position.z};
        view.quaternion = {qw, qx, qy, qz};

        bool found = false;
        for (const CameraData& camera : cameras) {
            if (camera.cameraId == view.cameraId) {
                view.focal = {camera.focalX, camera.focalY};
                view.width = camera.width;
                view.height = camera.height;
                view.center = {camera.centerX, camera.centerY};
                found = true;
                break;
            }
        }
        if (!found) {
            throw std::runtime_error("readColmap: camera " + std::to_string(view.cameraId) + " of image " + view.name + " not in " +
                                     sparseDir + "/cameras.bin");
        }
        views.push_back(std::move(view));
    }
    if (views.empty()) {
        throw std::runtime_error("readColmap: no image in " + fileName);
    }
    return views;
}

}  // namespace uvgimportance
