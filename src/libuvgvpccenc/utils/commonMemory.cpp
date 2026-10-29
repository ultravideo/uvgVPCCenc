/*****************************************************************************
 * This file is part of uvgVPCCenc V-PCC encoder.
 *
 * Copyright (c) 2024, Tampere University, ITU/ISO/IEC, project contributors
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

/// \file Library common memory related operations.


#include "commonMemory.hpp"

namespace uvgvpcc_enc {

// lf: Use leaky singleton to ensure the CommonMemory instance is not destroy before any GOF is used.
CommonMemory& CommonMemory::get() {
    static CommonMemory* instance = new CommonMemory();
    return *instance;
}

void CommonMemory::clearGofMaps(const size_t& gofId) {
    std::lock_guard<std::mutex> lock(mapMutex);

    auto eraseFromMap = [&gofId](auto& map, const char* mapName) {
        auto it = map.find(gofId);
        assert(it != map.end() && (std::string("Try to clear a gof map '") + mapName +
               "' but the gofId key does not exist: " + std::to_string(gofId) + "\n").c_str());
        map.erase(it);
    };

    eraseFromMap(mapFrameVoxChildIdToVoxParentIds, "mapFrameVoxChildIdToVoxParentIds");
    eraseFromMap(mapFrameParentPointsIndexInPGs,   "mapFrameParentPointsIndexInPGs");
    eraseFromMap(mapFrameADJList4PSs,              "mapFrameADJList4PSs");
    eraseFromMap(mapFrameRSvoxAttributeLists,      "mapFrameRSvoxAttributeLists");
    eraseFromMap(mapFrameVoxListInRSVoxelss,       "mapFrameVoxListInRSVoxelss");

    eraseFromMap(mapFrameVoxelizedPointsGeometry,"mapFrameVoxelizedPointsGeometry");
    eraseFromMap(mapFramePointsIdToVoxelId,      "mapFramePointsIdToVoxelId");
    eraseFromMap(mapFrameVoxelsPPIs,             "mapFrameVoxelsPPIs");
    eraseFromMap(mapFramePointsPPIs,             "mapFramePointsPPIs");

    eraseFromMap(mapFramePatches,           "mapFramePatches");
    eraseFromMap(mapFrameOccupancyMaps, "mapFrameOccupancyMaps");
    if (mapFrameOccupancyMapsColor.contains(gofId)) {
    eraseFromMap(mapFrameOccupancyMapsColor, "mapFrameOccupancyMapsColor");
    }
    eraseFromMap(mapFrameOccupancyMapsDS,   "mapFrameOccupancyMapsDS");
    eraseFromMap(mapFrameGeometryMapsL1,    "mapFrameGeometryMapsL1");
    eraseFromMap(mapFrameGeometryMapsL2,    "mapFrameGeometryMapsL2");
    eraseFromMap(mapFrameAttributeMapsL1,   "mapFrameAttributeMapsL1");
    eraseFromMap(mapFrameAttributeMapsL2,   "mapFrameAttributeMapsL2");
}


}  // namespace uvgvpcc_enc
