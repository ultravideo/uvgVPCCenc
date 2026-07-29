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

/// \file Entry point for the whole patch generation process.

#pragma once

#include "utils/types.hpp"
#include "utils/types.hpp"
#include "utilsPatchGeneration.hpp"

class PatchGeneration {
   public:

   PatchGeneration(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frameInput);

   // Main function called by the job
   static void generateFramePatches(std::shared_ptr<uvgvpcc_enc::FrameContext> frameInput);
   
   private:
   // Normal-based 
   void computeNormals(std::vector<uvgutils::VectorN<double, 3>>& normals,
                    const std::vector<uvgutils::VectorN<uvgvpcc_enc::typeGeometryInput, 3>>& pointsGeometry,
                    const std::vector<std::vector<size_t>>& pointsNNList);

   void orientNormals(std::vector<uvgutils::VectorN<double, 3>>& normals,
                   const std::vector<uvgutils::VectorN<uvgvpcc_enc::typeGeometryInput, 3>>& pointsGeometry,
                   const std::vector<std::vector<size_t>>& pointsNNList);


   // PPI Segmentation 
      // Normal-Based
   void initialSegmentation(std::vector<size_t>& pointsPPIs, const std::vector<uvgutils::VectorN<double, 3>>& pointsNormals, 
                             const std::vector<uvgutils::VectorN<uvgvpcc_enc::typeGeometryInput, 3>>& pointsGeometry,const size_t& frameId);
    
   template<typename keyType>
   void refineSegmentation(std::vector<size_t>& pointsPPIs, const std::vector<uvgutils::VectorN<double, 3>>& pointsNormals, 
                            const std::vector<uvgutils::VectorN<uvgvpcc_enc::typeGeometryInput, 3>>& pointsGeometry, const size_t& frameId);


      // Slice-Based
   template<typename indexType>
   void ppiAssignationSlicing(const std::vector<uvgutils::VectorN<uvgvpcc_enc::typeGeometryInput, 3>>& pointsGeometry, std::vector<size_t>& pointPPIs);

   template<typename indexType>
   void childPPIAttribution_NewPS(const robin_hood::unordered_map<indexType, size_t>& childToParentX,
                                  const robin_hood::unordered_map<indexType, size_t>& childToParentY,
                                  const robin_hood::unordered_map<indexType, size_t>& childToParentZ, 
                                  std::vector<size_t>& pointPPIs);

   template<typename indexType>
   void ppiAssignationSlicing_NewPS(const std::vector<uvgutils::VectorN<uvgvpcc_enc::typeGeometryInput, 3>>& pointsGeometry, std::vector<size_t>& pointPPIs);

   
   template<typename keyType>
   void refineSegmentation_NewRS(std::vector<size_t>& pointsPPIs,
                                      const std::vector<bool>& normalExists,
                                      const std::vector<uvgutils::VectorN<uvgvpcc_enc::typeGeometryInput, 3>>& pointsGeometry,
                                      const size_t& frameId);

   template<typename keyType>
   void refineSegmentation_NewRS_NewPS(std::vector<size_t>& pointsPPIs,
                                       const std::vector<bool>& normalExists,
                                       const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& pointsGeometry,
                                       const size_t& frameId);

   // Patch segmentation
   template<typename keyType>
   void patchSegmentation(const std::vector<size_t>& pointsPPIs);

   template <typename keyType, bool isFastPreset>
   inline void createConnectedComponents_NewPS(const std::vector<size_t>& voxelsPPIs,
                                      std::vector<ConnectedComponent>& connectedComponents,
                                      std::vector<size_t>& vox2CC,
                                      std::vector<size_t>& sharedFifo,
                                      const std::vector<size_t>& parentPointIndexInPG);

   template<typename keyType>
   void patchSegmentation_NewPS(const std::vector<size_t>& pointsPPIs, const std::vector<size_t>& voxelsPPIs, const std::vector<size_t>& pointsIdToVoxelId);
   

   const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame_;
   std::vector<size_t> voxChildIdToVoxParentId_;        // Slicing --> PS       // Fast only
   std::vector<size_t> parentPointsIndexInPG_;          // Slicing --> PS       // Fast only
   std::vector<std::vector<size_t>> ADJList4PS_;        // RS --> PS            // Fast & Slow
   std::vector<VoxelAttribute> RSvoxAttributeList_;     // RS --> PS            // Fast & Slow
   std::vector<std::vector<size_t>> voxListInRSVoxels_; // RS --> PS            // Fast & Slow
};