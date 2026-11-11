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
///
/// \section patchGenerationNaming Points, voxels and rsVoxels
/// Four different "voxelizations" appear between the input file and the patches. They must not be confused:
/// 1. The input sequences are already voxelized: their coordinates are integers on geoBitDepthInput bits (the vox9, vox10 and vox11
///    sequences for example).
/// 2. uvgFormat can voxelize the loaded geometry (enableVoxelization, voxelMin, voxelMax), mostly for Gaussian splats, possibly for point
///    clouds with real coordinates. Its output is the input of the encoder.
/// 3. The patch generation can lower the geometry precision by geoBitDepthShiftVoxel bits (this step also exists in TMC2, where the CTC
///    do not use it). The points sharing the same coarse coordinates form one voxel. Without this step (geoBitDepthShiftVoxel = 0), each
///    voxel is one point.
/// 4. The refine segmentation groups the voxels into a coarser grid, geoBitDepthShiftRS bits below the input precision. Each cell of this
///    grid is an rsVoxel. The rsVoxels only drive the classification and the neighborhood scores of the refine segmentation: the PPIs stay
///    attached to the voxels.
///
/// Steps 3 and 4 are not voxelizations of the output geometry, but mappings: point to voxel (pointsIdToVoxelId) and voxel to rsVoxel
/// (voxelsInRSVoxels) to attribute the PPIs on fewer elements, then voxel to point to give each point the PPI of its voxel. The patches
/// are built from the points.
///
/// Where the voxel to point mapping happens depends on the patch segmentation:
/// - TMC2, and uvgVPCCenc with useLPS=false: the voxel to point mapping is done before the patch segmentation. The connected components
///   are formed by propagation between points sharing the same PPI.
/// - LPS (useLPS=true): the first connected components are formed at the voxel level by rsVoxelBasedConnectedComponentsCreation, which
///   propagates the PPIs over the rsVoxels and uses their classification (from SBPA or from the reference refine segmentation): the
///   voxels of an rsVoxel with a uniform PPI join the connected component together, those of an M_DIRECT_EDGE rsVoxel one by one.
///   connectedComponentsFilling then maps the voxels to their points. The recursive part of patchCreationLPS, which forms new connected
///   components from the points left out of a patch (pointBasedConnectedComponentsCreation), works at the point level.
///
/// Naming rule in the patch generation:
/// - points: the input points of the encoder (after steps 1 and 2);
/// - voxels: the voxels of step 3, which are the points themselves when geoBitDepthShiftVoxel is 0;
/// - rsVoxels: the cells of step 4.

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
                    const std::vector<uvgutils::VectorN<uvgvpcc_enc::typeGeometryInput, 3>>& voxelsGeometry,
                    const std::vector<std::vector<size_t>>& voxelsNNList);

   void orientNormals(std::vector<uvgutils::VectorN<double, 3>>& normals,
                   const std::vector<uvgutils::VectorN<uvgvpcc_enc::typeGeometryInput, 3>>& voxelsGeometry,
                   const std::vector<std::vector<size_t>>& voxelsNNList);


   // PPI Segmentation 
      // Normal-Based
   void initialSegmentation(std::vector<size_t>& voxelsPPIs, const std::vector<uvgutils::VectorN<double, 3>>& voxelsNormals, 
                             const std::vector<uvgutils::VectorN<uvgvpcc_enc::typeGeometryInput, 3>>& voxelsGeometry,const size_t& frameId);
    

   // For Normal-based with and without LPS
   template<typename keyType>
   void refineSegmentation(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,std::vector<size_t>& voxelsPPIs, const std::vector<uvgutils::VectorN<double, 3>>& voxelsNormals, 
                            const std::vector<uvgutils::VectorN<uvgvpcc_enc::typeGeometryInput, 3>>& voxelsGeometry, const size_t& frameId);


      // Slice-Based
   template<typename indexType>
   void childPPIAttribution(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,
                            const std::vector<indexType>& childToParentX,
                            const std::vector<indexType>& childToParentY,
                            const std::vector<indexType>& childToParentZ,
                            std::vector<size_t>& voxelsPPIs);

   template<typename indexType>
   void sliceBasedPPIAttribution(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,const std::vector<uvgutils::VectorN<uvgvpcc_enc::typeGeometryInput, 3>>& voxelsGeometry, std::vector<size_t>& voxelsPPIs);


   // For SBPA with LPS
   template<typename keyType>
   void refineSegmentation_SBPA(std::vector<size_t>& voxelsPPIs,
                                       const std::vector<bool>& voxelsHaveUnitNormal,
                                       const std::vector<uvgutils::VectorN<typeGeometryInput, 3>>& voxelsGeometry,
                                       const size_t& frameId);

   // Patch segmentation
   template<typename keyType>
   void patchSegmentation(const std::vector<size_t>& pointsPPIs);

   template <typename keyType, bool isFastPreset>
   inline void rsVoxelBasedConnectedComponentsCreation(const std::vector<size_t>& voxelsPPIs,
                                      size_t& CCidx,
                                      std::vector<size_t>& voxelIdToCCId,
                                      std::vector<size_t>& sharedFifo,
                                      const std::vector<size_t>& parentVoxelIdToVoxelId,std::vector<size_t>& ccToPPI);

   void connectedComponentsFilling(std::vector<ConnectedComponent>& connectedComponents, const std::vector<typeVoxelId>& pointsIdToVoxelId, const std::vector<size_t>& voxelIdToCCId, const std::vector<size_t>& voxelsPPIs, const size_t pointCount, const bool useFastSBPA, const bool useVoxelization, const bool discardInternalVoxels);

   template<typename keyType>
   void patchSegmentationLPS(const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame,const std::vector<size_t>& voxelsPPIs, const std::vector<typeVoxelId>& pointsIdToVoxelId, const bool useVoxelization);
   

   const std::shared_ptr<uvgvpcc_enc::FrameContext>& frame_;

};