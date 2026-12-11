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

/// \file Library parameters related operations.

#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "uvgutils/utils.hpp"


namespace uvgvpcc_enc {

enum class PresetName {
    Ultrafast,
    Veryfast,
    Fast,
    Medium,
    Slow,
    Veryslow,
    Placebo,
    LosslessFast,
    LosslessSlow
};

inline constexpr std::array<std::pair<std::string_view, PresetName>, 9> presetNameTable{{
    {"ultrafast", PresetName::Ultrafast}, {"veryfast", PresetName::Veryfast},
    {"fast", PresetName::Fast},           {"medium", PresetName::Medium},
    {"slow", PresetName::Slow},           {"veryslow", PresetName::Veryslow},
    {"placebo", PresetName::Placebo},
    {"losslessFast", PresetName::LosslessFast}, {"losslessSlow", PresetName::LosslessSlow},
}};

/// The lossless presets: the occupancy map is not downscaled, the geometry and attribute videos are lossless and every point is coded
/// in a patch (useLosslessPS).
constexpr bool isLosslessPreset(PresetName p) { return p == PresetName::LosslessFast || p == PresetName::LosslessSlow; }

constexpr std::string_view toStringView(PresetName p) {
    for (const auto& [name, value] : presetNameTable) if (value == p) return name;
    return "unknown";
}

inline std::string toString(PresetName presetName) {
    return std::string(toStringView(presetName));
}

enum class Mode { AI, RA, LD };

inline constexpr std::array<std::pair<std::string_view, Mode>, 3> modeTable{{
    {"AI", Mode::AI},
    {"RA", Mode::RA},
    {"LD", Mode::LD},
}};

constexpr std::string_view toStringView(Mode m) {
    for (const auto& [name, value] : modeTable) if (value == m) return name;
    return "unknown";
}

inline std::string toString(Mode mode) {
    return std::string(toStringView(mode));
}

enum class AttributeBgFill { None, PatchExtension, BBPE, PushPull };

inline constexpr std::array<std::pair<std::string_view, AttributeBgFill>, 4> attributeBgFillTable{{
    {"none", AttributeBgFill::None},
    {"patchExtension", AttributeBgFill::PatchExtension},
    {"bbpe", AttributeBgFill::BBPE},
    {"pushPull", AttributeBgFill::PushPull},
}};

inline std::ostream& operator<<(std::ostream& os, PresetName presetName) {
    return os << toStringView(presetName);
}

// Configuration of the encoder, only const variable //
// Value here are default values non defined in presets. It is strongly NON-recommended to modify the values here. Use 'setParameter' or
// 'setParameters' function in the application instead.
//
// A field with a TMC2 equivalent names the TMC2 command-line parameter (PCCEncoderParameters.cpp) and, when relevant, its CTC value
// (cfg/common/ctc-common.cfg, cfg/condition, cfg/rate, cfg/sequence).
struct Parameters {
    // ___ General parameters __ //
    /// Bit depth of the input geometry coordinates (voxel size of the input, e.g. 10 for vox10). Selects the voxel overlay of the presets.
    /// TMC2 equivalent: geometry3dCoordinatesBitdepth (CTC 10 or 11 from the sequence cfg). Signalled like TMC2:
    /// gi_geometry_3d_coordinates_bit_depth_minus1 = geoBitDepthInput.
    size_t geoBitDepthInput; // number of bit used to store the input point cloud geometry coordinates
    /// Encoder preset (ultrafast to veryslow, placebo, losslessFast, losslessSlow), applied before the user parameters.
    PresetName presetName;
    /// Encoding mode (AI, RA or LD, RA by default), applied with the preset after the voxel overlay: it sets the 2D encoding modes and the
    /// patch packing across frames.
    Mode mode;
    /// Thread budget, split between the point cloud part (nbThreadPCPart) and the 2D encoders.
    /// TMC2 equivalent: nbThread.
    size_t nbThreads = 0;            // Thread budget of uvgVPCCenc. 0 means the actual number of detected threads
    /// Number of threads of the job queue (patch generation, packing, map generation).
    size_t nbThreadPCPart = 0;       // 0 means half of nbThreads (at least 1)
    /// Maximum number of frames in flight in the pipeline (semaphore). Must be >= sizeGOF.
    size_t maxConcurrentFrames = 0;  // 0 means the actual value is set to the max(nbThreads,sizeGOF)
    /// Two geometry and attribute maps (near and far layers) per frame instead of one.
    /// TMC2 equivalent: mapCountMinus1: doubleLayer = true is mapCountMinus1 = 1 (the CTC value).
    bool doubleLayer = true;
    std::string logLevel = "INFO";
    bool errorsAreFatal = true;
    
    // ___ Debug parameters ___ //
    /// Closest TMC2 equivalent: keepIntermediateFiles.
    bool exportIntermediateFiles = false;
    bool exportStatistics = false;
    bool intermediateFilesDirTimeStamp = true;
    std::string intermediateFilesDir;
    bool timerLog = false;  // Write the ready, start and end times of every job to jobTimeline.csv (intermediateFilesDir)
    
    // ___ Activate or not some features ___ //
    /// Experimental low-delay V3C output (writeV3cLdUnits), needs encoderInfoSEI. Not decodable by TMC2.
    /// TMC2 lowDelayEncoding is unrelated (a patch packing option).
    bool lowDelayBitstream = false;
    bool singleParamSets = false;  // Send VPS, ASPS, AFPS only in the first GOF. Refused by verifyConfig (see there)
    
    /// Number of frames per GOF: one VPS/atlas sequence and one 2D encoder instance per GOF. At most MAX_GOF_SIZE (16).
    /// TMC2 equivalent: groupOfFramesSize (CTC 32).
    size_t sizeGOF;
    
    // ___ Voxelization ___ //       (grid-based segmentation)
    /// Voxelization before the PPI attribution: the points sharing the same coordinates >> geoBitDepthShiftVoxel form one voxel.
    /// TMC2 equivalent: gridBasedSegmentation + voxelDimensionGridBasedSegmentation (off in the CTC).
    /// Differences from TMC2: uvg gives a bit shift (voxel edge = 2^shift), TMC2 gives the voxel edge length; 0 disables it in uvg. The
    /// voxel index uses floor division (coordinate >> shift), TMC2 rounds to the nearest voxel ((coordinate + voxDim / 2) >> shift).
    size_t geoBitDepthShiftVoxel;  // number of bit to substract from the geoBitDepthInput to obtain the voxelized geometry bit depth. 

    


    // ___ Refine segmentation  ___  //    (fast grid-based refine segmentation)
    /// Size of the refine segmentation grid: an rsVoxel groups the voxels sharing the same coordinates >> geoBitDepthShiftRS.
    /// TMC2 equivalent: voxelDimensionRefineSegmentation (CTC 4, i.e. a shift of 2).
    /// Differences from TMC2: uvg gives a bit shift relative to the input coordinates, TMC2 the cell edge length. The rsVoxel index uses
    /// floor division (coordinate >> shift), TMC2 rounds to the nearest cell ((coordinate + voxDim / 2) >> shift).
    size_t geoBitDepthShiftRS;  // number of bit to substract from the geoBitDepthInput to obtain the refine segmentation geometry bit depth. 
    
    /// Slice-based PPI attribution (SBPA) instead of the normal-based path (kNN, normals, orientation, initial segmentation, refinement).
    /// Replaces the TMC2 PCCNormalsGenerator3::compute, initialSegmentation and refineSegmentationGridBased.
    bool useSBPA = true;
    /// SBPA only: also refine the PPIs of the voxels inside the point cloud, not only those found by the slices.
    bool applyRSOnInternalVoxels = false;
    /// SBPA only: internal voxels (no PPI from the slices) are not projected.
    bool discardInternalVoxels = false;
    /// Neighbourhood of an rsVoxel in the refine segmentation: the rsVoxels at a squared distance <= value (1 = 6 face neighbours,
    /// maximum 9). The rsVoxel itself is not part of its neighbourhood.
    /// TMC2 equivalent: searchRadiusRefineSegmentation (CTC 192) with maxNNCountRefineSegmentation (CTC 1024).
    /// Differences from TMC2: TMC2 searches a squared radius of searchRadius >> log2(voxDim) (48 rsVoxel units with the CTC) with a
    /// kd-tree, includes the cell itself, and stops adding neighbours once their point count reaches maxNNCount; uvg has no count cap.
    size_t refineSegmentationMaxNNVoxelDistanceLUT;
    /// Weight of the neighbourhood score against the normal score in the refine segmentation: weight = lambda / neighbour count.
    /// TMC2 equivalent: lambdaRefineSegmentation (CTC 3).
    /// Differences from TMC2: the count is the number of voxels of the neighbouring rsVoxels (TMC2: points of the neighbouring cells,
    /// the cell itself included).
    double refineSegmentationLambda;
    /// Number of iterations of the refine segmentation.
    /// TMC2 equivalent: iterationCountRefineSegmentation (10 in ctc-common.cfg, 50 or 20 in some sequence cfgs).
    size_t refineSegmentationIterationCount;
    /// Neighbourhood used to mark indirect edge rsVoxels (IDEV): squared distance, as refineSegmentationMaxNNVoxelDistanceLUT (1 = 6 face
    /// neighbours).
    /// Closest TMC2 equivalent: idvSearchRange, hard-coded to (voxDim >= 4 ? 1 : 2) in refineSegmentationGridBased, a cube (Chebyshev)
    /// range: 26 neighbours with the CTC voxDim 4.
    size_t refineSegmentationIDEVDist;

    // ___ Patch generation ___ //   (patch segmentation)

    /// Flips the projection mode of every patch. With the TMC2 projection mode (fixed by the PPI), the near and far layers are in the
    /// wrong order as seen from outside the object. In practical encoding this gives a strong subjective quality degradation in complex
    /// parts such as the hands. It is not visible at TMC2 high-end rates, and 3D metrics such as PCQM do not capture it. uvgVPCCenc
    /// flips the projection mode when swapPPI is true (default).
    bool swapPPI = true; // swapPPI allows the Patch segmentation to create the 1st layer as the external hull of the point cloud
                         // When enabled, the projection mode is reversed :
                            // swapPPI = false : PPI(0,1,2) -> ProjectionMode = 0
                            //                   PPI(3,4,5) -> ProjectionMode = 1
                            // swapPPI = true  : PPI(0,1,2) -> ProjectionMode = 1
                            //                   PPI(3,4,5) -> ProjectionMode = 0
                         // The PPI value is modulated (+3 % 6) in the bistsream to have the correct Projection Mode in the decoder

    /// Lossless patch segmentation: every point not projected is fed back as a candidate for a new patch, no seed rejection.
    /// TMC2 lossless cfgs (ctc-common-lossless-geometry*.cfg) send the remaining points in a raw points patch (rawPointsPatch 1) instead.
    bool useLosslessPS = false;      // used in both PS and LPS

    /// Connectivity of the point-level connected component propagation. True squared distance (inclusive) in the
    /// adjacentPointsSearchFlatOffsets LUT: 1 = 6 face neighbours, 0 = no neighbour.
    /// Closest TMC2 equivalent: maxNNCountPatchSegmentation (CTC 16).
    /// Differences from TMC2: TMC2 links each point to its maxNNCountPatchSegmentation nearest neighbours (kd-tree, no distance limit);
    /// uvg links the points at a squared distance <= PSMaxPropagationDistance on the integer grid.
    size_t PSMaxPropagationDistance; // used in  both PS and LPS
     
    /// LPS patch segmentation (VB3C + FPC + NAP filter) instead of the TMC2-like point-level segmentation.
    /// Replaces the connected component extraction and patch creation of the TMC2 PCCPatchSegmenter3::segmentPatches.
    bool useLPS = true;
    /// LPS: minimum NAP value (area / perimeter ratio times point count) for a connected component to become a patch.
    /// Closest TMC2 equivalent: minPointCountPerCCPatchSegmentation.
    size_t LPSminNAPValuePerCC;      // used only in LPS
    /// LPS: scaling of LPSminNAPValuePerCC with the input voxel size (set by the voxel overlay of the presets).
    double LPSNAPValueFactorGeoBitDepthInput;     // used only in LPS
    /// LPS: rsVoxel neighbourhood of the voxel-based connected components: squared distance, as
    /// refineSegmentationMaxNNVoxelDistanceLUT (1 = 6 face neighbours).
    size_t LPSRSVoxelDistancePropagation = 1; // used only in LPS
    /// Initial capacity of the point list of a connected component (memory only).
    size_t reserveCountCC = 64;      // used in both PS and LPS

    /// Depth filter of the near layer: a pixel is dropped when |depth - depth peak of its peakPerBlockBlockSize block| > value
    /// (exclusive). Used in PS and LPS.
    /// Closest TMC2 equivalent: the same test with a hard-coded 32 (tmp_a > 32) in PCCPatchSegmenter3::segmentPatches.
    size_t distanceFiltering = 32; 
    /// Block size of the depth filter above, in pixels.
    /// Must not exceed occupancyMapDSResolution.
    /// Closest TMC2 equivalent: occupancyResolution (CTC 16), the block size of the TMC2 peakPerBlock.
    size_t peakPerBlockBlockSize = 2; // peak per block filtering size (1 means deactivated) (separate nearby patch)

    // ___ Patch packing ___ //
    /// Width of the maps, in pixels. The width is constant, the height grows to fit the patches.
    /// TMC2 equivalent: minimumImageWidth (1280 in ctc-common.cfg). TMC2 also keeps the width constant and grows the height; it widens
    /// the canvas only when a patch is wider than it.
    size_t mapWidth;
    /// Height of the maps in pixels; a minimum when dynamicMapHeight is true.
    /// TMC2 equivalent: minimumImageHeight (1280 in ctc-common.cfg).
    size_t minimumMapHeight;
    // Kvazaar codes the CTU rows of a picture in parallel (wavefront parallel processing, on by default), with 64x64 CTUs, so the picture
    // height bounds the number of busy threads per picture. Advice from Joose, not measured here: a constant height of 64 times the
    // number of threads would suit Kvazaar best.
    
    /// Inter-frame patch packing: patches matched with the previous frame of the GOF are packed at consistent positions (P frames).
    /// Set by mode (RA = true, AI and LD = false: packing a GOF needs its future frames, so LD packs each frame on its own).
    /// TMC2 equivalent: globalPatchAllocation (CTC RA 1, AI 0) together with constrainedPack (CTC AI 0).
    bool interPatchPacking;
    /// Patch matching between frames: a patch matches the previous-frame patch of highest IoU if that IoU > value (exclusive).
    /// Closest TMC2 equivalent: thresholdIOU, hard-coded to 0.2 with the same strict test (PCCEncoder.cpp patch matching).
    double gpaTresholdIoU = 0.3;  // global patch allocation threshold for the intersection over union process
    /// A patch matched with a patch of the previous frame first tries the position and orientation of that patch, and is coded as an inter
    /// patch (P atlas frames). With interPatchPacking, this applies to the patches outside the chains spanning the GOF; without it, each frame
    /// is packed after the previous frame of its GOF.
    /// TMC2 equivalent: constrainedPack (default 1; CTC AI 0), also applied in RA to the patches outside the global patches.
    bool constrainedPatchPacking = false;

    // ___ Map generation ___ //
    /// Initial value of the unoccupied attribute map pixels (before the background fill).
    size_t mapGenerationBackgroundValueAttribute = 128;
    /// Value of the unoccupied geometry map pixels before the geometry background fill.
    size_t mapGenerationBackgroundValueGeometry = 128;
    /// Background fill of the attribute maps: none, patchExtension, bbpe or pushPull. bbpe (block-based padding) fills the unoccupied
    /// pixels of the occupied blocks of blockSizeBBPE pixels by breadth-first 4-neighbour averaging and leaves the empty blocks untouched.
    /// TMC2 equivalent: attributeBGFill. patchExtension follows TMC2 dilate (attributeBGFill 0), on blocks of occupancyMapDSResolution
    /// pixels instead of occupancyResolution: a mean dilation of the partially occupied blocks (4-neighbour mean, ring by ring) and a copy
    /// of the left column or top row into the empty blocks; pushPull follows TMC2 dilateSmoothedPushPull (attributeBGFill 1, the lossy CTC value). The
    /// TMC2 lossless cfgs use attributeBGFill 3 (no padding).
    AttributeBgFill attributeBgFill = AttributeBgFill::BBPE;
    /// BBPE block size in pixels.
    size_t blockSizeBBPE = 0;       // 0 means an automatic selection based on the chosen rate (BBPE+)
    /// RGB to YUV420 conversion of the attribute maps computed per 2x2 block ("Direct") instead of a full-frame filtered downsampling.
    /// When false, the conversion reproduces the TMC2 internal converter (PCCInternalColorConverter, DF_GS chroma filter), which TMC2
    /// uses when colorSpaceConversionPath is empty; otherwise TMC2 calls HDRTools with colorSpaceConversionConfig.
    bool useDirectAttributeMapConversion = true;
    /// Map height grows per GOF to fit the patches (multiple of the required alignment); false keeps minimumMapHeight and discards the
    /// patches that do not fit.
    /// TMC2 packFlexible always doubles its canvas height when a patch does not fit, then keeps the used height.
    bool dynamicMapHeight = true;
    /// Double layer only: after the background filling, the pixels that the decoder does not reconstruct (unoccupied in the downscaled
    /// occupancy map) take the same value in both layers, the rounded mean of the two layers, for the geometry and the attribute maps.
    /// The far layer is predicted from the near layer, so identical backgrounds cost nothing.
    /// Applied to the videos coded without the occupancy mask only, the background pixels of a masked video being not coded. Unless set
    /// by the application, it is turned on in double layer when the geometry or the attribute video is not masked.
    /// TMC2 equivalent: groupDilation (true in the CTC), dilateGroupGeometryVideo and the attribute group dilation, with the same
    /// (a + b + 1) >> 1 rule.
    bool groupDilation = false;
    
    // ___ 2D encoding parameters ___ //
    // Intra period of the 2D encoder in RA and LD modes, in video frames (ignored in AI mode). A new 2D encoder is created for each GOF, so
    // a value is effective only when smaller than the number of video frames of a GOF: sizeGOF for the occupancy map, and 2 * sizeGOF for
    // the geometry and attribute maps in double layer. 0 (default) means only the first frame of each GOF. Must be a multiple of
    // sizeGOP2DEncoding.
    /// Closest TMC2 equivalent: HM IntraPeriod in the cfg/hm files (-1 = only the first frame, in RA and LD).
    size_t intraFramePeriod = 0;
    /// Kvazaar encoder information SEI in the 2D bitstreams.
    bool encoderInfoSEI = false;

    // Occupancy map
    /// 2D encoder of the occupancy video: Kvazaar or FFmpeg (occupancyFFmpeg).
    /// TMC2 equivalent: videoEncoderOccupancyCodecId (HM in the CTC).
    std::string occupancyEncoderName = "Kvazaar";
    /// Must be true (refused otherwise).
    /// Closest TMC2 equivalent: the CTC occupancy HM cfgs, which are lossless (TransquantBypassEnable 1, CostMode
    /// sequence_level_lossless).
    bool occupancyEncodingIsLossless = true;
    /// Set by mode. AI: intra only; RA and LD: low-delay structure (fixed Kvazaar GOP lp-g8d4t1, sizeGOP2DEncoding is not used).
    /// TMC2 equivalent: occupancyMapConfig (CTC AI hm/ctc-hm-occupancy-map-ai-main10.cfg, RA and LD hm/ctc-hm-occupancy-map-ld-main10.cfg).
    std::string occupancyEncodingMode;
    /// Only YUV420 is accepted.
    std::string occupancyEncodingFormat = "YUV420";
    size_t occupancyEncodingNbThread =
        0;  // 0 by default means that this variable will have for value during execution a third of nbThreads (rounded up)
    /// Occupancy map downscaling factor (precision), in pixels per occupancy sample: 1, 2 or 4. Set by the third value of rate. Not a QP.
    /// TMC2 equivalent: occupancyPrecision (CTC 4 for r1-r4, 2 for r5, 1 in lossless).
    size_t occupancyMapDSResolution;  // 'Rate' or 'qp' for the occupancy map (downscalling factor)
    /// Kvazaar preset.
    std::string occupancyEncodingPreset;
    /// The FFmpeg command line of the occupancy video, used when occupancyEncoderName is FFmpeg (build option ENABLE_FFMPEG): the encoder and
    /// its options in the syntax of the ffmpeg tool, for example "-c:v libx265 -preset medium -x265-params qp=32". It sets every 2D
    /// encoding setting of the video except the picture size and format, the threads and the GOP structure. See the README.
    /// The occupancy video must be lossless: the command line is not checked, a lossy occupancy video adds and removes points.
    std::string occupancyFFmpeg;

    // Geometry map
    /// 2D encoder of the geometry video: Kvazaar or FFmpeg (geometryFFmpeg).
    /// TMC2 equivalent: videoEncoderGeometryCodecId (HM in the CTC).
    std::string geometryEncoderName = "Kvazaar";
    /// Lossless 2D encoding of the geometry maps.
    /// Closest TMC2 equivalent: the lossless HM cfgs (cfg/hm, file names containing 'lossless').
    bool geometryEncodingIsLossless = false;
    /// Set by mode. AI: I/P pairs in double layer (period 2, gop 0), intra only otherwise; RA: hierarchical GOP of sizeGOP2DEncoding;
    /// LD: low-delay GOP (each near layer refers to the previous near layer, each far layer to its own near layer in double layer; a P chain
    /// otherwise). In lossy coding, the QP of each picture follows the CTC HM configurations of TMC2 (setCtcPictureQps, encoderKvazaar.cpp).
    /// TMC2 equivalent: geometryConfig (CTC AI hm/ctc-hm-geometry-ai.cfg, RA hm/ctc-hm-geometry-ra.cfg, LD hm/ctc-hm-geometry-ld.cfg).
    std::string geometryEncodingMode;
    /// Only YUV420 is accepted.
    std::string geometryEncodingFormat = "YUV420";
    size_t geometryEncodingNbThread =
        0;  // 0 by default means that this variable will have for value during execution a third of nbThreads (rounded up)
    /// Set by the first value of rate.
    /// TMC2 equivalent: geometryQP (CTC r1-r5: 32, 28, 24, 20, 16).
    size_t geometryEncodingQp;
    /// Kvazaar preset.
    std::string geometryEncodingPreset;
    /// Depths of the inter prediction blocks of the geometry video ("min-max", 0 for 64x64 to 3 for 8x8), the Kvazaar option
    /// pu-depth-inter, instead of the value of the Kvazaar preset; empty keeps the preset value.
    /// Why the geometry only: a geometry map is a depth that is smooth inside a patch and jumps at the patch edges, unlike the textured
    /// attribute map. With rd 0 (the Kvazaar presets up to medium), Kvazaar chooses the partitions from SATD and a coarse bit estimate,
    /// which picks 8x8 inter blocks on the geometry where larger blocks code it with fewer bits at the same quality; stopping at 16x16
    /// makes the geometry video cheaper, the reconstruction better and the encoding faster. On the attribute video the 8x8 inter blocks
    /// are worth their cost, and with rd 1 and above (slow, veryslow) the rate-distortion decision already avoids the useless ones, so
    /// neither needs this limit.
    std::string geometryEncodingPuDepthInter;
    /// Bit depth at which Kvazaar codes the geometry video (8 or 10), signalled in the HEVC SPS: the prediction and the reconstruction
    /// run at this bit depth. The geometry maps stay 8-bit (V3C nominal 2D bit depth 8): their samples are scaled to this bit depth
    /// at the Kvazaar input, as HM does from InputBitDepth 8 to InternalBitDepth; the VPS signals this alignment (gi_geometry_msb_align_flag).
    /// TMC2 equivalent: InternalBitDepth of the HM configuration (CTC: 10).
    size_t geometryEncodingBitDepth = 8;
    /// The FFmpeg command line of the geometry video, used when geometryEncoderName is FFmpeg (build option ENABLE_FFMPEG): the encoder and
    /// its options in the syntax of the ffmpeg tool, for example "-c:v libx265 -preset medium -x265-params qp=32". It sets every 2D
    /// encoding setting of the video except the picture size and format, the threads and the GOP structure. See the README.
    std::string geometryFFmpeg;

    // Attribute map
    /// 2D encoder of the attribute video: Kvazaar or FFmpeg (attributeFFmpeg).
    /// TMC2 equivalent: videoEncoderAttributeCodecId (HM in the CTC).
    std::string attributeEncoderName = "Kvazaar";
    /// Lossless 2D encoding of the attribute maps.
    /// Closest TMC2 equivalent: the lossless HM cfgs (cfg/hm, file names containing 'lossless').
    bool attributeEncodingIsLossless = false;
    /// Set by mode, same structures as geometryEncodingMode.
    /// TMC2 equivalent: attributeConfig (CTC AI hm/ctc-hm-attribute-ai.cfg, RA hm/ctc-hm-attribute-ra.cfg).
    std::string attributeEncodingMode;
    /// "YUV420": the RGB attribute maps are converted to YUV 4:2:0 (useDirectAttributeMapConversion).
    /// "RGB444": the attribute maps are coded in RGB 4:4:4, without colour conversion, the planes in the G, B, R order of HEVC for RGB
    /// video; with a lossless attribute video (attributeEncodingIsLossless), the colours are then decoded exactly. The VPS signals the
    /// HEVC444 codec group (ISO/IEC 23090-5 Annex A) for the three videos. Kvazaar masks only 4:2:0 and 4:0:0 videos: the attribute
    /// video is not masked (attributeMaskEncoding).
    /// TMC2 equivalent: attributeVideo444 (0 in the lossy CTC, 1 in the lossless cfgs: HM InputColourSpaceConvert RGBtoGBR, codec group
    /// HEVC444).
    std::string attributeEncodingFormat = "YUV420";
    size_t attributeEncodingNbThread =
        0;  // 0 by default means that this variable will have for value during execution a third of nbThreads (rounded up)
    /// Set by the second value of rate.
    /// TMC2 equivalent: attributeQP (CTC r1-r5: 42, 37, 32, 27, 22).
    size_t attributeEncodingQp;
    /// Kvazaar preset.
    std::string attributeEncodingPreset;
    /// Bit depth at which Kvazaar codes the attribute video (8 or 10), signalled in the HEVC SPS: the prediction and the reconstruction
    /// run at this bit depth. The attribute maps stay 8-bit (V3C nominal 2D bit depth 8): their samples are scaled to this bit depth
    /// at the Kvazaar input, as HM does from InputBitDepth 8 to InternalBitDepth; the VPS signals this alignment (ai_attribute_msb_align_flag).
    /// TMC2 equivalent: InternalBitDepth of the HM configuration (CTC: 10).
    size_t attributeEncodingBitDepth = 8;
    /// The FFmpeg command line of the attribute video, used when attributeEncoderName is FFmpeg (build option ENABLE_FFMPEG): the encoder and
    /// its options in the syntax of the ffmpeg tool, for example "-c:v libx265 -preset medium -x265-params qp=32". It sets every 2D
    /// encoding setting of the video except the picture size and format, the threads and the GOP structure. See the README.
    std::string attributeFFmpeg;

    // Use the occupancy map as a mask when Kvazaar encodes the geometry video, so that the pixels of unoccupied blocks do not affect any
    // encoding decision (kvz_picture::data_mask, a Kvazaar feature: refused for an FFmpeg video).
    bool geometryMaskEncoding = false;
    // Same for the attribute video. Kvazaar masks only 4:2:0 and 4:0:0 videos: refused with attributeEncodingFormat RGB444.
    bool attributeMaskEncoding = false;

    // Skip the background filling of the unoccupied blocks of the geometry maps. Only the empty pixels inside occupied blocks, which the
    // decoder reconstructs, are filled by the mean dilation (4-neighbour mean, ring by ring, inside the downscaled occupancy block).
    // Meant for geometryMaskEncoding, with which the encoder ignores the unoccupied blocks; without it, they are coded unfilled.
    bool geometryBypassBgFill = false;
    // Same for the attribute maps, whatever attributeBgFill is. Meant for attributeMaskEncoding.
    bool attributeBypassBgFill = false;

    // Residual Kvazaar codes for the masked pixels with geometryMaskEncoding or attributeMaskEncoding (Kvazaar --mask-residual): "pocs" makes the block cheap to
    // code, "mean" is the mean of the valid residual, "zero" is zero. Transform-skip and lossless blocks always use zero.
    std::string maskedResidual = "pocs";

    // ___ Bitstream generation ___ //
    bool displayBitstreamGenerationFps = false;

    // ___ Miscellaneous ___ //

    //// Normal computation (TMC2-based algorithm), not used by default ////
    /// Number of nearest neighbours of the normal estimation (PCA). Reference path only (useSBPA = false).
    /// TMC2 equivalent: nnNormalEstimation.
    size_t normalComputationKnnCount = 16;
    /// Maximum number of Jacobi iterations of the 3x3 covariance diagonalisation.
    /// Closest TMC2 equivalent: maxsteps, hard-coded to 24 in PCCDiagonalize (PCCMath.h).
    size_t normalComputationMaxDiagonalStep = 24;
    /// Number of nearest neighbours used by the spanning-tree normal orientation. Reference path only.
    /// TMC2 equivalent: nnNormalEstimation, which TMC2 uses for both the normal estimation and the spanning-tree orientation
    /// (normalOrientation 1).
    size_t normalOrientationKnnCount = 16;
    /// Maximum leaf size of the nanoflann kd-tree used for the kNN of the reference path.
    /// Closest TMC2 equivalent: the leaf size hard-coded to 10 in PCCKdTree::init.
    size_t kdTreeMaxLeafSize = 10;


    //// Patch segmentation (TMC-based algorithm), not used by default ////
    /// Reference patch segmentation only: an uncoded point is dropped, and is not a seed, if a coded point lies at a squared distance
    /// <= value (findNeighborSeed).
    /// TMC2 equivalent: maxAllowedDist2RawPointsDetection (CTC 9): a point seeds a connected component only if its squared distance to
    /// the reconstructed points is > value. Difference from TMC2: uvg tests the coded points instead of a reconstruction.
    size_t PSmaxAllowedDist2RawPointsDetection = 5; // used only in PS. Squared distance (inclusive) of the seed neighbor search
    /// Connected components with fewer points are discarded (strict test, as in TMC2). Also discards a whole PPI with fewer points.
    /// TMC2 equivalent: minPointCountPerCCPatchSegmentation (CTC 16).
    size_t PSminPointCountPerCC = 5;                    // used only in PS    


    //// Constant accross presets and input voxel sizes ////
    /// Depth quantization step of the patch depth offset (D1). 0 disables the quantization: D1 is not rounded and the atlas
    /// carries no quantizer (asps_normal_axis_limits_quantization_enabled_flag = 0). A power of two rounds D1 to a multiple of minLevel and
    /// writes ath_pos_min_d_quantizer = log2(minLevel). The patch depth range is not signalled (asps_normal_axis_max_delta_value_enabled_flag
    /// = 0).
    /// TMC2 equivalent: minLevel_ (not a command-line parameter, fixed to 64).
    size_t minLevel = 0;
    /// Maximum depth difference (inclusive) between the near and the far layer of a pixel.
    /// TMC2 equivalent: surfaceThickness (CTC 4), same inclusive test (deltaD <= surfaceThickness).
    size_t surfaceThickness = 4;
    /// Patch packing block size in pixels (patch positions and sizes are multiples of it).
    /// TMC2 equivalent: occupancyResolution (CTC 16), signalled as asps_log2_patch_packing_block_size in both.
    size_t patchPackingBlockSize = 8;  // link in the bitsream to asps.asps_log2_patch_packing_block_size
    /// Free margin around each patch, in patch packing blocks.
    /// TMC2 equivalent: safeGuardDistance (in occupancyResolution blocks, 0 in the CTC).
    /// Differences from TMC2: uvg reserves the margin around the patch bounding box and also uses 1 + value as the scan step of the
    /// position search; TMC2 dilates each occupied block of the patch and scans every position.
    size_t spacePatchPacking = 0;
    /// GOP size of the RA hierarchical structure of the geometry and attribute 2D encoders (8 or 16). Not used for the occupancy map.
    /// Closest TMC2 equivalent: HM GOPSize in the cfg/hm files (RA 16, AI geometry/attribute 2, occupancy LD 1).
    size_t sizeGOP2DEncoding = 8;


};


extern const Parameters* p_;  // Const pointer to a non-const Parameter struct instance in parameters.cpp

/// The geometry video is coded with the occupancy mask (geometryMaskEncoding, a Kvazaar feature).
inline bool geometryVideoMasked() { return p_->geometryMaskEncoding && p_->geometryEncoderName == "Kvazaar"; }

/// The attribute video is coded with the occupancy mask (attributeMaskEncoding, a Kvazaar feature).
inline bool attributeVideoMasked() { return p_->attributeMaskEncoding && p_->attributeEncoderName == "Kvazaar"; }

void initializeParameterMap(Parameters& param);
void setParameterValue(const std::string& parameterName, const std::string& parameterValue, const bool& fromPreset);

}  // namespace uvgvpcc_enc