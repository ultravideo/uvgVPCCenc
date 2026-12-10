# Long tests: every maintained feature (each preset in each mode, each voxel size, each SBPA/LPS combination, each option), for the
# full code coverage reached by the encodings of the CI sequences. Listed, and run, from the shortest to the longest, so that a
# local run shows a failure early in the console.

uvg_add_ci_test(long ReadyForWinter 3 "presetName=ultrafast,mode=RA,rate=32-42-4")                                                 # vox9, preset ultrafast, RA
uvg_add_ci_test(long ReadyForWinter 3 "presetName=veryfast,mode=RA,rate=32-42-4" START 5)                                          # start frame 5 (-s)
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,dynamicMapHeight=false,minimumMapHeight=256")          # fixed map too small: patches discarded
uvg_add_ci_test(long FlowerWave 3 "presetName=ultrafast,mode=LD,rate=32-42-4")                                                     # preset ultrafast, LD
uvg_add_ci_test(long FlowerWave 3 "presetName=ultrafast,mode=RA,rate=32-42-4")                                                     # preset ultrafast, RA
uvg_add_ci_test(long ReadyForWinter 3 "presetName=medium,mode=RA,rate=32-42-4")                                                    # vox9, preset medium, RA
uvg_add_ci_test(long FlowerWave 3 "presetName=ultrafast,mode=AI,rate=32-42-4")                                                     # preset ultrafast, AI
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=AI,rate=32-42-4,dynamicMapHeight=false,minimumMapHeight=256")          # fixed map too small: patches discarded
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4" THREADS 16)                                           # 16 threads: same MD5 as with 4 threads
uvg_add_ci_test(long ReadyForWinter 9 "presetName=veryfast,mode=LD,rate=32-42-4,sizeGOF=4,maxConcurrentFrames=4")                  # several GOFs, the last one shorter
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,swapPPI=false")                                        # first layer as the internal hull (swapPPI off)
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,interPatchPacking=false")                              # RA without inter patch packing
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-2")                                                      # occupancy map downscaled by 2
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,encoderInfoSEI=true")                                  # encoder information SEI
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,dynamicMapHeight=false")                               # fixed map height
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,geometryMaskEncoding=false,attributeMaskEncoding=false,geometryBypassBgFill=false,attributeBypassBgFill=false")  # maps coded without the occupancy mask: BBPE background filling, group dilation
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,geometryMaskEncoding=false,attributeMaskEncoding=false,geometryBypassBgFill=false,attributeBypassBgFill=false,attributeBgFill=patchExtension")  # without the mask, attribute background filled by patch extension
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,geometryMaskEncoding=false,attributeMaskEncoding=false,geometryBypassBgFill=false,attributeBypassBgFill=false,attributeBgFill=pushPull")  # without the mask, attribute background filled by push-pull
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,geometryMaskEncoding=false,attributeMaskEncoding=false,geometryBypassBgFill=false,attributeBypassBgFill=false,attributeBgFill=none")  # without the mask, no attribute background filling
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,geometryMaskEncoding=false,attributeMaskEncoding=false,geometryBypassBgFill=false,attributeBypassBgFill=false,blockSizeBBPE=4")  # without the mask, fixed BBPE block size
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,geometryMaskEncoding=false")                    # geometry video without the mask
uvg_add_ci_test(long FlowerWave 3 "presetName=ultrafast,mode=RA,rate=32-42-4,groupDilation=true")                           # group dilation set in single layer: warning only
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,attributeEncodingFormat=RGB444")                # lossy RGB 4:4:4 attribute video, mask and bypass turned off
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=30-40-4")                                                      # rate outside the CTC rates
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4")                                                      # preset veryfast, RA
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,minLevel=8")                                           # depth quantization (minLevel 8)
uvg_add_ci_test(long ReadyForWinter 9 "presetName=veryfast,mode=RA,rate=32-42-4,sizeGOF=4,maxConcurrentFrames=4")                  # several GOFs, the last one shorter
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,sizeGOP2DEncoding=16")                                 # 2D GOP of 16
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,discardInternalVoxels=true")                           # internal voxels discarded
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=AI,rate=32-42-4,sizeGOF=1,maxConcurrentFrames=2")                      # GOF of one frame
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=LD,rate=32-42-4")                                                      # preset veryfast, LD
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=LD,rate=32-42-4,geometryMaskEncoding=true,attributeMaskEncoding=true,geometryBypassBgFill=true,attributeBypassBgFill=true,maskedResidual=zero")  # occupancy-masked map encoding, residual zero, LD
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=AI,rate=32-42-4")                                                      # preset veryfast, AI
uvg_add_ci_test(long FlowerWave 3 "presetName=ultrafast,mode=RA,rate=32-42-4,useSBPA=true,useLPS=false")                           # SBPA without LPS, preset ultrafast, RA
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,useDirectAttributeMapConversion=false")                # RGB to YUV420 conversion of TMC2 (not direct)
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4" LOOPS 2)                                              # input looped twice
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,nbThreadPCPart=1")                                     # one point cloud partition thread
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA")                                                                   # default rate
uvg_add_ci_test(long FlowerWave 3 "presetName=fast,mode=RA,rate=32-42-4")                                                          # preset fast, RA
uvg_add_ci_test(long Gymnast 3 "presetName=veryfast,mode=AI,rate=16-22-2,useSBPA=true,useLPS=false")                               # SBPA without LPS, preset veryfast, AI
uvg_add_ci_test(long Gymnast 3 "presetName=veryfast,mode=AI,rate=16-22-2,useSBPA=false,useLPS=true")                               # LPS without SBPA, preset veryfast, AI
uvg_add_ci_test(long ReadyForWinter 18 "presetName=veryfast,mode=RA,rate=32-42-4,intraFramePeriod=8")                              # intra period 8 in RA
uvg_add_ci_test(long FlowerWave 3 "presetName=fast,mode=LD,rate=32-42-4")                                                          # preset fast, LD
uvg_add_ci_test(long FlowerWave 3 "presetName=fast,mode=AI,rate=32-42-4")                                                          # preset fast, AI
uvg_add_ci_test(long FlowerWave 3 "presetName=ultrafast,mode=RA,rate=32-42-4,useSBPA=false,useLPS=true")                           # LPS without SBPA, preset ultrafast, RA
uvg_add_ci_test(long FlowerWave 3 "presetName=medium,mode=AI,rate=32-42-4")                                                        # preset medium, AI
uvg_add_ci_test(long CasualSquat 2 "presetName=ultrafast,mode=RA,rate=32-42-4")                                                    # vox11, preset ultrafast, RA
uvg_add_ci_test(long FlowerWave 3 "presetName=medium,mode=RA,rate=32-42-4")                                                        # preset medium, RA
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,useLosslessPS=true")                                   # lossless patch segmentation
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4" THREADS 1)                                            # one thread: same MD5 as with 4 threads
uvg_add_ci_test(long FlowerWave 3 "presetName=medium,mode=LD,rate=32-42-4")                                                        # preset medium, LD
uvg_add_ci_test(long FlowerWave 3 "")                                                                                              # default preset, mode and rate
uvg_add_ci_test(long BlueBackpack 2 "presetName=ultrafast,mode=AI,rate=16-22-2")                                                   # vox11, preset ultrafast, AI
uvg_add_ci_test(long FlowerWave 3 "presetName=medium,mode=RA,rate=32-42-4,useSBPA=true,useLPS=false")                              # SBPA without LPS, preset medium, RA
uvg_add_ci_test(long FlowerWave 3 "presetName=ultrafast,mode=RA,rate=32-42-4,useSBPA=false,useLPS=false")                          # reference path (no SBPA, no LPS), preset ultrafast, RA
uvg_add_ci_test(long Gymnast 3 "presetName=veryfast,mode=AI,rate=16-22-2,useSBPA=false,useLPS=false")                              # reference path (no SBPA, no LPS), preset veryfast, AI
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=AI,rate=32-42-4,useSBPA=false,useLPS=false,minLevel=8")                # depth quantization (minLevel 8) (reference path)
uvg_add_ci_test(long ReadyForWinter 3 "presetName=veryslow,mode=RA,rate=32-42-4")                                                  # vox9, preset veryslow, RA
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=AI,rate=32-42-2,useSBPA=false,useLPS=false")                           # occupancy map downscaled by 2 (reference path)
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,geometryEncodingIsLossless=true")                      # lossless geometry video
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=AI,rate=32-42-4,useSBPA=false,useLPS=false,swapPPI=false")             # first layer as the internal hull (swapPPI off) (reference path)
uvg_add_ci_test(long ReadyForWinter 9 "presetName=slow,mode=RA,rate=32-42-4,sizeGOF=4,maxConcurrentFrames=4")                      # several GOFs, the last one shorter
uvg_add_ci_test(long FlowerWave 3 "presetName=slow,mode=RA,rate=32-42-4,doubleLayer=false")                                        # single layer
uvg_add_ci_test(long FlowerWave 3 "presetName=slow,mode=RA,rate=32-42-4,geometryMaskEncoding=false,attributeMaskEncoding=false,geometryBypassBgFill=false,attributeBypassBgFill=false")  # maps coded without the occupancy mask, preset slow
uvg_add_ci_test(long FlowerWave 3 "presetName=slow,mode=RA,rate=32-42-2")                                                          # occupancy map downscaled by 2
uvg_add_ci_test(long FlowerWave 3 "presetName=slow,mode=RA,rate=32-42-4")                                                          # preset slow, RA
uvg_add_ci_test(long FlowerWave 3 "presetName=slow,mode=RA,rate=32-42-4,minLevel=8")                                               # depth quantization (minLevel 8)
uvg_add_ci_test(long FlowerWave 3 "presetName=slow,mode=RA,rate=32-42-4,swapPPI=false")                                            # first layer as the internal hull (swapPPI off)
uvg_add_ci_test(long CasualSquat 2 "presetName=medium,mode=RA,rate=32-42-4")                                                       # vox11, preset medium, RA
uvg_add_ci_test(long FlowerWave 3 "presetName=slow,mode=AI,rate=32-42-4")                                                          # preset slow, AI
uvg_add_ci_test(long FlowerWave 3 "presetName=slow,mode=LD,rate=32-42-4")                                                          # preset slow, LD
uvg_add_ci_test(long FlowerWave 3 "presetName=slow,mode=RA,rate=32-42-4,useDirectAttributeMapConversion=false")                    # RGB to YUV420 conversion of TMC2 (not direct)
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=AI,rate=32-42-4,useSBPA=false,useLPS=false,attributeBgFill=pushPull")  # attribute background filled by push-pull (reference path)
uvg_add_ci_test(long FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,attributeEncodingIsLossless=true")                     # lossless attribute video
uvg_add_ci_test(long ReadyForWinter 2 "presetName=losslessSlow,mode=AI")                                                           # losslessSlow without rate
uvg_add_ci_test(long ReadyForWinter 2 "presetName=losslessSlow,mode=AI,attributeEncodingFormat=YUV420")                     # lossless preset with a YUV420 attribute video: warning
uvg_add_ci_test(long ReadyForWinter 2 "presetName=placebo,mode=RA,rate=32-42-4")                                            # vox9, preset placebo, RA
uvg_add_ci_test(long CasualSquat 2 "presetName=veryfast,mode=RA,rate=32-42-4,useSBPA=false,useLPS=true")                           # LPS without SBPA, preset veryfast, RA
uvg_add_ci_test(long CasualSquat 2 "presetName=veryfast,mode=RA,rate=32-42-4,useSBPA=true,useLPS=false")                           # SBPA without LPS, preset veryfast, RA
uvg_add_ci_test(long FlowerWave 3 "presetName=medium,mode=RA,rate=32-42-4,useSBPA=false,useLPS=true")                              # LPS without SBPA, preset medium, RA
uvg_add_ci_test(long BlueBackpack 2 "presetName=medium,mode=AI,rate=16-22-2")                                                      # vox11, preset medium, AI
uvg_add_ci_test(long CasualSquat 2 "presetName=veryfast,mode=RA,rate=32-42-4,useSBPA=false,useLPS=false")                          # reference path (no SBPA, no LPS), preset veryfast, RA
uvg_add_ci_test(long FlowerWave 3 "presetName=medium,mode=RA,rate=32-42-4,useSBPA=false,useLPS=false")                             # reference path (no SBPA, no LPS), preset medium, RA
uvg_add_ci_test(long FlowerWave 3 "presetName=veryslow,mode=RA,rate=32-42-4")                                                      # preset veryslow, RA
uvg_add_ci_test(long FlowerWave 3 "presetName=veryslow,mode=AI,rate=32-42-4")                                                      # preset veryslow, AI
uvg_add_ci_test(long FlowerWave 3 "presetName=veryslow,mode=RA,rate=32-42-4,useSBPA=true,useLPS=false")                            # SBPA without LPS, preset veryslow, RA
uvg_add_ci_test(long FlowerWave 3 "presetName=veryslow,mode=LD,rate=32-42-4")                                                      # preset veryslow, LD
uvg_add_ci_test(long ReadyForWinter 3 "presetName=losslessFast,mode=RA,rate=32-42-4")                                              # vox9, preset losslessFast, RA
uvg_add_ci_test(long CasualSquat 2 "presetName=veryslow,mode=RA,rate=32-42-4")                                                     # vox11, preset veryslow, RA
uvg_add_ci_test(long FlowerWave 3 "presetName=losslessSlow,mode=AI,rate=32-42-4")                                                  # preset losslessSlow, AI
uvg_add_ci_test(long BlueBackpack 2 "presetName=veryslow,mode=AI,rate=16-22-2")                                                    # vox11, preset veryslow, AI
uvg_add_ci_test(long FlowerWave 3 "presetName=veryslow,mode=RA,rate=32-42-4,useSBPA=false,useLPS=true")                            # LPS without SBPA, preset veryslow, RA
uvg_add_ci_test(long FlowerWave 3 "presetName=veryslow,mode=RA,rate=32-42-4,useSBPA=false,useLPS=false")                           # reference path (no SBPA, no LPS), preset veryslow, RA
uvg_add_ci_test(long FlowerWave 3 "presetName=losslessSlow,mode=RA,rate=32-42-4")                                                  # preset losslessSlow, RA
uvg_add_ci_test(long FlowerWave 3 "presetName=losslessFast,mode=LD,rate=32-42-4")                                                  # preset losslessFast, LD
uvg_add_ci_test(long FlowerWave 3 "presetName=losslessSlow,mode=RA,rate=32-42-4,useSBPA=true,useLPS=false")                        # SBPA without LPS, preset losslessSlow, RA
