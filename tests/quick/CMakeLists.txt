# Quick tests: the main tools and modes, in a few seconds, selected for their code coverage per second of encoding. Listed, and run,
# from the shortest to the longest.

uvg_add_ci_test(quick ReadyForWinter 3 "presetName=ultrafast,mode=RA,rate=32-42-4")                                         # vox9, preset ultrafast, RA
uvg_add_ci_test(quick FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,dynamicMapHeight=false,minimumMapHeight=256")  # fixed map too small: patches discarded
uvg_add_ci_test(quick FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,attributeBgFill=patchExtension")               # attribute background filled by patch extension
uvg_add_ci_test(quick FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4")                                              # preset veryfast, RA
uvg_add_ci_test(quick FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,geometryMaskEncoding=true,attributeMaskEncoding=true,geometryBypassBgFill=true,attributeBypassBgFill=true,maskedResidual=mean")  # occupancy-masked map encoding (Kvazaar mask), residual mean
uvg_add_ci_test(quick ReadyForWinter 9 "presetName=veryfast,mode=RA,rate=32-42-4,sizeGOF=4,maxConcurrentFrames=4")          # several GOFs, the last one shorter
uvg_add_ci_test(quick FlowerWave 3 "presetName=veryfast,mode=LD,rate=32-42-4")                                              # preset veryfast, LD
uvg_add_ci_test(quick FlowerWave 3 "presetName=veryfast,mode=AI,rate=32-42-4")                                              # preset veryfast, AI
uvg_add_ci_test(quick FlowerWave 3 "presetName=ultrafast,mode=RA,rate=32-42-4,useSBPA=true,useLPS=false")                   # SBPA without LPS, preset ultrafast, RA
uvg_add_ci_test(quick FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,useDirectAttributeMapConversion=false")        # RGB to YUV420 conversion of TMC2 (not direct)
uvg_add_ci_test(quick FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4,attributeBgFill=pushPull")                     # attribute background filled by push-pull
uvg_add_ci_test(quick Gymnast 3 "presetName=veryfast,mode=AI,rate=16-22-2,useSBPA=false,useLPS=false")                      # reference path (no SBPA, no LPS), preset veryfast, AI
uvg_add_ci_test(quick CasualSquat 2 "presetName=medium,mode=RA,rate=32-42-4")                                               # vox11, preset medium, RA
uvg_add_ci_test(quick ReadyForWinter 2 "presetName=nearlossless,mode=AI")                                                   # nearlossless without rate
uvg_add_ci_test(quick CasualSquat 2 "presetName=veryfast,mode=RA,rate=32-42-4,useSBPA=false,useLPS=true")                   # LPS without SBPA, preset veryfast, RA
