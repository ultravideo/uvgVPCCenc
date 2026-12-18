uvgVPCCenc
=======

uvgVPCCenc is an academic, open-source volumetric video encoder for the state-of-the-art Video-based Point Cloud Compression (V-PCC) standard. It serves as a research platform for new coding tool development and a practical V-PCC encoder for public use.

uvgVPCCenc is being developed in C++ under the permissive BSD-3-Clause-Clear license. It accepts point cloud frames as input (with geometry being positive integers) and supports all voxel sizes. Although inspired by the TMC2 reference software, uvgVPCCenc uses its own encoding pipeline, with several algorithmic and implementation-level optimizations. Its bitstreams are standard compliant and can therefore be decoded by TMC2 and [uvgVPCCdec](https://github.com/ultravideo/uvgVPCCdec).

uvgVPCCenc also contains an experimental encoder for 3D Gaussian splats (`--gsc`), following the V-PCC amendment for Gaussian splats under development and its TMC2 implementation (see [Gaussian splat encoder](#gaussian-splat-encoder)).

Platforms: Linux (GCC or Clang) is the main platform. macOS is supported but the output on macOS is not bit-exact with Linux.

uvgVPCCenc is still under development. Speed and RD-quality will continue to improve!

Join our Discord channel to contact us [![Discord](https://img.shields.io/discord/973260924288901140?style=plastic)](https://discord.gg/fZpub7BPUA).

https://ultravideo.fi/uvgvpccenc.html for more information.

---


## Table of Contents

- [Compiling and testing uvgVPCCenc](#compilation-and-testing)
  - [Dependencies](#dependencies)
  - [Compilation](#compile-uvgvpccenc)
  - [Test](#test-uvgvpccenc)
- [Using uvgVPCCenc](#using-uvgvpccenc)
  - [Example](#example)
  - [Application parameters](#application-parameters)
  - [uvgVPCCenc parameters](#uvgvpccenc-parameters)
  - [Presets](#presets)
  - [Best practices for tuning uvgVPCCenc](#best-practices-for-tuning-uvgvpccenc)
  - [FFmpeg 2D encoders](#ffmpeg-2d-encoders)
- [Gaussian splat encoder](#gaussian-splat-encoder)
- [Code structure](#code-structure)
- [Version 2.0](#uvgvpccenc-version-20)
- [Academic research](#academic-research)

## Compilation and testing
### Dependencies
To compile the libraries and the application, please install ```CMake``` (3.25 or later) and a C++20 compiler (```g++``` or ```clang++```). Kvazaar, the HEVC encoder of the 2D videos, and the other dependencies are downloaded and built during the compilation.
On Debian/Ubuntu:
```
sudo apt install cmake g++
```

To generate the documentation, ```doxygen``` and ```graphviz``` are required.
On Debian/Ubuntu:
```
sudo apt install doxygen graphviz
```

### Compile uvgVPCCenc
To compile the encoder, please use following commands:
```
cmake --preset=Release
cmake --build --preset=Release
```

By default, the build application is located in ```_build/Release/src/app/```.
Refer to "Using uvgVPCCenc" section to learn how to use the library, and attached application.

#### Compile with V3C RTP support
To compile the encoder and enable sending over RTP, please use following commands:
```
cmake --preset=Release -DENABLE_V3CRTP=ON
cmake --build --preset=Release
```

#### Compile with the FFmpeg 2D encoders
The encoders of the FFmpeg library libavcodec can code the occupancy, geometry and attribute videos instead of Kvazaar (see [FFmpeg 2D encoders](#ffmpeg-2d-encoders)). They need the FFmpeg development libraries, on Debian/Ubuntu:
```
sudo apt install pkg-config libavcodec-dev libavutil-dev
```
Then:
```
cmake --preset=Release -DENABLE_FFMPEG=ON
cmake --build --preset=Release
```
The tests of the FFmpeg encoders run with ```ctest --test-dir _build/Release -R '^ffmpeg_'```.

### Test uvgVPCCenc
To test the encoder, please use following commands (after building Release):
```
ctest --preset=Release-quick
ctest --preset=Release-long
```

Each test encodes a few frames of a CI sequence and checks the bitstream MD5 against a reference. The quick tests take a few seconds and cover the main tools and modes; the long tests cover every maintained feature and run from the shortest to the longest. For developers, after an intended bitstream change, update the references with `tests/convertTestLogInListMD5.sh` (see [tests/CMakeLists.txt](tests/CMakeLists.txt)).

With `-DENABLE_DECODED_MD5_TESTS=ON`, each bitstream is also decoded with [uvgVPCCdec](https://github.com/ultravideo/uvgVPCCdec) and the MD5 of the decoded point clouds is checked. The decoder is built from a pinned commit (it needs the libavcodec, cppzmq and OpenMP development packages, e.g. `sudo apt install pkg-config libavcodec-dev libzmq3-dev cppzmq-dev`), or given with `-DUVGVPCCDEC_EXECUTABLE=<path>`:
```
cmake --preset=Release -DENABLE_DECODED_MD5_TESTS=ON && cmake --build --preset=Release && ctest --preset=Release-quick
```

The quick tests also run under the sanitizers:
```
cmake --preset=asan && cmake --build --preset=asan && ctest --preset=asan-quick
cmake --preset=ubsan && cmake --build --preset=ubsan && ctest --preset=ubsan-quick
cmake --preset=tsan && cmake --build --preset=tsan && setarch x86_64 -R ctest --preset=tsan-quick
```

### Compile documentation
To generate the doxygen documentation, please use the following:
```
cmake --preset=docs
cmake --build --preset=docs
```
The doxygen is then accessible under docs/html/index.html.

## Using uvgVPCCenc

To demonstrate how to use the uvgVPCCenc library, a straightforward example application is provided in src/app, with its main() function located in [uvgVPCCencAppExample.cpp](src/app/uvgVPCCencAppExample.cpp).

The library emits ordered batches of complete V3C units. The application is responsible for packaging those units into a V3C sample stream for file output or transport.




### Example:
```
    uvgVPCCenc -i <path_to_ply> -n 10 -o out.vpcc
```

The mandatory parameters are input, output and the number of frames. The input path should use ```%0xd``` for frame numbering. Example sequences are available in the [UVG-VPC](https://ultravideo.fi/UVG-VPC) dataset. Example of an input sequence name: ```ReadyForWinter_UVG_vox10_25_0_250_%04d.ply```.

If the voxel size (aka voxel resolution or geometry precision) is not in the filename, the voxel size must be given: ```--geo-precision=10```.

If the start frame (the index of the first frame of the sequence) is not in the filename, the start frame must be given: ```--start-frame=0```.

uvgVPCCenc accepts .ply files, using positive integer for geometry.

The application option ```--uvgvpcc``` accept a string containing uvgVPCCenc parameters, separated by commas. Here is an example command:
```
    uvgVPCCenc -i <path_to_ply> -n 10 -o out.vpcc -t 20 --uvgvpcc rate=16-22-2,presetName=veryfast,mode=RA
```

The list of uvgVPCCenc parameters that can be modified with the ```--uvgvpcc``` option is defined in the ```parameterMap``` initialized in [parameters.cpp](src/libuvgvpccenc/utils/parameters.cpp), with a short description of each parameter in [parameters.hpp](src/libuvgvpccenc/utils/parameters.hpp).

#### V3C RTP Example:
```
    uvgVPCCenc -i <path_to_ply> -n 10 --dst-address=127.0.0.1 --dst-port=8890 [--input-fps-limiter 25] [--uvgvpcc displayBitstreamGenerationFps=true]
```

Send encoded bitstream over RTP. Destination can be set using ```--dst-address``` and ```--dst-port```. A separate RTP media stream is created for each type of V3C unit and the streames are multiplexed to the same port using SSRC (hardcoded to be ```vuh_unit_type + 1```). Use a comma separated list to specify separate ports for each media stream e.g.
```
    --dst-port=[<VPS_port>,]<AD_port>,<OVD_port>,<GVD_port>,<AVD_port>
```
note: VPS port should be ommitted if a SDP output directory is specified.

---

To have a fix sending rate, the input frame rate (in fps) of the encoder can be set via the application parameter ```--input-fps-limiter```.


### Application parameters
```
    -i, --input <file>                Input filename (using %0Xd)
    -o, --output <file>               Output filename
    -n, --frames <number>             Number of frames to encode
    -s, --start-frame <number>        Frame number to start the encoding
    -g, --geo-precision <number>      Geometry precision for encoding
    -a, --attr-precision <number>     Attribute precision (Gaussian splat encoder: 10)
    -t, --threads <number>            Maximum number of threads to be used (0 auto detection)
    -l, --loop-input <number>         Number of input loop (0 for inifinite loop)
    -d, --dummy-run <number>          Check the configuration without encoding
        --uvgvpcc <params>            Point cloud encoder parameters (see next section)
        --gsc                         Use the Gaussian splat encoder
        --uvgvpccgsenc <params>       Gaussian splat encoder parameters
        --uvgformat <params>          Input loading and Gaussian splat preprocessing parameters
        --help                        Show this help message
        --version                     Show version information
        --input-fps-limiter <number>  Limit the frame rate (in frames per second) at which input frames are read
        --dst-address <IP>            Destination IP address for an rtp stream (when compiled with V3C RTP support)
        --dst-port <number-list>      Destination port or ports (comma separated) for an rtp stream. Should specify either 1 or 5 numbers (4 if --sdp-outdir is set) (when compiled with V3C RTP support)
        --sdp-outdir <dir>            Destination directory where out-of-band info is written in the SDP-format. Disables VPS sending over RTP (when compiled with V3C RTP support)
```
---


### uvgVPCCenc parameters

The uvgVPCCenc library includes several options that can only be configured using the API function uvgvpcc_enc::API::setParameter(...). The example application provides the --uvgvpcc <string> option, which passes the specified parameter string to the setParameter API function.

All user-accessible parameters for uvgVPCCenc are defined in the parameterMap variable, located in the file [parameters.cpp](src/libuvgvpccenc/utils/parameters.cpp).

Here are a selection of common uvgVPCCenc parameters:
```
    presetName          Preset name, i.g. slow or fast
    rate                V-PCC rate, i.g. 16-22-2
    mode                Encoding mode: AI, RA or LD
    logLevel            Level of logging, i.g. TRACE,INFO,WARNING
```
---

#### Coding at the CTC rates

```rate``` sets three uvgVPCCenc parameters: the QP of the geometry map encoding, the QP of the attribute map encoding and the occupancy map downscaling factor.

| Rate | ```rate``` | uvgVPCCenc parameters |
|---|---|---|
| R1 | ```32-42-4``` | ```geometryEncodingQp=32,attributeEncodingQp=42,occupancyMapDSResolution=4``` |
| R2 | ```28-37-4``` | ```geometryEncodingQp=28,attributeEncodingQp=37,occupancyMapDSResolution=4``` |
| R3 | ```24-32-4``` | ```geometryEncodingQp=24,attributeEncodingQp=32,occupancyMapDSResolution=4``` |
| R4 | ```20-27-4``` | ```geometryEncodingQp=20,attributeEncodingQp=27,occupancyMapDSResolution=4``` |
| R5 | ```16-22-2``` | ```geometryEncodingQp=16,attributeEncodingQp=22,occupancyMapDSResolution=2``` |

The CTC rates set QPs, not bitrates: with another encoder, the same rate gives other bitrates and qualities.

### Presets

```presetName``` selects one of nine presets. The six presets from ```ultrafast``` to ```veryslow``` form the practical ladder: each one is
slower than the previous one and gives a better rate-distortion trade-off. ```placebo``` gives the best BD-rate at an unreasonable encoding
time; it is not meant for practical use. ```losslessFast``` and ```losslessSlow``` decode to the source exactly.

- ```ultrafast```, ```veryfast```: real-time oriented (```veryfast``` targets real-time random access encoding of voxel 10 point clouds on a consumer-grade machine); ```ultrafast``` codes a single layer instead of the default double layer, and therefore drops a significant share of the points: about a third of the points of voxel 10 point clouds are coded in no patch, against a few percent in double layer.
- ```fast```, ```medium```: one voxelization step less than the fastest presets.
- ```slow```, ```veryslow```: no voxelization; ```veryslow``` gives the best BD-rate of the ladder and is intended for offline encoding.

The parameters set by each preset are listed below (abbreviations: uf = ultrafast, vf = veryfast, f = fast, m = medium, s = slow,
vs = veryslow, p = placebo, llF = losslessFast, llS = losslessSlow; 1 and 0 for true and false). The same values apply to every input voxel size: an
overlay chosen from ```geoBitDepthInput``` sets the map size and scales the NAP threshold of LPS (```LPSNAPValueFactorGeoBitDepthInput```). ```mode``` (AI, RA, LD) sets the 2D coding structure and
```rate``` sets the QPs. Any parameter given in ```--uvgvpcc``` overrides
the preset value.

|                                         | uf        | vf        | f         | m         | s         | vs        | p         | llF       | llS       |
| --------------------------------------- | --------- | --------- | --------- | --------- | --------- | --------- | --------- | --------- | --------- |
| doubleLayer                             | 0         | 1         | 1         | 1         | 1         | 1         | 1         | 1         | 1         |
| sizeGOF                                 | 8         | 8         | 8         | 16        | 16        | 16        | 16        | 8         | 16        |
| geoBitDepthShiftVoxel                   | 2         | 2         | 1         | 1         | 0         | 0         | 0         | 0         | 0         |
| geoBitDepthShiftRS                      | 3         | 3         | 2         | 2         | 1         | 1         | 1         | 1         | 1         |
| useSBPA                                 | 1         | 1         | 1         | 1         | 1         | 1         | 0         | 1         | 1         |
| refineSegmentationLambda                | 3.5       | 3.5       | 5.0       | 5.0       | 5.0       | 5.0       | 2.8       | 5.0       | 5.0       |
| refineSegmentationIterationCount        | 4         | 4         | 6         | 6         | 20        | 20        | 50        | 3         | 3         |
| refineSegmentationMaxNNVoxelDistanceLUT | 2         | 2         | 5         | 5         | 9         | 9         | 9         | 9         | 9         |
| refineSegmentationIDEVDist              | 1         | 1         | 1         | 1         | 2         | 2         | 6         | 6         | 6         |
| applyRSOnInternalVoxels                 | 0         | 0         | 1         | 1         | 1         | 1         | 0         | 1         | 1         |
| LPSminNAPValuePerCC                     | 250       | 250       | 200       | 200       | 200       | 200       | 50        | 0         | 0         |
| LPSRSVoxelDistancePropagation           | 1         | 1         | 2         | 3         | 4         | 5         | 5         | 5         | 5         |
| PSMaxPropagationDistance                | 1         | 1         | 1         | 1         | 1         | 1         | 1         | 8         | 8         |
| useLosslessPS                           | 0         | 0         | 0         | 0         | 0         | 0         | 0         | 1         | 1         |
| peakPerBlockBlockSize                   | 2         | 2         | 2         | 2         | 2         | 2         | 2         | 1         | 1         |
| gpaTresholdIoU                          | 0.3       | 0.3       | 0.0       | 0.0       | 0.0       | 0.0       | 0.0       | 0.0       | 0.0       |
| occupancyMapDSResolution                | rate      | rate      | rate      | rate      | rate      | rate      | rate      | 1         | 1         |
| blockSizeBBPE                           | -         | -         | -         | -         | -         | -         | -         | 2         | 2         |
| occupancyEncodingPreset                 | ultrafast | ultrafast | fast      | medium    | slow      | veryslow  | veryslow  | ultrafast | veryslow  |
| geometryEncodingPreset                  | ultrafast | ultrafast | fast      | medium    | slow      | veryslow  | veryslow  | ultrafast | veryslow  |
| attributeEncodingPreset                 | ultrafast | ultrafast | fast      | medium    | slow      | veryslow  | veryslow  | ultrafast | veryslow  |
| geometryEncodingPuDepthInter            | -         | -         | 1-2       | 0-2       | -         | -         | -         | -         | -         |
| sizeGOP2DEncoding                       | 8         | 8         | 8         | 8         | 8         | 16        | 8         | 8         | 8         |
| geometryEncodingBitDepth                | 8         | 8         | 8         | 8         | 10        | 10        | 10        | 8         | 8         |
| attributeEncodingBitDepth               | 8         | 8         | 8         | 8         | 10        | 10        | 10        | 8         | 8         |
| attributeEncodingFormat                 | YUV420    | YUV420    | YUV420    | YUV420    | YUV420    | YUV420    | YUV420    | RGB444    | RGB444    |
| geometryEncodingIsLossless              | 0         | 0         | 0         | 0         | 0         | 0         | 0         | 1         | 1         |
| attributeEncodingIsLossless             | 0         | 0         | 0         | 0         | 0         | 0         | 0         | 1         | 1         |
| geometryMaskEncoding                    | 1         | 1         | 1         | 1         | 1         | 1         | 1         | 1         | 1         |
| attributeMaskEncoding                   | 1         | 1         | 1         | 1         | 1         | 1         | 1         | 0         | 0         |
| maskedResidual                          | mean      | mean      | mean      | pocs      | pocs      | pocs      | pocs      | pocs      | pocs      |
| geometryBypassBgFill                    | 1         | 1         | 1         | 1         | 1         | 1         | 1         | 1         | 1         |
| attributeBypassBgFill                   | 1         | 1         | 1         | 1         | 1         | 1         | 1         | 0         | 0         |

Each parameter is described in [parameters.hpp](src/libuvgvpccenc/utils/parameters.hpp).

---

### Best practices for tuning uvgVPCCenc

Volumetric video compression involves a trade-off between speed, quality, and bitrate. `uvgVPCCenc` provides flexible parameters to match your needs. The presets (`presetName`) offer general trade-offs, but they are not always optimal. Below are tuning tips depending on your goal.


#### Achieving High Encoding Quality

For the best visual quality, at the expense of slower encoding and higher bitrate:

- Set `presetName=veryslow`, with `mode=LD` or `mode=AI`: at a given rate, they give a higher quality than RA, at a higher bitrate.
- Use low QP values, e.g., `rate=16-22-2` (down to `rate=1-1-2`).
- For an exact reconstruction of the input, use `presetName=losslessSlow` (smallest bitstream) or `presetName=losslessFast` (fastest).
- Most perceptual quality degradations come from the lossy 2D encoding. The remaining artefacts (missing points at the patch borders) come from the simpler patch generation of the faster presets, or from V-PCC itself: projecting the 3D point cloud onto 2D maps leads to occlusions and discarded points, which are hard to avoid under practical encoding constraints.


#### Achieving High Encoding Speed (High FPS)

If you want to maximize encoding speed and can trade off some compression efficiency:

- Set `presetName=veryfast`, or `presetName=ultrafast` (single layer).
- Use high QP values, e.g., `rate=32-42-4` (up to `rate=51-51-4`).
- Give the encoder all the cores (`-t 0`) and read the input from a fast disk: at these speeds, loading the PLY files can limit the frame rate.
- Use binary PLY files (```binary_little_endian```) rather than ASCII ones, with types that fit the data: integer coordinates (e.g. ```ushort```) rather than ```float``` or ```double```, and ```uchar``` colours. Parsing ASCII files and converting types can limit the frame rate.


#### Achieving Low Bitrate

To reduce the bitrate while keeping quality and speed acceptable:

- Set `presetName=slow` or `presetName=veryslow`, with `mode=RA`.
- Use high QP values, e.g., `rate=32-42-4`.
- Reduce the number of encoded points: disable double layer, `doubleLayer=false`.
- The presets already let Kvazaar ignore the unoccupied parts of the geometry and attribute maps (`geometryMaskEncoding`, `attributeMaskEncoding`): the pixels outside the occupied blocks of the occupancy map do not affect any encoding decision.

#### Achieving Low Delay

uvgVPCCenc has not been optimized for low delay. Its parallelism is mostly at the frame level, and it encodes the 2D videos and writes the bitstream one GOF at a time: a frame is output only once its whole GOF is encoded. To reduce the delay:

- Set `presetName=veryfast`, or `presetName=ultrafast` (single layer).
- Set `mode=LD` (or `mode=AI`): no picture is predicted from a later frame, and the patches are packed frame by frame, whereas the inter patch packing of RA packs the patches of a GOF using all its frames.
- Use a small GOF (`sizeGOF`): the encoder waits for the frames of a GOF before writing its bitstream, so the GOF size sets the minimum delay. Each GOF starts its 2D videos with an intra picture, so smaller GOFs cost more bits.

---


### FFmpeg 2D encoders

In a build with ```ENABLE_FFMPEG```, each video (occupancy, geometry, attribute) can be coded by an encoder of FFmpeg instead of Kvazaar. The parameter ```<map>EncoderName=FFmpeg``` selects FFmpeg, and the parameter ```<map>FFmpeg``` gives the encoder and its options, in the syntax of the ffmpeg tool:
```
    uvgVPCCenc -i <path_to_ply> -n 10 -o out.vpcc --uvgvpcc "presetName=fast,mode=RA,occupancyMapDSResolution=4,occupancyEncoderName=FFmpeg,occupancyFFmpeg=-c:v libx265 -x265-params lossless=1,geometryEncoderName=FFmpeg,geometryFFmpeg=-c:v libx265 -preset medium -qp 28,attributeEncoderName=FFmpeg,attributeFFmpeg=-c:v libx265 -preset medium -qp 37"
```
- The command line is a list of ```-option value``` pairs, with ```-c:v``` (or ```-codec:v```, ```-vcodec```) for the encoder. It cannot hold commas, which separate the uvgVPCCenc parameters, nor quoted values: the options of an encoder library take colons (```-x265-params qp=28:aq-mode=0```).
- uvgVPCCenc sets the picture size and format (8-bit YUV 4:2:0), the number of threads (```<map>EncodingNbThread```) and the GOP structure of the encoding mode: in AI every picture is intra, except the far layer picture of a frame in double layer, predicted from its near layer picture; in RA the encoder uses its own B-frames; in LD, and for the occupancy video in RA, each picture is predicted from previous pictures only. The intra period is ```intraFramePeriod```, or the whole GOF video when it is 0. The options ```-g```, ```-bf```, ```-threads```, ```-pix_fmt``` and ```-s``` are therefore refused.
- The command line sets every other setting of the video. When the application also sets a 2D encoding parameter of uvgVPCCenc for an FFmpeg video, it is an error (logged as ERROR; ```errorsAreFatal=false``` lets the encoding run, the FFmpeg videos ignoring the parameter): ```<map>EncodingPreset```, ```<map>EncodingQp```, ```<map>EncodingIsLossless```, ```<map>EncodingBitDepth```; ```rate``` when the geometry or the attribute video uses FFmpeg; ```<map>MaskEncoding``` for an FFmpeg video; ```maskedResidual``` when neither the geometry nor the attribute video uses Kvazaar; ```sizeGOP2DEncoding``` and ```encoderInfoSEI``` when no video uses Kvazaar. The preset values of these parameters are adapted, with an INFO message: the FFmpeg videos are coded at 8 bits, the occupancy-masked coding is off for an FFmpeg video, and its ```<map>BypassBgFill``` is false.
- An unknown encoder or option, or an invalid value, stops the encoder when it is initialized: uvgVPCCenc opens each FFmpeg encoder once on a small picture.
- The three videos must use the same codec, as V-PCC signals one codec group for them: HEVC (libx265, or Kvazaar) or AVC (libx264). uvgVPCCdec decodes only HEVC videos; the TMC2 decoder decodes AVC videos only when it is built with the JM video codec.
- **The occupancy video must be lossless** (libx265: ```-x265-params lossless=1```). uvgVPCCenc warns about it but does not check it: TMC2 and uvgVPCCdec take every non-zero sample of the decoded occupancy video as occupied, so a lossy occupancy video adds and removes points without notice.
- libx265 writes its own messages to the standard error output: ```-x265-params log-level=error``` keeps only its errors.
- A bitrate target (```-b:v```) counts 25 pictures per second, i.e. 12.5 point cloud frames per second in double layer. A constant QP is the usual choice.


## Gaussian splat encoder

The Gaussian splat encoder codes 3D Gaussian splat PLY files (positions, opacity, scales, rotations and spherical harmonics, as written by the 3D Gaussian Splatting training code) following the V-PCC amendment for Gaussian splats and its TMC2 implementation. It is experimental: the amendment is not final, and its bitstream syntax will follow the standard text.

Encoding is done in two steps, by two libraries:
1. **Preprocessing** (`uvgformat`, option `--uvgformat`): the PLY file is loaded, the non-finite splats are dropped, and the attributes are quantized (optionally pruned and quantized adaptively from importance scores, see the presets below). The parameters are in [libuvgformat/utils/parameters.cpp](src/libuvgformat/utils/parameters.cpp).
2. **Encoding** (`uvgvpccgsenc`, option `--uvgvpccgsenc`): patch generation and packing, map generation, 2D coding of the maps with Kvazaar, and V3C bitstream generation. The parameters are in [libuvgvpccgsenc/utils/parameters.cpp](src/libuvgvpccgsenc/utils/parameters.cpp).

Example (geometry precision 18 bits, 10-bit attributes):
```
    uvgVPCCenc --gsc -i frame_%04d.ply -s 0 -n 16 -g 18 -a 10 -o out.vpcc --uvgvpccgsenc presetName=slow,rate=4-17-13 --uvgformat importanceScoresPath=frame_%04d.impScores.txt
```
- ```rate``` is ```<geometry QP>-<attribute QP>[-<spherical harmonics QP>]``` (the third value is not the occupancy precision as in the point cloud encoder).
- The attribute precision must be 10. RTP output is not available with ```--gsc```.

The Gaussian splat encoder has its own presets, set with `--uvgvpccgsenc presetName=<name>`. They differ in whether they use adaptive quantization (AQ) with importance scores, and in the Kvazaar presets of the map videos. All four code the maps with the occupancy mask (`maskEncoding`):

| presetName | AQ | Kvazaar preset (attributes / geometry) |
|---|---|---|
| `veryslow` (default) | on | veryslow / veryslow (TMC2 GS CTC anchor settings) |
| `slow` | on | veryfast / ultrafast |
| `fast` | off | medium / fast |
| `ultrafast` | off | veryfast / ultrafast |

AQ drops the Gaussians with an importance score of 0 and codes the spherical harmonics of the less important ones on fewer bits (TMC2 GS adaptive SH quantization). With `veryslow` and `slow`, give the source of the importance scores, exactly one of:

- `--uvgformat importanceColmapPath=<pattern>`: the encoder computes the scores from the training views of each frame, the colmap folder with `cameras.bin` and `images.bin`, as a printf pattern on the frame number, e.g. `.../colmap_data/frame_%04d/sparse` for the MPEG GSC CTC sequences. The scores are those of the [MPEG GSC importance tool](https://github.com/MPEGGroup/mpeg-gsc-importance) (release_mpeg156, fast approximate rasterizer, see below) on the PLY with the camera positions of gsTools `camera`. The views are rasterized at the resolution of the CTC anchor, the tool's `--downscaleFactor=2` (width max(1920, width / 2)); `--uvgformat importanceDownscaleFactor=<f>,importanceDownscaleMinWidth=<w>` change it (factor 1: original resolution).
- `--uvgformat importanceScoresPath=<pattern>`: a text file per frame with one score per Gaussian, as written by the importance tool.

`fast` and `ultrafast` do not use importance scores; setting a source with them is an error.

Parameters given explicitly (e.g. `attributeEncodingPreset`, `adaptiveQuantization`) override the preset.

#### Importance-score computation
The build fetches the MPEG GSC importance tool (https://github.com/MPEGGroup/mpeg-gsc-importance, tag release_mpeg156, BSD license, ISO/IEC) and GLM 1.0.1, and applies the patches of `dependencies/mpeg-gsc-importance/`: a faster rasterizer (AVX2 + FMA, approximate exponentials; the scores differ from the original tool in the last bits), an in-memory input without the unused SH coefficients, and a rasterizer split into views and bands, so that the threads share the bands of a view when they would otherwise wait (same scores). CMake options: `ENABLE_IMPORTANCE_SCORES` (default ON; OFF builds without it, `importanceScoresPath` still works) and `IMPORTANCE_USE_AVX2` (default ON; needs a CPU with AVX2 and FMA; OFF gives the scores of the original tool, more slowly).

## Code structure

| Library | Role |
|---|---|
| `libuvgutils` | Logger, parameter parsing, thread queue and job manager |
| `libuvgformat` | Input loading (point cloud and Gaussian splat PLY files), voxelization, Gaussian splat preprocessing |
| `libuvgv3cbitstream` | V3C unit types and bitstream writer |
| `libuvgvpccenc` | Point cloud (V-PCC) encoder, public API in [uvgvpccenc.hpp](src/libuvgvpccenc/include/uvgvpccenc/uvgvpccenc.hpp) |
| `libuvgvpccgsenc` | Gaussian splat encoder, public API in [uvgvpccgsenc.hpp](src/libuvgvpccgsenc/include/uvgvpccgsenc/uvgvpccgsenc.hpp) |
| `libuvgimportance` | Importance scores of the Gaussian splats from the training views, for the adaptive quantization |
| `app` | Example command line application |

## uvgVPCCenc Version 2.0

Version 2.0 is the version to use: there is no reason to use versions 1.0 and 1.1 anymore.

<!-- TODO 2.0 release: speed and BD-rate results of the presets against TMC2 and version 1.0 -->
*The speed and compression efficiency results of version 2.0, compared with TMC2 and version 1.0, will be added here.*

## Academic research

If you use uvgVPCCenc in your research, please cite the most appropriate of the following papers:

```
[1] L. Fréneau, G. Gautier, A. Mercat, and J. Vanne, “uvgVPCCenc: Practical open-source encoder for fast V-PCC compression,” in Proc. ACM Multimedia Systems Conf., Stellenbosch, South Africa, Mar.—Apr. 2025.
[2] L. Fréneau, G. Gautier, H. Tampio, A. Mercat, and J. Vanne, “Real-Time Video-based Point Cloud Compression,” in Proc. IEEE Visual Comm. Image Proc., Tokyo, Japan, Dec. 2024.
[3] L. Fréneau, G. Gautier, A. Mercat, and J. Vanne, “Beyond the V-PCC Reference Model: A Holistic Approach to Low-Complexity Attribute Map Generation,” ACM Trans. Multimedia Comput. Commun. Appl., 2026, doi: 10.1145/3846172.
```
