# FFmpeg 2D encoders (ENABLE_FFMPEG): the encoding must succeed, or a refused configuration must stop it with its error message. There
# is no MD5 check, as the output depends on the FFmpeg version. The libx265 and libx264 encoders of the FFmpeg packages are used.

# uvg_add_ffmpeg_test(<name> <sequence> <frame count> <uvgvpcc parameters> [ERROR <regular expression of the expected error>])
function(uvg_add_ffmpeg_test name seq frames params)
    cmake_parse_arguments(ARG "" "ERROR" "" ${ARGN})
    uvg_ci_input_path(input ${seq})
    add_test(NAME ffmpeg_${name}_encoding
        COMMAND uvgVPCCenc -i ${input} -n ${frames} -t 4 -o ${UVG_CI_BITSTREAM_DIR}/ffmpeg_${name}.vpcc
                --uvgvpcc "${params},logLevel=DEBUG")
    set_tests_properties(ffmpeg_${name}_encoding PROPERTIES TIMEOUT 300)
    if(ARG_ERROR)
        set_tests_properties(ffmpeg_${name}_encoding PROPERTIES PASS_REGULAR_EXPRESSION "${ARG_ERROR}")
    endif()
endfunction()

set(X265_LOG "-x265-params log-level=error")
set(OCCUPANCY_X265 "occupancyEncoderName=FFmpeg,occupancyFFmpeg=-c:v libx265 -x265-params lossless=1:log-level=error")
set(GEOMETRY_X265 "geometryEncoderName=FFmpeg,geometryFFmpeg=-c:v libx265 -preset ultrafast -qp 32 ${X265_LOG}")
set(ATTRIBUTE_X265 "attributeEncoderName=FFmpeg,attributeFFmpeg=-c:v libx265 -preset ultrafast -qp 42 ${X265_LOG}")

# Encodings, in each mode, with the three videos in FFmpeg or mixed with Kvazaar
uvg_add_ffmpeg_test(RA_x265 ReadyForWinter 3 "presetName=fast,mode=RA,occupancyMapDSResolution=4,${OCCUPANCY_X265},${GEOMETRY_X265},${ATTRIBUTE_X265}")
uvg_add_ffmpeg_test(AI_x265_kvazaar_occupancy ReadyForWinter 2 "presetName=slow,mode=AI,occupancyMapDSResolution=4,${GEOMETRY_X265},${ATTRIBUTE_X265}")
uvg_add_ffmpeg_test(LD_x265_attribute ReadyForWinter 3 "presetName=veryfast,mode=LD,occupancyMapDSResolution=4,geometryEncodingQp=32,${ATTRIBUTE_X265}")
uvg_add_ffmpeg_test(AI_x264 ReadyForWinter 2 "presetName=fast,mode=AI,occupancyMapDSResolution=4,occupancyEncoderName=FFmpeg,occupancyFFmpeg=-c:v libx264 -qp 0,geometryEncoderName=FFmpeg,geometryFFmpeg=-c:v libx264 -qp 32,attributeEncoderName=FFmpeg,attributeFFmpeg=-c:v libx264 -qp 42")
# A refused parameter is an error that errorsAreFatal=false lets through
uvg_add_ffmpeg_test(rate_not_fatal ReadyForWinter 2 "presetName=fast,mode=RA,rate=32-42-4,errorsAreFatal=false,${GEOMETRY_X265}")

# Refused configurations
uvg_add_ffmpeg_test(rate_refused ReadyForWinter 2 "presetName=fast,mode=RA,rate=32-42-4,${GEOMETRY_X265}"
    ERROR "The parameter 'rate' is set while.*An error occurred while handling application input parameters")
uvg_add_ffmpeg_test(qp_refused ReadyForWinter 2 "presetName=fast,mode=RA,geometryEncodingQp=32,${GEOMETRY_X265}"
    ERROR "The parameter 'geometryEncodingQp' is set while.*An error occurred while handling application input parameters")
uvg_add_ffmpeg_test(gop_option_refused ReadyForWinter 2 "presetName=fast,mode=RA,geometryEncoderName=FFmpeg,geometryFFmpeg=-c:v libx265 -g 8"
    ERROR "The option '-g' of the parameter 'geometryFFmpeg' is set by uvgVPCCenc")
uvg_add_ffmpeg_test(unknown_option_refused ReadyForWinter 2 "presetName=fast,mode=RA,geometryEncoderName=FFmpeg,geometryFFmpeg=-c:v libx265 -unknown 1"
    ERROR "the encoder does not know these options of the parameter 'geometryFFmpeg': '-unknown'")
uvg_add_ffmpeg_test(codec_group_refused ReadyForWinter 2 "presetName=fast,mode=RA,geometryEncoderName=FFmpeg,geometryFFmpeg=-c:v libx264 -qp 32"
    ERROR "must use the same video codec")
