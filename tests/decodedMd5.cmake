# Decodes a bitstream with uvgVPCCdec and prints "decoded_md5 <md5> <frames> frames": the MD5 of the list of the MD5s of the decoded
# PLY files, in name order. Usage: cmake -DDECODER=<uvgVPCCdec> -DBITSTREAM=<file> -DOUTPUT_DIR=<dir> -P decodedMd5.cmake
file(REMOVE_RECURSE ${OUTPUT_DIR})
file(MAKE_DIRECTORY ${OUTPUT_DIR})
execute_process(COMMAND ${DECODER} -i ${BITSTREAM} -o ${OUTPUT_DIR}/decoded_%04d_%04d.ply -t 4
                RESULT_VARIABLE result OUTPUT_QUIET ERROR_VARIABLE error)
if(NOT result EQUAL 0)
    message(FATAL_ERROR "uvgVPCCdec failed (${result}) on ${BITSTREAM}: ${error}")
endif()
file(GLOB files ${OUTPUT_DIR}/*.ply)
list(SORT files)
list(LENGTH files count)
if(count EQUAL 0)
    message(FATAL_ERROR "uvgVPCCdec decoded no frame from ${BITSTREAM}")
endif()
set(md5_list "")
foreach(file ${files})
    file(MD5 ${file} md5)
    string(APPEND md5_list "${md5}\n")
endforeach()
string(MD5 md5 "${md5_list}")
message("decoded_md5 ${md5} ${count} frames")
# The decoded point clouds are large: only their MD5 is kept
file(REMOVE_RECURSE ${OUTPUT_DIR})
