# Regression tests of uvgVPCCenc.
#
# Each test encodes a CI sequence and compares the MD5 of the bitstream with a reference. The goal is to detect a bitstream change after a
# modification that was not supposed to make one: the tests are not stress tests.
#
# Test sets:
#   quick   a few seconds; the main tools and modes (tests/quick/CMakeLists.txt).
#   long    the coverage of every maintained feature (tests/long/CMakeLists.txt). Its tests run from the shortest to the longest, so a
#           local run shows a failure early in the console.
#   v3crtp  RTP output, only with ENABLE_V3CRTP (no MD5 check).
#   ffmpeg  FFmpeg 2D encoders and their refused configurations, only with ENABLE_FFMPEG (no MD5 check).
#
# Updating the references after an intended bitstream change: run the set, then
#   tests/convertTestLogInListMD5.sh _build/<preset>/Testing/Temporary/LastTest.log
# and paste the output into tests/<set>/ref_md5_<set>.csv. A test missing from its CSV is appended to tests/<set>/missing_ref_md5_<set>.csv
# at configure time, and its MD5 test fails.

set(UVG_CI_SEQUENCE_URL "https://ultravideo.fi/UVG-VPC/CI_VPCC.zip")
set(UVG_CI_SEQUENCE_ARCHIVE "${CMAKE_SOURCE_DIR}/_sequences/archives/VPCC.zip")
set(UVG_CI_SEQUENCE_DIR "${CMAKE_SOURCE_DIR}/_sequences/VPCC")
set(UVG_CI_BITSTREAM_DIR "${CMAKE_BINARY_DIR}/bitstream")

# Voxel size of each CI sequence (the archive holds one voxel size per sequence)
set(UVG_CI_VOXEL_ReadyForWinter vox9)
set(UVG_CI_VOXEL_FlowerWave vox10)
set(UVG_CI_VOXEL_Gymnast vox10)
set(UVG_CI_VOXEL_CasualSquat vox11)
set(UVG_CI_VOXEL_BlueBackpack vox11)

function(uvg_download_ci_sequences)
    if(NOT EXISTS ${UVG_CI_SEQUENCE_ARCHIVE})
        message(STATUS "Downloading the CI sequences...")
        file(DOWNLOAD ${UVG_CI_SEQUENCE_URL} ${UVG_CI_SEQUENCE_ARCHIVE})
    endif()
    if(NOT EXISTS ${UVG_CI_SEQUENCE_DIR})
        message(STATUS "Extracting the CI sequences...")
        file(MAKE_DIRECTORY ${UVG_CI_SEQUENCE_DIR})
        file(ARCHIVE_EXTRACT INPUT ${UVG_CI_SEQUENCE_ARCHIVE} DESTINATION ${UVG_CI_SEQUENCE_DIR})
    endif()
    file(MAKE_DIRECTORY ${UVG_CI_BITSTREAM_DIR})
endfunction()

function(uvg_ci_input_path out seq)
    set(vox ${UVG_CI_VOXEL_${seq}})
    if(NOT vox)
        message(FATAL_ERROR "Unknown CI sequence '${seq}'.")
    endif()
    set(${out} "${UVG_CI_SEQUENCE_DIR}/UVG-VPC/${seq}/ply_${vox}/ply_xyz_rgb/${seq}_UVG_${vox}_25_0_250_%04d.ply" PARENT_SCOPE)
endfunction()

# Reference MD5 of a test, read from the CSV of its set ("test_name,md5_bitstream,md5_pc;" lines, md5_pc unused).
# Reference MD5 of a test in ref_file: column 1 is the bitstream MD5, column 2 the decoded point cloud MD5
function(uvg_get_ref_md5 out ref_file test_name column)
    set(md5 "")
    if(EXISTS ${ref_file})
        file(STRINGS ${ref_file} lines REGEX "^${test_name},")
        if(lines)
            list(GET lines 0 line)
            string(REPLACE ";" "" line "${line}")
            string(REPLACE "," ";" fields "${line}")
            list(LENGTH fields field_count)
            if(field_count GREATER column)
                list(GET fields ${column} md5)
            endif()
        endif()
    endif()
    if(md5 STREQUAL "" AND column EQUAL 1)
        get_filename_component(ref_dir ${ref_file} DIRECTORY)
        get_filename_component(ref_name ${ref_file} NAME)
        file(APPEND "${ref_dir}/missing_${ref_name}" "${test_name},,;\n")
        message(WARNING "Test '${test_name}' not found in ${ref_file}: added to ${ref_dir}/missing_${ref_name}.")
    endif()
    set(${out} "${md5}" PARENT_SCOPE)
endfunction()

# uvg_add_ci_test(<set> <sequence> <frame count> <uvgvpcc parameters> [THREADS <n>] [LOOPS <n>] [START <frame>] [TIMEOUT <s>])
#
# Adds <name>_encoding and <name>_md5_bitstream. The name is built from the arguments, so that a test name always matches its
# parameters: <set>_<sequence>_<frames>f_<threads>t[_<loops>l][_s<start>]_<parameters>, the parameter keys presetName, mode and rate
# being omitted, "=" written "-" and "," written "_" ("defaults" without parameters). Example:
# quick_FlowerWave_3f_4t_slow_RA_32-42-4_useSBPA-false.
# The tests of a set run in the order of their declaration (decreasing COST), even when ctest has recorded their durations.
function(uvg_add_ci_test set seq frames params)
    cmake_parse_arguments(ARG "" "THREADS;LOOPS;START;TIMEOUT" "" ${ARGN})
    if(NOT ARG_THREADS)
        set(ARG_THREADS 4)
    endif()
    if(NOT ARG_LOOPS)
        set(ARG_LOOPS 1)
    endif()
    if(NOT ARG_TIMEOUT)
        set(ARG_TIMEOUT 300)
    endif()

    if(params STREQUAL "")
        set(short_params "defaults")
        set(encoder_params "logLevel=DEBUG")
    else()
        string(REGEX REPLACE "(presetName|mode|rate)=" "" short_params "${params}")
        string(REPLACE "=" "-" short_params "${short_params}")
        string(REPLACE "," "_" short_params "${short_params}")
        set(encoder_params "${params},logLevel=DEBUG")
    endif()
    set(name "${set}_${seq}_${frames}f_${ARG_THREADS}t")
    set(start_option "")
    if(NOT ARG_LOOPS EQUAL 1)
        string(APPEND name "_${ARG_LOOPS}l")
    endif()
    if(ARG_START)
        string(APPEND name "_s${ARG_START}")
        set(start_option -s ${ARG_START})
    endif()
    string(APPEND name "_${short_params}")

    uvg_ci_input_path(input ${seq})
    uvg_get_ref_md5(md5 "${CMAKE_CURRENT_SOURCE_DIR}/ref_md5_${set}.csv" ${name} 1)

    # Declaration order: the cost decreases with each new test of the set, the MD5 test running right after its encoding.
    get_property(rank GLOBAL PROPERTY UVG_CI_RANK_${set})
    if(NOT rank)
        set(rank 0)
    endif()
    math(EXPR rank "${rank} + 1")
    set_property(GLOBAL PROPERTY UVG_CI_RANK_${set} ${rank})
    math(EXPR cost_encoding "-1000 * ${rank}")
    math(EXPR cost_md5 "${cost_encoding} - 1")

    set(bitstream "${UVG_CI_BITSTREAM_DIR}/${name}.vpcc")
    add_test(NAME ${name}_encoding
        COMMAND uvgVPCCenc -i ${input} -n ${frames} ${start_option} -t ${ARG_THREADS} -l ${ARG_LOOPS} -o ${bitstream}
                --uvgvpcc "${encoder_params}")
    # The encoding is a fixture of the MD5 test: when the encoding fails, the MD5 test does not run (no stale bitstream is checked), and
    # selecting the MD5 test alone (-R) also runs its encoding.
    set_tests_properties(${name}_encoding PROPERTIES TIMEOUT ${ARG_TIMEOUT} COST ${cost_encoding} FIXTURES_SETUP ${name})

    if(ENABLE_MD5_CHECKS)
        add_test(NAME ${name}_md5_bitstream COMMAND ${CMAKE_COMMAND} -E md5sum ${bitstream})
        if(md5 STREQUAL "")
            set(md5 "The md5 is missing for this test, this string makes the md5 comparison test fail.")
        endif()
        set_tests_properties(${name}_md5_bitstream PROPERTIES FIXTURES_REQUIRED ${name} PASS_REGULAR_EXPRESSION "^${md5}" COST ${cost_md5})
    endif()

    # Decoding with uvgVPCCdec: the bitstream must decode, to the reference point clouds when the MD5 are checked
    if(ENABLE_DECODED_MD5_TESTS)
        set(decoding_command ${CMAKE_COMMAND} -DDECODER=${UVG_CI_DECODER} -DBITSTREAM=${bitstream} -DOUTPUT_DIR=${UVG_CI_DECODED_DIR}/${name}
                             -P ${CMAKE_SOURCE_DIR}/tests/decodedMd5.cmake)
        if(ENABLE_MD5_CHECKS)
            uvg_get_ref_md5(md5_decoded "${CMAKE_CURRENT_SOURCE_DIR}/ref_md5_${set}.csv" ${name} 2)
            if(md5_decoded STREQUAL "")
                set(md5_decoded "The decoded md5 is missing for this test, this string makes the md5 comparison test fail.")
            endif()
            add_test(NAME ${name}_md5_decoded COMMAND ${decoding_command})
            set_tests_properties(${name}_md5_decoded PROPERTIES FIXTURES_REQUIRED ${name}
                                 PASS_REGULAR_EXPRESSION "decoded_md5 ${md5_decoded}" COST ${cost_md5})
        else()
            add_test(NAME ${name}_decoding COMMAND ${decoding_command})
            set_tests_properties(${name}_decoding PROPERTIES FIXTURES_REQUIRED ${name} COST ${cost_md5})
        endif()
    endif()
endfunction()

if(ENABLE_DECODED_MD5_TESTS)
    set(UVG_CI_DECODED_DIR "${CMAKE_BINARY_DIR}/decoded")
    if(UVGVPCCDEC_EXECUTABLE)
        set(UVG_CI_DECODER ${UVGVPCCDEC_EXECUTABLE})
    else()
        include(${CMAKE_SOURCE_DIR}/dependencies/uvgvpccdec/uvgvpccdec.cmake)
        set(UVG_CI_DECODER ${CMAKE_BINARY_DIR}/decoder/uvgVPCCdec)
        uvgvpcc_add_uvgvpccdec_external(uvgvpccdec_external ${UVG_CI_DECODER})
    endif()
endif()

if(ENABLE_CI_TESTING)
    uvg_download_ci_sequences()
    add_subdirectory(quick)
    add_subdirectory(long)
    if(ENABLE_V3CRTP)
        add_subdirectory(v3crtp)
    endif()
    if(ENABLE_FFMPEG)
        add_subdirectory(ffmpeg)
    endif()
endif()

if(ENABLE_MY_TESTING)
    if(DEFINED MY_TEST_PATH AND NOT "${MY_TEST_PATH}" STREQUAL "")
        if(NOT EXISTS ${MY_TEST_PATH})
            message(WARNING "Personal test file not found at ${MY_TEST_PATH}.")
        else()
            message(STATUS "Personal test file found at ${MY_TEST_PATH}.")
            include(${MY_TEST_PATH})
        endif()
    else()
        message(WARNING
            "MY_TEST_PATH is either not defined or empty.\n"
            "To create your own tests, copy and rename the template, and define the MY_TEST_PATH variable.\n"
            "Template: ${CMAKE_SOURCE_DIR}/tests/template_test.cmake.")
    endif()
endif()
