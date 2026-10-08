message(STATUS "Generate and include quick tests from generate_quickV2_tests.cmake")

# Define the URL and output paths
set(TEST_FILE_URL "https://ultravideo.fi/UVG-VPC/CI_VPCC.zip")
set(TEST_FILE_ARCHIVE "${CMAKE_SOURCE_DIR}/_sequences/archives/VPCC.zip")
set(TEST_SEQ_DIR "${CMAKE_SOURCE_DIR}/_sequences/VPCC")
set(TEST_OUTPUT_BITSTREAM_DIR "${CMAKE_BINARY_DIR}/bitstream")

# Download the file if it doesn't exist already
if(NOT EXISTS ${TEST_FILE_ARCHIVE})
    message(STATUS "Downloading test file...")
    file(DOWNLOAD ${TEST_FILE_URL} ${TEST_FILE_ARCHIVE})
endif()

# Extract the archive if it hasn't been extracted yet
if(NOT EXISTS ${TEST_SEQ_DIR})
    message(STATUS "Extracting test archive...")
    file(MAKE_DIRECTORY ${TEST_SEQ_DIR})
    file(ARCHIVE_EXTRACT INPUT ${TEST_FILE_ARCHIVE} DESTINATION ${TEST_SEQ_DIR})
endif()

file(MAKE_DIRECTORY ${TEST_OUTPUT_BITSTREAM_DIR})

message(STATUS "Defining tests in generate_quickV2_tests.cmake")

# Test configurations
set(TEST_CONFIGURATIONS nominal compatibility01 compatibility10 compatibility00)

set(REF_MD5_FILE "${CMAKE_SOURCE_DIR}/tests/quickV2_tests/ref_md5_quickV2_tests.csv")
set(TEST_SEQ_DIR "${CMAKE_SOURCE_DIR}/_sequences/VPCC")
set(TIMEOUT 300)

# Loop over sequences, modes, voxels, presets, and rates
foreach(testConfig IN LISTS TEST_CONFIGURATIONS)
    # function(add_test_wrapperV2 testSet testConfig testSeqDir seq voxelSize mode rate preset nbThread nbLoop nbFrame timeout ref_md5)
    add_test_wrapperV2(quickV2 ${testConfig} ${TEST_SEQ_DIR} FlowerWave vox10 RA 32-42-4 ultrafast 20 1 8 ${TIMEOUT} ${REF_MD5_FILE})
    add_test_wrapperV2(quickV2 ${testConfig} ${TEST_SEQ_DIR} Gymnast vox10 AI 16-22-2 veryfast 20 1 8 ${TIMEOUT} ${REF_MD5_FILE})
    add_test_wrapperV2(quickV2 ${testConfig} ${TEST_SEQ_DIR} FlowerWave vox10 RA 32-42-4 slow 20 1 2 ${TIMEOUT} ${REF_MD5_FILE})
    
    add_test_wrapperV2(quickV2 ${testConfig} ${TEST_SEQ_DIR} ReadyForWinter vox9 RA 16-22-2 veryfast 20 1 2 ${TIMEOUT} ${REF_MD5_FILE})
    add_test_wrapperV2(quickV2 ${testConfig} ${TEST_SEQ_DIR} CasualSquat vox11 RA 32-42-4 veryfast 20 1 2 ${TIMEOUT} ${REF_MD5_FILE})
endforeach()
