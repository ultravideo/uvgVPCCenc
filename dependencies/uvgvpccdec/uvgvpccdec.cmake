include(ExternalProject)

# uvgVPCCdec, the decoder of the decoded point cloud MD5 tests (ENABLE_DECODED_MD5_TESTS). Pinned like Kvazaar; it needs the FFmpeg
# libavcodec (pkg-config), cppzmq and OpenMP development packages. Always built in Release: the sanitizer flags of the encoder presets
# are not passed to it.
set(UVGVPCCDEC_PINNED_URL "https://github.com/ultravideo/uvgVPCCdec.git")
set(UVGVPCCDEC_PINNED_TAG "20ec1a48c362b3cc5ef39a69305a6b7bf990971f")

function(uvgvpcc_add_uvgvpccdec_external target_name output_executable)
    ExternalProject_Add(
        ${target_name}
        PREFIX ${CMAKE_BINARY_DIR}/external/${target_name}
        GIT_REPOSITORY ${UVGVPCCDEC_PINNED_URL}
        GIT_TAG ${UVGVPCCDEC_PINNED_TAG}
        UPDATE_DISCONNECTED ON
        CMAKE_ARGS
            -DCMAKE_BUILD_TYPE=Release
            -DBUILD_SHARED_LIBS=OFF
        BUILD_COMMAND ${CMAKE_COMMAND} --build . --target uvgVPCCdec
        INSTALL_COMMAND ${CMAKE_COMMAND} -E copy "<BINARY_DIR>/src/app/uvgVPCCdec" "${output_executable}"
        BUILD_BYPRODUCTS "${output_executable}"
        LOG_DOWNLOAD ON
        LOG_CONFIGURE ON
        LOG_BUILD ON
        LOG_INSTALL ON
        LOG_MERGED_STDOUTERR ON
        LOG_OUTPUT_ON_FAILURE ON
    )
endfunction()
