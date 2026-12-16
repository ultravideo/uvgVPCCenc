include(ExternalProject)

# uvgVPCCdec, the decoder of the decoded point cloud MD5 tests (ENABLE_DECODED_MD5_TESTS). Pinned like Kvazaar; it needs the FFmpeg
# libavcodec (pkg-config), cppzmq and OpenMP development packages. Always built in Release: the sanitizer flags of the encoder presets
# are not passed to it.
set(UVGVPCCDEC_PINNED_URL "https://github.com/ultravideo/uvgVPCCdec.git")
set(UVGVPCCDEC_PINNED_TAG "ca85d8db9f748930edc228cf0f30a458e8b2745f")

function(uvgvpcc_add_uvgvpccdec_external target_name output_executable)
    # AppleClang has no OpenMP of its own: uvgVPCCdec takes the libomp of Homebrew
    set(openmp_args "")
    if(APPLE)
        find_path(LIBOMP_INCLUDE_DIR omp.h HINTS /opt/homebrew/opt/libomp/include /usr/local/opt/libomp/include)
        find_library(LIBOMP_LIBRARY omp HINTS /opt/homebrew/opt/libomp/lib /usr/local/opt/libomp/lib)
        if(NOT LIBOMP_INCLUDE_DIR OR NOT LIBOMP_LIBRARY)
            message(FATAL_ERROR "uvgVPCCdec needs OpenMP, which AppleClang does not provide: install libomp (brew install libomp)")
        endif()
        foreach(lang C CXX)
            list(APPEND openmp_args "-DOpenMP_${lang}_FLAGS=-Xpreprocessor -fopenmp -I${LIBOMP_INCLUDE_DIR}" -DOpenMP_${lang}_LIB_NAMES=omp)
        endforeach()
        list(APPEND openmp_args -DOpenMP_omp_LIBRARY=${LIBOMP_LIBRARY})
    endif()

    ExternalProject_Add(
        ${target_name}
        PREFIX ${CMAKE_BINARY_DIR}/external/${target_name}
        GIT_REPOSITORY ${UVGVPCCDEC_PINNED_URL}
        GIT_TAG ${UVGVPCCDEC_PINNED_TAG}
        UPDATE_DISCONNECTED ON
        CMAKE_ARGS
            -DCMAKE_BUILD_TYPE=Release
            -DBUILD_SHARED_LIBS=OFF
            ${openmp_args}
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
