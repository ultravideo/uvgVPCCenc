include(ExternalProject)

function(uvgvpcc_add_kvazaar_external target_name stdio_header output_header output_library)
    get_filename_component(output_header_dir "${output_header}" DIRECTORY)
    get_filename_component(output_library_dir "${output_library}" DIRECTORY)
    get_filename_component(output_library_name "${output_library}" NAME)
    # -fPIC does not exist with MSVC (CMAKE_POSITION_INDEPENDENT_CODE is passed too)
    set(kvazaar_flags "${KVAZAAR_EXTRA_FLAGS}")
    if(NOT MSVC)
        set(kvazaar_flags "-fPIC ${kvazaar_flags}")
    endif()

    ExternalProject_Add(
        ${target_name}
        PREFIX ${CMAKE_BINARY_DIR}/external/${target_name}
        GIT_REPOSITORY ${KVAZAAR_REPO_URL}
        GIT_TAG ${KVAZAAR_REPO_TAGS}
        # multilib.patch (8-bit and 10-bit Kvazaar in one library) is not applied: this Kvazaar builds several bit depths natively
        # (KVZ_BIT_DEPTHS below).
        # Temporary: occupancy_mask.patch is the occupancy mask of Kvazaar (branch mask_pocs_16bit_master of the Ultra Video Group
        # GitLab, squashed and rebased on the pinned master commit). Remove the patch once the mask is merged into Kvazaar master (an
        # already applied patch is skipped by kvazaar_apply_patch.cmake).
        PATCH_COMMAND ${CMAKE_COMMAND}
            -Dpatch_file=${CMAKE_SOURCE_DIR}/dependencies/kvazaar/occupancy_mask.patch
            -Dsource_dir=<SOURCE_DIR>
            -P ${CMAKE_SOURCE_DIR}/dependencies/kvazaar/kvazaar_apply_patch.cmake
        BUILD_COMMAND ${CMAKE_COMMAND} -E copy "${stdio_header}" "<SOURCE_DIR>/src/stdio.h"
                      COMMAND ${CMAKE_COMMAND} --build . --target kvazaar
        INSTALL_COMMAND ${CMAKE_COMMAND} -E make_directory "${output_header_dir}"
                        COMMAND ${CMAKE_COMMAND} -E make_directory "${output_library_dir}"
                        COMMAND ${CMAKE_COMMAND} -E copy "<SOURCE_DIR>/src/kvazaar.h" "${output_header}"
                        COMMAND ${CMAKE_COMMAND} -E copy "<BINARY_DIR>/${output_library_name}" "${output_library}"
        BUILD_BYPRODUCTS "${output_library}"
        UPDATE_DISCONNECTED ${KVAZAAR_EP_UPDATE_DISCONNECTED}
        CMAKE_ARGS
            -DBUILD_SHARED_LIBS=OFF
            -DCMAKE_POSITION_INDEPENDENT_CODE=ON  # Force kvazaar to be built with -fPIC
            -DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}
            -DKVZ_BIT_DEPTHS=8,10  # same bit depths as the multilib patch provided
            -DBUILD_TESTS=OFF
            "-DCMAKE_C_FLAGS=${kvazaar_flags}"
            "-DCMAKE_CXX_FLAGS=${kvazaar_flags}"
        LOG_DOWNLOAD ON
        LOG_UPDATE ON
        LOG_PATCH ON
        LOG_CONFIGURE ON
        LOG_BUILD ON
        LOG_INSTALL ON
        LOG_TEST ON
        LOG_MERGED_STDOUTERR ON
        LOG_OUTPUT_ON_FAILURE ON
    )
endfunction()
