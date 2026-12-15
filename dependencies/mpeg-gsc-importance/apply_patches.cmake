# Applies the mpeg-gsc-importance patches in order (fast_approx.patch, in_memory.patch, view_bands.patch).
# Called as a FetchContent PATCH_COMMAND: cmake -Dsource_dir=<SOURCE_DIR> -Dpatch_dir=<this folder> -P apply_patches.cmake
# Rerun-safe: when the last patch is already applied, the series is assumed applied and nothing is done; otherwise the
# source (a git clone at the pinned commit) is reset first, so a changed patch series applies on a clean tree.
if(NOT DEFINED source_dir OR NOT DEFINED patch_dir)
    message(FATAL_ERROR "source_dir and patch_dir are required")
endif()

set(patches "${patch_dir}/fast_approx.patch" "${patch_dir}/in_memory.patch" "${patch_dir}/view_bands.patch")

find_program(GIT_EXECUTABLE git)
if(NOT GIT_EXECUTABLE)
    message(FATAL_ERROR "git not found; required to apply the mpeg-gsc-importance patches")
endif()

list(GET patches -1 last_patch)
execute_process(
    COMMAND "${GIT_EXECUTABLE}" -C "${source_dir}" apply --reverse --check "${last_patch}"
    RESULT_VARIABLE last_applied
    OUTPUT_QUIET ERROR_QUIET
)
if(last_applied EQUAL 0)
    message(STATUS "mpeg-gsc-importance patches already applied; skipping")
    return()
endif()

execute_process(
    COMMAND "${GIT_EXECUTABLE}" -C "${source_dir}" checkout -- .
    RESULT_VARIABLE reset_result
)
if(NOT reset_result EQUAL 0)
    message(FATAL_ERROR "Cannot reset ${source_dir} before applying the patches")
endif()

foreach(patch_file IN LISTS patches)
    if(NOT EXISTS "${patch_file}")
        message(FATAL_ERROR "patch not found at ${patch_file}")
    endif()
    execute_process(
        COMMAND "${GIT_EXECUTABLE}" -C "${source_dir}" apply --whitespace=nowarn "${patch_file}"
        RESULT_VARIABLE result
    )
    if(NOT result EQUAL 0)
        message(FATAL_ERROR "Failed to apply ${patch_file} to ${source_dir}")
    endif()
    message(STATUS "Applied ${patch_file}")
endforeach()
