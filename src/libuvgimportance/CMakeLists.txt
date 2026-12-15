message(DEBUG "./src/libuvgimportance/cmake")

# Importance scores of the GS presets with AQ: the rasterizer of mpeg-gsc-importance (release_mpeg156, patched by
# dependencies/mpeg-gsc-importance/*.patch) and our wrapper. C++23 as upstream; the compile flags of its Release build
# (source/CMakeLists.txt + fast_approx.patch), so the scores are the ones of the patched tool.
FetchContent_GetProperties(mpeg_gsc_importance)
FetchContent_GetProperties(glm)
set(IMPORTANCE_SRC ${mpeg_gsc_importance_SOURCE_DIR}/source)

add_library(uvgimportance STATIC
    importance.cpp
    colmap.cpp
    ${IMPORTANCE_SRC}/rasterizer.cpp
)
set_target_properties(uvgimportance PROPERTIES
    CXX_STANDARD 23
    CXX_STANDARD_REQUIRED ON
    CXX_EXTENSIONS OFF
    POSITION_INDEPENDENT_CODE ON
    CXX_CLANG_TIDY ""
)
target_include_directories(uvgimportance
    PUBLIC  ${CMAKE_CURRENT_SOURCE_DIR}/include
    PRIVATE ${IMPORTANCE_SRC} ${IMPORTANCE_SRC}/util ${glm_SOURCE_DIR}
)

if(NOT MSVC)
    # upstream Release: -fno-tree-vectorize -fno-fast-math -ffp-contract=off -msse4.1; fast_approx.patch then allows
    # contraction (-ffp-contract=fast) and enables AVX2 + FMA.
    target_compile_options(uvgimportance PRIVATE -O3 -fno-tree-vectorize -fno-fast-math -ffp-contract=off -msse4.1 -ffp-contract=fast)
    if(IMPORTANCE_USE_AVX2)
        target_compile_options(uvgimportance PRIVATE -mavx2 -mfma)
    endif()
    # gsTools computes the camera positions without FMA: same doubles.
    set_source_files_properties(colmap.cpp PROPERTIES COMPILE_OPTIONS "-ffp-contract=off")
endif()

find_package(Threads REQUIRED)
target_link_libraries(uvgimportance PRIVATE Threads::Threads)
