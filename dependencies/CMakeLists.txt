message(DEBUG "./dependencies/cmake")

# ---------------------------------------------------------------------------
# miniply  (https://github.com/vilya/miniply) — no upstream CMakeLists.txt
# ---------------------------------------------------------------------------
message(STATUS "miniply git repository: ${MINIPLY_REPO_URL}")
message(STATUS "miniply tag: ${MINIPLY_REPO_TAG}")

FetchContent_Declare(
    miniply
    GIT_REPOSITORY ${MINIPLY_REPO_URL}
    GIT_TAG        ${MINIPLY_REPO_TAG}
    GIT_SHALLOW    TRUE
    EXCLUDE_FROM_ALL  # miniply's CMakeLists.txt builds miniply-perf/info with no opt-out; exclude them from the default build
)
FetchContent_MakeAvailable(miniply)

add_library(miniplyLibrary STATIC ${miniply_SOURCE_DIR}/miniply.cpp)
target_include_directories(miniplyLibrary PUBLIC ${miniply_SOURCE_DIR})

# ---------------------------------------------------------------------------
# nanoflann  (https://github.com/jlblancoc/nanoflann)
# ---------------------------------------------------------------------------
message(STATUS "nanoflann git repository: ${NANOFLANN_REPO_URL}")
message(STATUS "nanoflann tag: ${NANOFLANN_REPO_TAG}")

set(NANOFLANN_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(NANOFLANN_BUILD_TESTS    OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
    nanoflann
    GIT_REPOSITORY ${NANOFLANN_REPO_URL}
    GIT_TAG        ${NANOFLANN_REPO_TAG}
    GIT_SHALLOW    TRUE
)
# nanoflann v1.5.1 declares cmake_minimum_required < 3.5, which modern CMake rejects.
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)
FetchContent_MakeAvailable(nanoflann)
unset(CMAKE_POLICY_VERSION_MINIMUM)

# nanoflann v1.5.1 sets EXECUTABLE_OUTPUT_PATH as a CACHE variable, which would
# redirect every executable in the project to its build dir. Clear it immediately.
set(EXECUTABLE_OUTPUT_PATH "" CACHE PATH "" FORCE)

# KDTreeVectorOfVectorsAdaptor.h lives in examples/ — expose it as a named target
add_library(nanoflann_examples INTERFACE)
target_include_directories(nanoflann_examples INTERFACE ${nanoflann_SOURCE_DIR}/examples)

# ---------------------------------------------------------------------------
# robin-hood-hashing  (https://github.com/martinus/robin-hood-hashing)
# ---------------------------------------------------------------------------
message(STATUS "robin-hood-hashing git repository: ${ROBINHOOD_REPO_URL}")
message(STATUS "robin-hood-hashing tag: ${ROBINHOOD_REPO_TAG}")

FetchContent_Declare(
    robin_hood
    GIT_REPOSITORY ${ROBINHOOD_REPO_URL}
    GIT_TAG        ${ROBINHOOD_REPO_TAG}
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(robin_hood)

# ---------------------------------------------------------------------------
# mpeg-gsc-importance (https://github.com/MPEGGroup/mpeg-gsc-importance) + GLM, sources only: the importance library is
# built by src/libuvgimportance (the upstream CMakeLists.txt builds the command-line tool). SOURCE_SUBDIR points to a
# folder that does not exist, so FetchContent_MakeAvailable does not add the upstream projects.
# ---------------------------------------------------------------------------
if(ENABLE_IMPORTANCE_SCORES)
    message(STATUS "mpeg-gsc-importance git repository: ${IMPORTANCE_REPO_URL}")
    message(STATUS "mpeg-gsc-importance tag: ${IMPORTANCE_REPO_TAG}")

    FetchContent_Declare(
        glm
        GIT_REPOSITORY ${GLM_REPO_URL}
        GIT_TAG        ${GLM_REPO_TAG}
        GIT_SHALLOW    TRUE
        SOURCE_SUBDIR  no-cmake
    )
    # The patch step reruns when its command changes: the hash of the patches is part of it.
    file(GLOB IMPORTANCE_PATCHES ${CMAKE_CURRENT_SOURCE_DIR}/mpeg-gsc-importance/*.patch)
    set(IMPORTANCE_PATCH_HASH "")
    foreach(patch_file IN LISTS IMPORTANCE_PATCHES)
        file(SHA256 ${patch_file} patch_hash)
        string(APPEND IMPORTANCE_PATCH_HASH ${patch_hash})
    endforeach()
    string(SHA256 IMPORTANCE_PATCH_HASH "${IMPORTANCE_PATCH_HASH}")
    FetchContent_Declare(
        mpeg_gsc_importance
        GIT_REPOSITORY ${IMPORTANCE_REPO_URL}
        GIT_TAG        ${IMPORTANCE_REPO_TAG}
        SOURCE_SUBDIR  no-cmake
        UPDATE_DISCONNECTED TRUE
        PATCH_COMMAND  ${CMAKE_COMMAND} -Dsource_dir=<SOURCE_DIR> -Dpatch_dir=${CMAKE_CURRENT_SOURCE_DIR}/mpeg-gsc-importance
                       -Dpatch_hash=${IMPORTANCE_PATCH_HASH}
                       -P ${CMAKE_CURRENT_SOURCE_DIR}/mpeg-gsc-importance/apply_patches.cmake
    )
    FetchContent_MakeAvailable(glm mpeg_gsc_importance)
endif()


# Environment variable overrides for Kvazaar
if(DEFINED ENV{UVGVPCC_KVAZAAR_REPO_URL} AND NOT "$ENV{UVGVPCC_KVAZAAR_REPO_URL}" STREQUAL "")
    message(WARNING "Kvazaar repo overwritten by environment variable UVGVPCC_KVAZAAR_REPO_URL")
    set(KVAZAAR_REPO_URL $ENV{UVGVPCC_KVAZAAR_REPO_URL})
    if(DEFINED ENV{UVGVPCC_KVAZAAR_REPO_TAG} AND NOT "$ENV{UVGVPCC_KVAZAAR_REPO_TAG}" STREQUAL "")
        message(WARNING "Kvazaar tag overwritten by environment variable UVGVPCC_KVAZAAR_REPO_TAGS")
        set(KVAZAAR_REPO_TAGS $ENV{UVGVPCC_KVAZAAR_REPO_TAG})
    endif()
endif()

message(STATUS "Kvazaar git repository: ${KVAZAAR_REPO_URL}")
message(STATUS "Kvazaar tags: ${KVAZAAR_REPO_TAGS}")
message(STATUS "Kvazaar EP_UPDATE_DISCONNECTED: ${KVAZAAR_EP_UPDATE_DISCONNECTED}")

# Find system stdio.h (needed to build the kvazaar stdio wrapper): also in the include directories of the C compiler, the macOS SDK
# (no /usr/include on recent macOS) and the INCLUDE environment variable of MSVC
set(STDIO_SEARCH_PATHS /usr/include /usr/local/include ${CMAKE_C_IMPLICIT_INCLUDE_DIRECTORIES})
if(APPLE AND CMAKE_OSX_SYSROOT)
    list(APPEND STDIO_SEARCH_PATHS ${CMAKE_OSX_SYSROOT}/usr/include)
endif()
if(WIN32 AND DEFINED ENV{INCLUDE})
    list(APPEND STDIO_SEARCH_PATHS $ENV{INCLUDE})
endif()
find_file(STDIO_INCLUDE_PATH stdio.h PATHS ${STDIO_SEARCH_PATHS})
if(NOT STDIO_INCLUDE_PATH)
    message(FATAL_ERROR "Could not find stdio.h")
endif()
message(STATUS "Found stdio.h: ${STDIO_INCLUDE_PATH}")

# Generate the kvazaar stdio wrapper library
set(STDIO_PREFIX "kvazaar")
configure_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/kvazaar/uvg_stdio.h.in
    ${CMAKE_CURRENT_BINARY_DIR}/include/${STDIO_PREFIX}_stdio.h
    @ONLY
)
configure_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/kvazaar/uvg_stdio.c.in
    ${CMAKE_CURRENT_BINARY_DIR}/${STDIO_PREFIX}_stdio.c
    @ONLY
)

add_library(${STDIO_PREFIX}_stdio STATIC
    ${CMAKE_CURRENT_BINARY_DIR}/${STDIO_PREFIX}_stdio.c
)
target_include_directories(${STDIO_PREFIX}_stdio PUBLIC
    ${CMAKE_CURRENT_BINARY_DIR}/include
)

# Build Kvazaar as an external project
include(${CMAKE_CURRENT_SOURCE_DIR}/kvazaar/kvazaar.cmake)

set(KVAZAAR_INCLUDE_DIR ${CMAKE_CURRENT_BINARY_DIR}/include PARENT_SCOPE)
set(KVAZAAR_LIBRARY_NAME ${CMAKE_STATIC_LIBRARY_PREFIX}kvazaar${CMAKE_STATIC_LIBRARY_SUFFIX})
set(KVAZAAR_LIBRARY     ${CMAKE_CURRENT_BINARY_DIR}/${KVAZAAR_LIBRARY_NAME} PARENT_SCOPE)
set(KVAZAAR_STDIO_LIB   ${STDIO_PREFIX}_stdio PARENT_SCOPE)

uvgvpcc_add_kvazaar_external(
    kvazaar
    ${CMAKE_CURRENT_BINARY_DIR}/include/${STDIO_PREFIX}_stdio.h
    ${CMAKE_CURRENT_BINARY_DIR}/include/kvazaar.h
    ${CMAKE_CURRENT_BINARY_DIR}/${KVAZAAR_LIBRARY_NAME}
)

add_dependencies(kvazaar ${STDIO_PREFIX}_stdio)
