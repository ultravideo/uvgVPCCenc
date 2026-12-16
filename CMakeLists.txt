cmake_minimum_required(VERSION 3.25)

# Include CMake modules
include(ExternalProject)
include(FetchContent)

set(uvgVPCCenc_VER 1.2.0)
set(uvgVPCCenc_DESCR "uvgVPCCenc is an open-source real-time V-PCC encoder library written in C++ from scratch.")
set(uvgVPCCenc_URL "https://github.com/ultravideo/uvgVPCCenc")

# Kvazaar master from GitHub; the occupancy mask (kvz_picture::data_mask, used by geometryMaskEncoding and attributeMaskEncoding) is added by
# dependencies/kvazaar/occupancy_mask.patch until it is merged into Kvazaar master.
set(KVAZAAR_PINNED_URL "https://github.com/ultravideo/kvazaar.git")
set(KVAZAAR_PINNED_TAGS "96aa3ed05a9a86b422d307b8618c91d12919bc73")
set(KVAZAAR_REPO_URL "${KVAZAAR_PINNED_URL}" CACHE STRING "Kvazaar git repository")
set(KVAZAAR_REPO_TAGS "${KVAZAAR_PINNED_TAGS}" CACHE STRING "Kvazaar git commit, tag or branch")
# A cached value is kept when the pinned commit changes: a build directory configured before keeps its old Kvazaar.
if(NOT KVAZAAR_REPO_URL STREQUAL KVAZAAR_PINNED_URL OR NOT KVAZAAR_REPO_TAGS STREQUAL KVAZAAR_PINNED_TAGS)
    message(WARNING "Kvazaar is not the pinned one: KVAZAAR_REPO_URL=${KVAZAAR_REPO_URL} KVAZAAR_REPO_TAGS=${KVAZAAR_REPO_TAGS}, "
                    "pinned ${KVAZAAR_PINNED_URL} ${KVAZAAR_PINNED_TAGS}. If you did not set them yourself, they are values cached by an "
                    "earlier configuration, and dependencies/kvazaar/occupancy_mask.patch may not apply to that Kvazaar. Reconfigure with "
                    "-U 'KVAZAAR_REPO_*', or use a new build directory.")
endif()
set(KVAZAAR_EXTRA_FLAGS "" CACHE STRING "Extra C and C++ compiler flags of Kvazaar, such as a sanitizer (tsan preset)")

# Third-party header-only / lightweight dependencies
# miniply has no versioned tags; pin to a specific commit for reproducibility.
set(MINIPLY_REPO_URL  "https://github.com/vilya/miniply.git")
set(MINIPLY_REPO_TAG  "1a235c7")
set(NANOFLANN_REPO_URL "https://github.com/jlblancoc/nanoflann.git")
set(NANOFLANN_REPO_TAG "v1.5.1")
set(ROBINHOOD_REPO_URL "https://github.com/martinus/robin-hood-hashing.git")
set(ROBINHOOD_REPO_TAG "3.11.5")

# Importance scores of the GS presets with AQ (veryslow, slow): MPEG GSC importance tool, public mirror, release_mpeg156,
# patched by dependencies/mpeg-gsc-importance/*.patch (fast approximate rasterizer, AVX2 + FMA; in-memory input).
option(ENABLE_IMPORTANCE_SCORES "Compute the GS importance scores in the encoder (mpeg-gsc-importance)" ON)
option(IMPORTANCE_USE_AVX2 "AVX2 + FMA importance-score rasterizer (x86-64)" ON)
set(IMPORTANCE_REPO_URL "https://github.com/MPEGGroup/mpeg-gsc-importance.git")
set(IMPORTANCE_REPO_TAG "47c7fa8af3f3e546f7feb0944262b78885523af1")  # tag release_mpeg156
set(GLM_REPO_URL "https://github.com/g-truc/glm.git")
set(GLM_REPO_TAG "1.0.1")

set(KVAZAAR_EP_UPDATE_DISCONNECTED ON)
set(PCCSUM_EP_UPDATE_DISCONNECTED ON)
set(TMC2_EP_UPDATE_DISCONNECTED ON)

option(BUILD_SHARED_LIBS "Build using shared uvgVPCCenc library" ON)

# Control if uvgVPCCenc should be build with RTP support
option(ENABLE_V3CRTP "Enable RTP support" OFF)
# FFmpeg 2D encoders (occupancyEncoderName, geometryEncoderName, attributeEncoderName): needs the FFmpeg development libraries
option(ENABLE_FFMPEG "Build the FFmpeg 2D encoders" OFF)
# Regression tests also decode each bitstream with uvgVPCCdec and check the MD5 of the decoded point clouds. uvgVPCCdec is built from its
# pinned commit (dependencies/uvgvpccdec) unless UVGVPCCDEC_EXECUTABLE gives one; it needs libavcodec, cppzmq and OpenMP.
option(ENABLE_DECODED_MD5_TESTS "Check the MD5 of the decoded point clouds in the regression tests" OFF)
set(UVGVPCCDEC_EXECUTABLE "" CACHE FILEPATH "uvgVPCCdec executable of the decoded MD5 tests (built from the pinned commit when empty)")
# Off: the tests only check that each sequence encodes (and decodes, with ENABLE_DECODED_MD5_TESTS) without error. For the platforms
# whose output is not bit-exact with Linux (macOS).
option(ENABLE_MD5_CHECKS "Compare the bitstream and decoded point cloud MD5 with their references in the regression tests" ON)

project(uvgVPCCenc
  VERSION ${uvgVPCCenc_VER}
  DESCRIPTION ${uvgVPCCenc_DESCR}
  HOMEPAGE_URL ${uvgVPCCenc_URL}
)

set(DEFERRED "@")

# if(MSVC)
# add_compile_options(/W3 /WX)
# else()
# add_compile_options(-W -Wall -Wno-unused-variable)
# endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(${USE_CLANG_TIDY})
  set(CLANG_TIDY_DEFAULT "clang-tidy;-checks=*,-llvmlibc-*,-llvm-*,-modernize-*,-fuchsia-*,-altera-*,-hicpp-use-auto,-bugprone-easily-swappable-parameters,-performance-avoid-endl,-cppcoreguidelines-pro-bounds-constant-array-index,-cppcoreguidelines-avoid-magic-numbers,-readability-magic-numbers,-readability-identifier-length,-readability-math-missing-parentheses,-readability-function-cognitive-complexity,-boost-use-ranges,-misc-non-private-member-variables-in-classes,-cppcoreguidelines-avoid-non-const-global-variables,-abseil-string-find-str-contains,-cppcoreguidelines-avoid-do-while,-readability-use-std-min-max,-google-build-using-namespace,-cppcoreguidelines-pro-bounds-pointer-arithmetic,-hicpp-braces-around-statements,-readability-braces-around-statements,-google-readability-braces-around-statements,-readability-implicit-bool-conversion,-hicpp-signed-bitwise,-cppcoreguidelines-pro-bounds-avoid-unchecked-container-access")
endif()

# The libraries are linked into the shared library and the application: position-independent code everywhere
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Useful for debugging (GCC and Clang; MSVC keeps its default Debug and Release flags)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    if(CMAKE_BUILD_TYPE MATCHES Debug)
        set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fsanitize=address -fsanitize=undefined -fno-omit-frame-pointer")
        set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fsanitize-recover=address,undefined")
        set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fsanitize-address-use-after-scope")
        # LeakSanitizer does not exist on macOS
        if(NOT APPLE)
            set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fsanitize=leak")
        endif()
    else()
        set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3")
    endif()
endif()

# Build dependencies
add_subdirectory(dependencies)

# Run subdirectory make files
add_subdirectory(src/libuvgutils)
if(ENABLE_IMPORTANCE_SCORES)
    add_subdirectory(src/libuvgimportance)
endif()
add_subdirectory(src/libuvgformat)
add_subdirectory(src/libuvgv3cbitstream)
add_subdirectory(src/libuvgvpccenc)
add_subdirectory(src/libuvgvpccgsenc)
add_subdirectory(src/app)
# add_subdirectory(examples)

# Custom target to apply formating to all source file
# todo : check if user has the package : sudo apt-get install clang-format
add_custom_target(format
  find
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    -type f
    (
    -name "*.cc"
    -o
    -name "*.cpp"
    -o
    -name "*.h"
    -o
    -name "*.hpp"
    )
    -print0
  | xargs -0 clang-format -i
  COMMAND
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "Formatting source code..."
  VERBATIM
)

# Find Doxygen package
find_package(Doxygen)

# Doxygen configuration
if(DOXYGEN_FOUND)
  set(DOXYGEN_OUTPUT_DIRECTORY  ${CMAKE_SOURCE_DIR}/docs)
  set(DOXYGEN_DISABLE_INDEX NO)
  set(DOXYGEN_FULL_SIDEBAR NO)
  set(DOXYGEN_MARKDOWN_SUPPORT YES)
  set(DOXYGEN_USE_MDFILE_AS_MAINPAGE "${CMAKE_SOURCE_DIR}/README.md")
  set(DOXYGEN_EXTRACT_ALL YES)
  set(DOXYGEN_SHOW_HEADERFILE YES)
  set(RECURSIVE YES)
  
  set(DOXYGEN_HAVE_DOT YES)
  set(DOXYGEN_CALL_GRAPH YES)
  set(DOXYGEN_CALLER_GRAPH YES)
  set(DOXYGEN_GRAPHICAL_HIERARCHY YES)
  set(DOXYGEN_UML_LOOK YES)
  set(DOXYGEN_CLASS_GRAPH YES)
  set(DOXYGEN_INTERACTIVE_SVG YES)
  set(DOXYGEN_DOT_IMAGE_FORMAT svg)

    doxygen_add_docs(
      docs
      README.md ${CMAKE_SOURCE_DIR}/src
      COMMENT "Generating API documentation with Doxygen"
    )
endif()

# INSTALL
include(GNUInstallDirs)

# Set correct pkgconfig libdir variable
if(IS_ABSOLUTE "${CMAKE_INSTALL_LIBDIR}")
  set(UVGVPCCENC_PC_LIBDIR "${CMAKE_INSTALL_LIBDIR}")
else()
  set(UVGVPCCENC_PC_LIBDIR "\${exec_prefix}/${CMAKE_INSTALL_LIBDIR}")
endif()

# Set correct pkgconfig include variable
if(IS_ABSOLUTE "${CMAKE_INSTALL_INCLUDEDIR}")
  set(UVGVPCCENC_PC_INCDIR "${CMAKE_INSTALL_INCLUDEDIR}")
else()
  set(UVGVPCCENC_PC_INCDIR "\${exec_prefix}/${CMAKE_INSTALL_INCLUDEDIR}")
endif()

configure_file("${CMAKE_CURRENT_SOURCE_DIR}/src/libuvgvpccenc/uvgvpccenc.pc.in" "${CMAKE_CURRENT_BINARY_DIR}/src/libuvgvpccenc/uvgvpccenc.pc.temp" @ONLY)
install(CODE "configure_file(\"${CMAKE_CURRENT_BINARY_DIR}/src/libuvgvpccenc/uvgvpccenc.pc.temp\" \"${CMAKE_CURRENT_BINARY_DIR}/src/libuvgvpccenc/uvgvpccenc.pc\" @ONLY)")

install(FILES ${CMAKE_CURRENT_BINARY_DIR}/src/libuvgvpccenc/uvgvpccenc.pc DESTINATION ${CMAKE_INSTALL_LIBDIR}/pkgconfig)
install(TARGETS uvgVPCCenc DESTINATION ${CMAKE_INSTALL_BINDIR})
install(TARGETS uvgvpccenc
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY ${CMAKE_SOURCE_DIR}/src/libuvgvpccenc/include/uvgvpccenc DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

# Include test configuration script
if(ENABLE_TESTING)
    enable_testing()
    add_subdirectory(tests)
endif()
