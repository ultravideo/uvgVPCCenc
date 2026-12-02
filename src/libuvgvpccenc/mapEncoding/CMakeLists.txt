message(DEBUG "./src/lib/mapEncoding/cmake")

add_library(catchLibLogLibrary STATIC
    catchLibLog.cpp
)

target_link_libraries(catchLibLogLibrary
    PUBLIC
        uvgutils
)

set(CMAKE_CXX_CLANG_TIDY "${CLANG_TIDY_DEFAULT}")

# Define the library
add_library(mapEncodingLibrary STATIC
    mapEncoding.cpp
    catchLibLog.cpp
    abstract2DMapEncoder.cpp
    encoderKvazaar.cpp
)

target_link_libraries(mapEncodingLibrary
    PUBLIC
        uvgutils
)

# FFmpeg 2D encoders (ENABLE_FFMPEG): the encoders of libavcodec. LINK_FFMPEG is private to this library, the rest of uvgVPCCenc asks
# MapEncoding::isFFmpegAvailable.
if(ENABLE_FFMPEG)
    find_package(PkgConfig QUIET)
    if(PKG_CONFIG_FOUND)
        pkg_check_modules(FFMPEG QUIET IMPORTED_TARGET libavcodec libavutil)
    endif()
    if(NOT FFMPEG_FOUND)
        message(FATAL_ERROR
            "ENABLE_FFMPEG is ON but the FFmpeg development libraries (libavcodec and libavutil, found with pkg-config) are not installed.\n"
            "On Debian/Ubuntu: sudo apt install pkg-config libavcodec-dev libavutil-dev\n"
            "Or configure without them: -DENABLE_FFMPEG=OFF")
    endif()
    message(STATUS "FFmpeg 2D encoders: libavcodec ${FFMPEG_libavcodec_VERSION}, libavutil ${FFMPEG_libavutil_VERSION}")
    target_sources(mapEncodingLibrary PRIVATE encoderFFmpeg.cpp)
    target_link_libraries(mapEncodingLibrary PRIVATE PkgConfig::FFMPEG)
    target_compile_definitions(mapEncodingLibrary PRIVATE LINK_FFMPEG)
endif()

set(CMAKE_CXX_CLANG_TIDY "${CLANG_TIDY_DEFAULT}")

# Include directories for headers
target_include_directories(mapEncodingLibrary PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${KVAZAAR_INCLUDE_DIR})

# Optionally, add additional configurations, dependencies, or options
add_dependencies(mapEncodingLibrary kvazaar)
target_compile_options(mapEncodingLibrary PRIVATE -fPIC)
target_link_libraries(mapEncodingLibrary PUBLIC ${KVAZAAR_LIBRARY} ${KVAZAAR_STDIO_LIB})

# TODO(lf): following line might be useless (#gg)
target_compile_options(catchLibLogLibrary PRIVATE -fPIC)
