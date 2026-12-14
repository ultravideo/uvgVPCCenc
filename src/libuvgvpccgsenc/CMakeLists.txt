message(DEBUG "./src/libuvgvpccgsenc/cmake")

include_directories(${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_SOURCE_DIR}/src/libuvgformat/include
                    ${CMAKE_SOURCE_DIR}/src/libuvgv3cbitstream/include/uvgv3cbitstream)

if(UVG_LOG_LEVEL_PRESET)
  add_compile_definitions(UVG_LOG_LEVEL=LogLevel::${UVG_LOG_LEVEL_PRESET})
endif()

configure_file(version.cpp.in version.cpp)

add_subdirectory(utils)
add_subdirectory(bitstreamGeneration)
add_subdirectory(patchGeneration)
add_subdirectory(patchPacking)
add_subdirectory(mapEncoding)
add_subdirectory(mapGeneration)

set(LIB_SOURCES
    version.cpp
    uvgvpccgsenc.cpp
)

if(BUILD_SHARED_LIBS)
  add_library(uvgvpccgsenc SHARED ${LIB_SOURCES})
else()
  add_library(uvgvpccgsenc STATIC ${LIB_SOURCES})
endif()

target_link_libraries(uvgvpccgsenc
    gsBitstreamGenerationLibrary
    gsPatchGenerationLibrary
    gsPatchPackingLibrary
    gsMapEncodingLibrary
    gsMapGenerationLibrary
    gsUtilsLibrary
    uvgformat
    uvgutils
)

target_include_directories(uvgvpccgsenc PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
