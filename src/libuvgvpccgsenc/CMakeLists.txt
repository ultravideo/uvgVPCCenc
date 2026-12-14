message(DEBUG "./src/libuvgvpccgsenc/cmake")

include_directories(${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_SOURCE_DIR}/src/libuvgformat/include
                    ${CMAKE_SOURCE_DIR}/src/libuvgv3cbitstream/include/uvgv3cbitstream)

if(UVG_LOG_LEVEL_PRESET)
  add_compile_definitions(UVG_LOG_LEVEL=LogLevel::${UVG_LOG_LEVEL_PRESET})
endif()

# The encoder library (uvgvpccgsenc) is added with its API once all its stages are in.
add_subdirectory(utils)
add_subdirectory(bitstreamGeneration)
add_subdirectory(patchGeneration)
add_subdirectory(patchPacking)
add_subdirectory(mapEncoding)
add_subdirectory(mapGeneration)
