message(DEBUG "./src/lib/bitstreamGeneration/cmake")

add_library(bitstreamGeneration STATIC
    vps.cpp
    atlas_context.cpp
    bitstreamGeneration.cpp
)

target_link_libraries(bitstreamGeneration
    PUBLIC
        libuvgv3cbitstream
        mapEncodingLibrary
        uvgutils
)

target_include_directories(bitstreamGeneration PRIVATE ${CMAKE_SOURCE_DIR}/src/libuvgv3cbitstream/include)
target_compile_options(bitstreamGeneration PRIVATE -fPIC)
