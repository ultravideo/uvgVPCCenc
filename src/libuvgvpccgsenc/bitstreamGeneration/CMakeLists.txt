message(DEBUG "./src/libuvgvpccgsenc/bitstreamGeneration/cmake")

add_library(gsBitstreamGenerationLibrary STATIC
    bitstreamGeneration.cpp
    vps.cpp
    atlas_context.cpp
)

target_link_libraries(gsBitstreamGenerationLibrary
    PUBLIC
        libuvgv3cbitstream
        uvgutils
)

target_compile_options(gsBitstreamGenerationLibrary PRIVATE -fPIC)
