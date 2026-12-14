message(DEBUG "./src/libuvgvpccgsenc/mapGeneration/cmake")

add_library(gsMapGenerationLibrary STATIC
    mapGeneration.cpp
)

target_link_libraries(gsMapGenerationLibrary
    PUBLIC
    uvgutils
)

target_compile_options(gsMapGenerationLibrary PRIVATE -fPIC)
