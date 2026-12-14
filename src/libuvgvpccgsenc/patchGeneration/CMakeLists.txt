message(DEBUG "./src/libuvgvpccgsenc/patchGeneration/cmake")

add_library(gsPatchGenerationLibrary STATIC
    patchGeneration.cpp
)

target_link_libraries(gsPatchGenerationLibrary
    PUBLIC
    uvgutils
    PRIVATE
    nanoflann::nanoflann
)

target_compile_options(gsPatchGenerationLibrary PRIVATE -fPIC)
