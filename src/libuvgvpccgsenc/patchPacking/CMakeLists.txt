message(DEBUG "./src/libuvgvpccgsenc/patchPacking/cmake")

add_library(gsPatchPackingLibrary STATIC
    patchPacking.cpp
)

target_link_libraries(gsPatchPackingLibrary
    PUBLIC
    uvgutils
)

target_compile_options(gsPatchPackingLibrary PRIVATE -fPIC)
