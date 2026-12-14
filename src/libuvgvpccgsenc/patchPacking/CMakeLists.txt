message(DEBUG "./src/libuvgvpccgsenc/patchPacking/cmake")

add_library(gsPatchPackingLibrary STATIC
    patchPacking.cpp
)

target_link_libraries(gsPatchPackingLibrary
    PUBLIC
    uvgutils
)

