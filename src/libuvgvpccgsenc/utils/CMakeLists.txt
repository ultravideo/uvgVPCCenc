message(DEBUG "./src/libuvgvpccgsenc/utils/cmake")

add_library(gsUtilsLibrary STATIC
    types.cpp
    parameters.cpp
    commonMemory.cpp
    gsMapPacking.cpp
    preset.cpp
)

target_link_libraries(gsUtilsLibrary
    PUBLIC
    uvgutils
)

target_compile_options(gsUtilsLibrary PRIVATE -fPIC)
