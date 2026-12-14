message(DEBUG "./src/lib/patchGeneration/cmake")

add_library(kdLibrary STATIC
    kdTree.cpp
)

target_link_libraries(kdLibrary
    PUBLIC
        uvgutils
        nanoflann::nanoflann
        nanoflann_examples
)

set(CMAKE_CXX_CLANG_TIDY "${CLANG_TIDY_DEFAULT}")

# Define the library
add_library(patchGenerationLibrary STATIC
    patchGeneration.cpp
    normalComputation.cpp
    normalOrientation.cpp
    ppiSegmentation.cpp
    patchSegmentation.cpp
    slicingComputation.cpp
)

target_link_libraries(patchGenerationLibrary
    PUBLIC
        uvgutils
    PRIVATE
        kdLibrary
)

# Include directories for headers
# target_include_directories(patchGenerationLibrary PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

# Optionally, add additional configurations, dependencies, or options
