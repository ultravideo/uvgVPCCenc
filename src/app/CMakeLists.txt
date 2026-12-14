message(DEBUG "./src/app/cmake")

# Take care of external dependencies (e.g. uvgV3CRTP)
include(dependencies/FindDependencies.cmake)

add_library(getoptLibrary STATIC
    extras/getopt.c
)

set(CMAKE_CXX_CLANG_TIDY "${CLANG_TIDY_DEFAULT}")

# Define the executable
add_executable(uvgVPCCenc
    uvgVPCCencAppExample.cpp
    cli.cpp
)

target_compile_options(getoptLibrary PRIVATE -fPIC)

target_link_libraries(uvgVPCCenc PRIVATE uvgutils)
target_link_libraries(uvgVPCCenc PRIVATE uvgvpccenc)
target_link_libraries(uvgVPCCenc PRIVATE uvgvpccgsenc)
target_link_libraries(uvgVPCCenc PRIVATE uvgformat)

# Add uvgV3CRTP to link targets if enabled
if(ENABLE_V3CRTP)
    target_link_libraries(uvgVPCCenc PRIVATE uvgv3crtp)
    # Include define to uvgVPCCenc so uvgV3CRTP code is included
    target_compile_definitions(uvgVPCCenc PRIVATE ENABLE_V3CRTP)
endif()

# Define installation destinations
install(TARGETS uvgVPCCenc DESTINATION bin)
