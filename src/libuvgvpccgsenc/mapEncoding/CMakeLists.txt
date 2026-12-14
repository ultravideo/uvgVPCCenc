message(DEBUG "./src/libuvgvpccgsenc/mapEncoding/cmake")

# Reuse the kvazaar build from dependencies/ (KVAZAAR_LIBRARY, KVAZAAR_STDIO_LIB,
# KVAZAAR_INCLUDE_DIR and the 'kvazaar' ExternalProject target are all set there).

set(CMAKE_CXX_CLANG_TIDY "${CLANG_TIDY_DEFAULT}")

add_library(gsMapEncodingLibrary STATIC
    mapEncoding.cpp
    mapEncodingStrategy.cpp
    catchLibLog.cpp
    encoderKvazaar.cpp
)

target_link_libraries(gsMapEncodingLibrary
    PUBLIC
        uvgutils
)

target_include_directories(gsMapEncodingLibrary PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${KVAZAAR_INCLUDE_DIR}
)

add_dependencies(gsMapEncodingLibrary kvazaar)
target_compile_options(gsMapEncodingLibrary PRIVATE -fPIC)
target_compile_definitions(gsMapEncodingLibrary PRIVATE KVZ_BIT_DEPTH=10)
target_link_libraries(gsMapEncodingLibrary PUBLIC ${KVAZAAR_LIBRARY} ${KVAZAAR_STDIO_LIB})
