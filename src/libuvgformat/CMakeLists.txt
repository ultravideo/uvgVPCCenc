message(DEBUG "./src/libuvgformat/cmake")

include_directories(${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/include)

if(UVG_LOG_LEVEL_PRESET)
  add_compile_definitions(UVG_LOG_LEVEL=LogLevel::${UVG_LOG_LEVEL_PRESET})
endif()

set(LIB_SOURCES
    uvgformat.cpp
    io/plyLoader.cpp
    io/gsPlyExtract.cpp
    utils/parameters.cpp
    adaptation/voxelization.cpp
    adaptation/gsQuantization.cpp
    adaptation/gsShKlt.cpp
    adaptation/gsScalePowerTransform.cpp
)

if(BUILD_SHARED_LIBS)
  add_library(uvgformat SHARED ${LIB_SOURCES})
else()
  add_library(uvgformat STATIC ${LIB_SOURCES})
endif()

target_link_libraries(uvgformat PRIVATE miniplyLibrary uvgutils)
if(ENABLE_IMPORTANCE_SCORES)
  target_link_libraries(uvgformat PRIVATE uvgimportance)
  target_compile_definitions(uvgformat PRIVATE UVG_ENABLE_IMPORTANCE_SCORES)
endif()

if(TARGET miniplyLibrary)
  target_compile_options(miniplyLibrary PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-fno-sanitize=alignment>)
endif()

# Include directories for headers
target_include_directories(uvgformat PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
