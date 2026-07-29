cmake_minimum_required(VERSION 3.16)
project(blf2mcap CXX)

# ============================================================================
# Project Settings
# ============================================================================
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ============================================================================
# Options
# ============================================================================
option(BUILD_SHARED_LIBS "Build shared libraries" OFF)

# ============================================================================
# Dependencies
# ============================================================================

# Threads (required by vector_blf)
find_package(Threads REQUIRED)

# ZLIB (for vector_blf)
find_package(ZLIB REQUIRED)

# ============================================================================
# Vector BLF Library - submodule from thirdparty/vector_blf
# ============================================================================
set(VECTOR_BLF_PATH "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/vector_blf/src/Vector/BLF")
set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
set(OPTION_RUN_DOXYGEN OFF CACHE BOOL "" FORCE)
set(OPTION_BUILD_TESTS OFF CACHE BOOL "" FORCE)

# IMPORTANT: Include path must be vector_blf/src so that
# #include <Vector/BLF/config.h> resolves to:
# <build_dir>/vector_blf/src/Vector/BLF/config.h
include_directories(BEFORE SYSTEM
    "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/vector_blf/src"
    "${CMAKE_BINARY_DIR}/vector_blf/src"
)

add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/vector_blf"
                 "${CMAKE_BINARY_DIR}/vector_blf" EXCLUDE_FROM_ALL)

# ============================================================================
# Source Files
# ============================================================================
set(SOURCES
    src/main.cpp
    src/blf_reader.cpp
    src/dbc_parser.cpp
    src/mcap_writer.cpp
)

set(HEADERS
    src/blf_reader.h
    src/dbc_parser.h
    src/mcap_writer.h
)

# ============================================================================
# Executable
# ============================================================================
add_executable(blf2mcap ${SOURCES} ${HEADERS})

# Include directories
target_include_directories(blf2mcap PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty
    ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/vector_blf/src
)

# Link Libraries
target_link_libraries(blf2mcap PRIVATE
    Vector_BLF
    ZLIB::ZLIB
    Threads::Threads
)

# ============================================================================
# Installation
# ============================================================================
install(TARGETS blf2mcap RUNTIME DESTINATION bin)

# ============================================================================
# Print Summary
# ============================================================================
message(STATUS "")
message(STATUS "=== blf2mcap Configuration Summary ===")
message(STATUS "Source directory: ${CMAKE_CURRENT_SOURCE_DIR}")
message(STATUS "Binary directory: ${CMAKE_CURRENT_BINARY_DIR}")
message(STATUS "C++ standard: ${CMAKE_CXX_STANDARD}")
message(STATUS "Vector BLF library: ${VECTOR_BLF_PATH}/libVector_BLF.so")
message(STATUS "Installation prefix: ${CMAKE_INSTALL_PREFIX}")
message(STATUS "===================================")
message(STATUS "")