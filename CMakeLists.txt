# CUAS Radar Multi-Target Tracker
# CMake Build Configuration
#
# Cross-platform support: Windows and Linux
#
# Build commands (Linux):
#   mkdir build && cd build
#   cmake ..
#   make -j$(nproc)
#
# Build commands (Windows with MSVC):
#   mkdir build && cd build
#   cmake ..
#   cmake --build . --config Release
#
# Build commands (Windows with MinGW):
#   mkdir build && cd build
#   cmake -G "MinGW Makefiles" ..
#   mingw32-make
#
# To build with debug symbols:
#   cmake -DCMAKE_BUILD_TYPE=Debug ..
#
# To enable sanitizers (Linux/macOS only):
#   cmake -DENABLE_SANITIZERS=ON ..

cmake_minimum_required(VERSION 3.14)
project(cuas_tracker VERSION 1.0.0 LANGUAGES CXX)

# C++17 required
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# Options
option(ENABLE_SANITIZERS "Enable address and undefined behavior sanitizers (Linux/macOS only)" OFF)
option(BUILD_TESTS "Build test harness applications" ON)

#=============================================================================
# Platform detection and configuration
#=============================================================================

if(WIN32)
    message(STATUS "Platform: Windows")
    add_definitions(-DNOMINMAX)
    add_definitions(-DWIN32_LEAN_AND_MEAN)
    add_definitions(-D_CRT_SECURE_NO_WARNINGS)
    add_definitions(-D_WINSOCK_DEPRECATED_NO_WARNINGS)
    
    # Use Unicode on Windows
    add_definitions(-DUNICODE -D_UNICODE)
    
    # MSVC-specific settings
    if(MSVC)
        # Warning level 4
        add_compile_options(/W4)
        # Enable standards-conforming mode
        add_compile_options(/permissive-)
        # Use static runtime for standalone executables
        # set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
        
        # Disable specific warnings
        add_compile_options(/wd4100)  # unreferenced formal parameter
        add_compile_options(/wd4189)  # local variable initialized but not referenced
        
        # Enable math defines (M_PI, etc.)
        add_definitions(-D_USE_MATH_DEFINES)
    endif()
    
    # MinGW-specific settings
    if(MINGW)
        add_compile_options(-Wall -Wextra -Wpedantic)
        add_definitions(-D_USE_MATH_DEFINES)
    endif()
    
elseif(UNIX)
    if(APPLE)
        message(STATUS "Platform: macOS")
    else()
        message(STATUS "Platform: Linux")
    endif()
    
    # Compiler flags
    add_compile_options(-Wall -Wextra -Wpedantic)
    
    if(CMAKE_BUILD_TYPE STREQUAL "Debug")
        add_compile_options(-g -O0)
        add_definitions(-DDEBUG)
    else()
        add_compile_options(-O3)
        add_definitions(-DNDEBUG)
    endif()
    
    # Sanitizers (Linux/macOS only)
    if(ENABLE_SANITIZERS)
        add_compile_options(-fsanitize=address,undefined)
        add_link_options(-fsanitize=address,undefined)
    endif()
endif()

#=============================================================================
# Dependencies
#=============================================================================

# Threads (cross-platform)
find_package(Threads REQUIRED)

# Winsock on Windows
if(WIN32)
    set(PLATFORM_LIBS ws2_32)
else()
    set(PLATFORM_LIBS "")
endif()

#=============================================================================
# Include directories
#=============================================================================

# New include directory structure
include_directories(
    ${CMAKE_SOURCE_DIR}/include
)

# For backward compatibility, also include old tracker directory
include_directories(
    ${CMAKE_SOURCE_DIR}/tracker
)

#=============================================================================
# Tracker headers
#=============================================================================

set(TRACKER_HEADERS
    # Core
    include/cuas/tracker/core/platform.hpp
    include/cuas/tracker/core/types.hpp
    include/cuas/tracker/core/matrix.hpp
    include/cuas/tracker/core/memory_pool.hpp
    include/cuas/tracker/core/logger.hpp
    include/cuas/tracker/core/interfaces.hpp
    
    # Config
    include/cuas/tracker/config/config.hpp
    
    # I/O
    include/cuas/tracker/io/udp_transport.hpp
    
    # Pipeline
    include/cuas/tracker/pipeline/preprocessing.hpp
    include/cuas/tracker/pipeline/track_manager.hpp
    include/cuas/tracker/pipeline/tracker_pipeline.hpp
    
    # Clustering
    include/cuas/tracker/clustering/dbscan.hpp
    
    # Filters
    include/cuas/tracker/filters/ekf.hpp
    include/cuas/tracker/filters/imm.hpp
    include/cuas/tracker/filters/particle_filter.hpp
    include/cuas/tracker/filters/mht.hpp
    
    # Association
    include/cuas/tracker/association/associator.hpp
    
    # Classification
    include/cuas/tracker/classification/classifier.hpp
)

#=============================================================================
# Tracker source files (implementation)
#=============================================================================

set(TRACKER_SOURCES
    # Core
    src/core/types.cpp
    src/core/interfaces.cpp
    src/core/logger.cpp
    
    # Config
    src/config/config.cpp
    
    # I/O
    src/io/udp_transport.cpp
    
    # Pipeline
    src/pipeline/preprocessing.cpp
    src/pipeline/track_manager.cpp
    src/pipeline/tracker_pipeline.cpp
    
    # Clustering
    src/clustering/dbscan.cpp
    
    # Filters
    src/filters/ekf.cpp
    src/filters/imm.cpp
    src/filters/particle_filter.cpp
    src/filters/mht.cpp
    
    # Association
    src/association/associator.cpp
    
    # Classification
    src/classification/classifier.cpp
)

#=============================================================================
# Main tracker executable
#=============================================================================

add_executable(cuas_tracker
    src/main.cpp
    ${TRACKER_SOURCES}
)

target_link_libraries(cuas_tracker
    Threads::Threads
    ${PLATFORM_LIBS}
)

# Set output directory
set_target_properties(cuas_tracker PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin
)

#=============================================================================
# Test harness
#=============================================================================

if(BUILD_TESTS)
    # DSP Detection Sender
    add_executable(dsp_sender
        test/dsp_sender.cpp
        ${TRACKER_SOURCES}
    )
    
    target_link_libraries(dsp_sender
        Threads::Threads
        ${PLATFORM_LIBS}
    )
    
    set_target_properties(dsp_sender PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin
    )
    
    # Track Display Receiver
    add_executable(track_receiver
        test/track_receiver.cpp
        ${TRACKER_SOURCES}
    )
    
    target_link_libraries(track_receiver
        Threads::Threads
        ${PLATFORM_LIBS}
    )
    
    set_target_properties(track_receiver PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin
    )
endif()

#=============================================================================
# Installation
#=============================================================================

# Install tracker executable
install(TARGETS cuas_tracker
    RUNTIME DESTINATION bin
)

# Install headers (for library usage)
install(DIRECTORY include/cuas/
    DESTINATION include/cuas
    FILES_MATCHING PATTERN "*.hpp"
)

# Install test tools
if(BUILD_TESTS)
    install(TARGETS dsp_sender track_receiver
        RUNTIME DESTINATION bin
    )
endif()

# Sample configuration
install(FILES config/tracker_config.yaml
    DESTINATION etc/cuas_tracker
    OPTIONAL
)

#=============================================================================
# Build summary
#=============================================================================

message(STATUS "")
message(STATUS "===========================================")
message(STATUS "CUAS Radar Multi-Target Tracker v${PROJECT_VERSION}")
message(STATUS "===========================================")
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")
message(STATUS "C++ Standard: ${CMAKE_CXX_STANDARD}")
message(STATUS "Compiler: ${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}")
if(WIN32)
    if(MSVC)
        message(STATUS "Generator: MSVC")
    elseif(MINGW)
        message(STATUS "Generator: MinGW")
    endif()
endif()
message(STATUS "Sanitizers: ${ENABLE_SANITIZERS}")
message(STATUS "Build tests: ${BUILD_TESTS}")
message(STATUS "Install prefix: ${CMAKE_INSTALL_PREFIX}")
message(STATUS "===========================================")
message(STATUS "")
