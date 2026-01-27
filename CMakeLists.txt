# CUAS Radar Multi-Target Tracker
# CMake Build Configuration
#
# Build commands:
#   mkdir build && cd build
#   cmake ..
#   make -j$(nproc)
#
# To build with debug symbols:
#   cmake -DCMAKE_BUILD_TYPE=Debug ..
#
# To enable sanitizers:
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
option(ENABLE_SANITIZERS "Enable address and undefined behavior sanitizers" OFF)
option(BUILD_TESTS "Build test harness applications" ON)

# Compiler flags
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra -Wpedantic")
set(CMAKE_CXX_FLAGS_DEBUG "-g -O0 -DDEBUG")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG")

if(ENABLE_SANITIZERS)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fsanitize=address,undefined")
    set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -fsanitize=address,undefined")
endif()

# Required libraries
find_package(Threads REQUIRED)

# Include directories
include_directories(
    ${CMAKE_SOURCE_DIR}/tracker
)

# Tracker library (header-only, but we can create an object library for faster builds)
set(TRACKER_HEADERS
    tracker/core/types.hpp
    tracker/core/matrix.hpp
    tracker/core/memory_pool.hpp
    tracker/core/logger.hpp
    tracker/core/interfaces.hpp
    tracker/config/config.hpp
    tracker/io/udp_transport.hpp
    tracker/pipeline/preprocessing.hpp
    tracker/pipeline/track_manager.hpp
    tracker/pipeline/tracker_pipeline.hpp
    tracker/clustering/dbscan.hpp
    tracker/filters/ekf.hpp
    tracker/filters/imm.hpp
    tracker/filters/particle_filter.hpp
    tracker/filters/mht.hpp
    tracker/association/associator.hpp
    tracker/classification/classifier.hpp
)

# Main tracker executable
add_executable(cuas_tracker
    tracker/main.cpp
)

target_link_libraries(cuas_tracker
    Threads::Threads
)

# Install tracker
install(TARGETS cuas_tracker
    RUNTIME DESTINATION bin
)

# Install headers (for library usage)
install(DIRECTORY tracker/
    DESTINATION include/cuas_tracker
    FILES_MATCHING PATTERN "*.hpp"
)

# Test harness
if(BUILD_TESTS)
    # DSP Detection Sender
    add_executable(dsp_sender
        test/dsp_sender.cpp
    )
    
    target_link_libraries(dsp_sender
        Threads::Threads
    )
    
    # Track Display Receiver
    add_executable(track_receiver
        test/track_receiver.cpp
    )
    
    target_link_libraries(track_receiver
        Threads::Threads
    )
    
    # Install test tools
    install(TARGETS dsp_sender track_receiver
        RUNTIME DESTINATION bin
    )
endif()

# Sample configuration
install(FILES config/tracker_config.yaml
    DESTINATION etc/cuas_tracker
    OPTIONAL
)

# Print build summary
message(STATUS "")
message(STATUS "CUAS Radar Multi-Target Tracker v${PROJECT_VERSION}")
message(STATUS "===========================================")
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")
message(STATUS "C++ Standard: ${CMAKE_CXX_STANDARD}")
message(STATUS "Sanitizers: ${ENABLE_SANITIZERS}")
message(STATUS "Build tests: ${BUILD_TESTS}")
message(STATUS "Install prefix: ${CMAKE_INSTALL_PREFIX}")
message(STATUS "")
