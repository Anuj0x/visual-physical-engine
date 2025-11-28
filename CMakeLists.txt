# Modern Vienna Physics Engine CMake Configuration
cmake_minimum_required(VERSION 3.20)
project(ViennaPhysicsEngine
    VERSION 2.0.0
    DESCRIPTION "Modern C++20 Physics Engine for Educational and Game Development"
    LANGUAGES CXX
)

# Set C++ standard
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Build options
option(VPE_BUILD_EXAMPLES "Build example programs" ON)
option(VPE_BUILD_TESTS "Build test suite" ON)
option(VPE_ENABLE_SIMD "Enable SIMD optimizations" OFF)
option(VPE_DOUBLE_PRECISION "Use double precision floating point" OFF)

# Compiler warnings and optimizations
if(MSVC)
    add_compile_options(/W4 /permissive-)
    if(VPE_ENABLE_SIMD)
        add_compile_options(/arch:AVX2)
    endif()
else()
    add_compile_options(-Wall -Wextra -Wpedantic -Wno-unused-parameter)
    if(VPE_ENABLE_SIMD)
        add_compile_options(-march=native)
    endif()
endif()

# Precision configuration
if(VPE_DOUBLE_PRECISION)
    add_compile_definitions(VPE_DOUBLE_ACCURACY)
else()
    add_compile_definitions(VPE_SINGLE_ACCURACY)
endif()

# Find dependencies
find_package(glm REQUIRED)
if(NOT glm_FOUND)
    message(FATAL_ERROR "GLM library not found. Please install GLM.")
endif()

# VPE Library
add_library(vpe INTERFACE)
target_include_directories(vpe INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(vpe INTERFACE glm::glm)
target_compile_features(vpe INTERFACE cxx_std_20)

# Examples
if(VPE_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

# Tests
if(VPE_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

# Installation
install(DIRECTORY include/ DESTINATION include)
install(TARGETS vpe EXPORT VPEConfig)
install(EXPORT VPEConfig DESTINATION lib/cmake/VPE)
export(TARGETS vpe FILE VPEConfig.cmake)

# Documentation
find_package(Doxygen)
if(Doxygen_FOUND)
    set(DOXYGEN_GENERATE_HTML YES)
    set(DOXYGEN_GENERATE_MAN YES)
    set(DOXYGEN_OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/docs)
    doxygen_add_docs(docs include/ COMMENT "Generate VPE documentation")
endif()

# Package configuration
include(CMakePackageConfigHelpers)
write_basic_package_version_file(
    VPEConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)

configure_package_config_file(
    cmake/VPEConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/VPEConfig.cmake
    INSTALL_DESTINATION lib/cmake/VPE
)
