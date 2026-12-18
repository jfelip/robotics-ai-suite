# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.10)

project(tsdf_esdf_cpu VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_POSITION_INDEPENDENT_CODE ON)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Keep Eigen-containing public types ABI-compatible with ordinary STL
# containers across optimized and ROS translation units.
add_compile_definitions(EIGEN_DONT_VECTORIZE=1 EIGEN_MAX_ALIGN_BYTES=16)

include(CTest)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

option(TSDF_ESDF_BUILD_EXAMPLES "Build standalone C++ examples" OFF)
option(TSDF_ESDF_ENABLE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
option(TSDF_ESDF_ENABLE_NATIVE_OPTIMIZATION
  "Enable -march=native and -mtune=native for performance builds" OFF)
option(TSDF_ESDF_DISABLE_AUTO_VECTORIZATION
  "Disable compiler auto-vectorization for a scalar comparison profile" OFF)
option(TSDF_ESDF_ENABLE_AVX2
  "Compile the optional AVX2 TSDF kernel; keep OFF for portable edge binaries" OFF)
option(TSDF_ESDF_FORCE_SSE2_PROFILE
  "Force the x86 TSDF target to SSE2 and disable AVX-family instructions" OFF)

function(tsdf_esdf_enable_strict_warnings target_name)
  target_compile_options(${target_name} PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror
    -Wconversion
    -Wsign-conversion
    -Wshadow
    -Wold-style-cast
    -Woverloaded-virtual
    -Wnon-virtual-dtor
    -Wcast-align
    -Wcast-qual
    -Wformat=2
    -Wundef
    -Wdouble-promotion
    -Wnull-dereference
    -Wswitch-enum
    -Wfloat-equal)
  if(TSDF_ESDF_ENABLE_NATIVE_OPTIMIZATION AND
      CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang|AppleClang")
    target_compile_options(${target_name} PRIVATE
      -O3 -march=native -mtune=native -ffp-contract=off
      -fno-associative-math -fno-reciprocal-math)
    target_compile_definitions(${target_name} PRIVATE EIGEN_DONT_VECTORIZE=1)
  elseif(TSDF_ESDF_ENABLE_NATIVE_OPTIMIZATION)
    message(WARNING "Native optimization requested but compiler does not support GCC/Clang flags")
  endif()
  if(TSDF_ESDF_DISABLE_AUTO_VECTORIZATION)
    target_compile_options(${target_name} PRIVATE -fno-tree-vectorize)
    target_compile_definitions(${target_name} PRIVATE TSDF_ESDF_SCALAR_PROFILE=1)
  endif()
  if(TSDF_ESDF_ENABLE_SANITIZERS)
    target_compile_options(${target_name} PRIVATE
      -fsanitize=address,undefined -fno-omit-frame-pointer)
    set_property(TARGET ${target_name} APPEND_STRING PROPERTY
      LINK_FLAGS " -fsanitize=address,undefined")
  endif()
endfunction()

find_package(Eigen3 3.3 QUIET NO_MODULE)
find_package(Threads REQUIRED)

add_library(tsdf_esdf_core
  src/geometry/grid.cpp
  src/geometry/transform.cpp
  src/input/camera_model.cpp
  src/input/depth_image.cpp
  src/input/capture_contract.cpp
  src/field/tsdf_volume.cpp
  src/field/esdf_volume.cpp
  src/field/configuration_fingerprint.cpp)

target_include_directories(tsdf_esdf_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)

if(Eigen3_FOUND)
  target_link_libraries(tsdf_esdf_core PUBLIC Eigen3::Eigen)
else()
  find_path(EIGEN3_INCLUDE_DIR Eigen/Core
    PATHS /usr/include/eigen3 /usr/local/include/eigen3
    REQUIRED)
  target_include_directories(tsdf_esdf_core PUBLIC
    $<BUILD_INTERFACE:${EIGEN3_INCLUDE_DIR}>)
endif()

tsdf_esdf_enable_strict_warnings(tsdf_esdf_core)

add_library(tsdf_esdf_tsdf
  src/tsdf/tsdf_integrator_reference.cpp
  src/tsdf/tsdf_integrator_cached.cpp
  src/tsdf/tsdf_integrator_simd.cpp
  src/tsdf/tsdf_multiview_fusion.cpp
  src/tsdf/tsdf_robot_mask.cpp
  src/tsdf/robot_mask_provider.cpp
  src/tsdf/packed_robot_mask.cpp)
target_link_libraries(tsdf_esdf_tsdf PUBLIC tsdf_esdf_core)
tsdf_esdf_enable_strict_warnings(tsdf_esdf_tsdf)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64|amd64")
  target_compile_definitions(tsdf_esdf_tsdf PRIVATE TSDF_ESDF_USE_SSE2=1)
  if(TSDF_ESDF_FORCE_SSE2_PROFILE)
    target_compile_options(tsdf_esdf_tsdf PRIVATE
      -msse2 -mno-avx -mno-avx2 -mno-avx512f)
  endif()
endif()
if(TSDF_ESDF_ENABLE_AVX2 AND CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64|amd64")
  target_compile_options(tsdf_esdf_tsdf PUBLIC -mavx2)
  target_compile_definitions(tsdf_esdf_tsdf PUBLIC TSDF_ESDF_USE_AVX2=1)
elseif(TSDF_ESDF_ENABLE_AVX2)
  message(WARNING "AVX2 requested on a non-x86-64 target; disabling AVX2 kernel")
endif()

add_library(tsdf_esdf_esdf
  src/esdf/esdf_calculator_wavefront.cpp
  src/esdf/esdf_calculator_euclidean.cpp
  src/esdf/esdf_query_reference.cpp
  src/esdf/esdf_field_generation.cpp
  src/esdf/esdf_field_query.cpp)
target_link_libraries(tsdf_esdf_esdf PUBLIC tsdf_esdf_tsdf)
tsdf_esdf_enable_strict_warnings(tsdf_esdf_esdf)

add_library(tsdf_esdf_surface
  src/surface/surface.cpp
  src/surface/marching_cubes_reference.cpp
  src/surface/surface_marker_geometry.cpp)
target_link_libraries(tsdf_esdf_surface PUBLIC tsdf_esdf_tsdf)
tsdf_esdf_enable_strict_warnings(tsdf_esdf_surface)

add_library(tsdf_esdf_snapshot
  src/snapshot/field_snapshot.cpp)
target_link_libraries(tsdf_esdf_snapshot PUBLIC tsdf_esdf_surface)
tsdf_esdf_enable_strict_warnings(tsdf_esdf_snapshot)

if(BUILD_TESTING OR TSDF_ESDF_BUILD_EXAMPLES)
  add_library(tsdf_esdf_synthetic
    src/synthetic/ray.cpp
    src/synthetic/sphere.cpp
    src/synthetic/scene.cpp
    src/synthetic/ground_truth_field.cpp
    src/synthetic/depth_generator.cpp)
  target_link_libraries(tsdf_esdf_synthetic PUBLIC tsdf_esdf_core)
  tsdf_esdf_enable_strict_warnings(tsdf_esdf_synthetic)
endif()

if(TSDF_ESDF_BUILD_EXAMPLES)
  add_executable(tsdf_esdf_hello_world examples/hello_world/main.cpp)
  target_link_libraries(tsdf_esdf_hello_world PRIVATE
    tsdf_esdf_surface tsdf_esdf_esdf tsdf_esdf_synthetic)
  tsdf_esdf_enable_strict_warnings(tsdf_esdf_hello_world)

  add_executable(tsdf_esdf_consumer_example examples/esdf_consumer/main.cpp)
  target_link_libraries(tsdf_esdf_consumer_example PRIVATE tsdf_esdf_esdf)
  tsdf_esdf_enable_strict_warnings(tsdf_esdf_consumer_example)
endif()

function(tsdf_esdf_add_unit_test test_name source_file)
  set(target_name "tsdf_esdf_${test_name}_test")
  add_executable(${target_name} ${source_file})
  target_link_libraries(${target_name} PRIVATE ${ARGN})
  target_compile_options(${target_name} PRIVATE -UNDEBUG)
  tsdf_esdf_enable_strict_warnings(${target_name})
  add_test(NAME ${test_name} COMMAND ${target_name})
endfunction()

if(BUILD_TESTING)
  tsdf_esdf_add_unit_test(geometry tests/geometry_test.cpp tsdf_esdf_core)
  tsdf_esdf_add_unit_test(api_edge tests/api_edge_test.cpp tsdf_esdf_core)
  tsdf_esdf_add_unit_test(synthetic_oracle tests/synthetic_oracle_test.cpp tsdf_esdf_synthetic)
  tsdf_esdf_add_unit_test(tsdf_reference tests/tsdf_reference_test.cpp
    tsdf_esdf_tsdf tsdf_esdf_synthetic)
  tsdf_esdf_add_unit_test(tsdf_multiview_fusion tests/tsdf_multiview_fusion_test.cpp
    tsdf_esdf_esdf tsdf_esdf_tsdf tsdf_esdf_synthetic)
  tsdf_esdf_add_unit_test(tsdf_cached tests/tsdf_cached_test.cpp
    tsdf_esdf_tsdf tsdf_esdf_surface tsdf_esdf_synthetic)
  tsdf_esdf_add_unit_test(tsdf_simd tests/tsdf_simd_test.cpp
    tsdf_esdf_tsdf tsdf_esdf_esdf tsdf_esdf_surface tsdf_esdf_synthetic)
  tsdf_esdf_add_unit_test(esdf_wavefront tests/esdf_wavefront_test.cpp tsdf_esdf_esdf)
  tsdf_esdf_add_unit_test(esdf_query tests/esdf_query_test.cpp
    tsdf_esdf_esdf tsdf_esdf_synthetic)
  tsdf_esdf_add_unit_test(esdf_field_query_contract tests/esdf_field_query_contract_test.cpp
    tsdf_esdf_esdf)
  tsdf_esdf_add_unit_test(esdf_field_generation_lifecycle
    tests/esdf_field_generation_lifecycle_test.cpp
    tsdf_esdf_esdf Threads::Threads)
  tsdf_esdf_add_unit_test(esdf_euclidean tests/esdf_euclidean_test.cpp
    tsdf_esdf_esdf tsdf_esdf_synthetic)
  tsdf_esdf_add_unit_test(esdf_stress tests/esdf_stress_test.cpp tsdf_esdf_esdf)
  tsdf_esdf_add_unit_test(robot_mask tests/robot_mask_test.cpp tsdf_esdf_esdf)
  tsdf_esdf_add_unit_test(buffer_contract tests/buffer_contract_test.cpp tsdf_esdf_core)
  tsdf_esdf_add_unit_test(input_contract tests/input_contract_test.cpp tsdf_esdf_core)
  tsdf_esdf_add_unit_test(borrowed_scope tests/borrowed_scope_test.cpp tsdf_esdf_core)
  tsdf_esdf_add_unit_test(mutable_product_view tests/mutable_product_view_test.cpp tsdf_esdf_core)
  tsdf_esdf_add_unit_test(loan_lifecycle tests/loan_lifecycle_test.cpp tsdf_esdf_core)
  tsdf_esdf_add_unit_test(surface tests/surface_test.cpp tsdf_esdf_surface)
  tsdf_esdf_add_unit_test(snapshot tests/snapshot_test.cpp tsdf_esdf_snapshot)
  tsdf_esdf_add_unit_test(four_camera_pipeline tests/four_camera_pipeline_test.cpp
    tsdf_esdf_snapshot tsdf_esdf_esdf tsdf_esdf_synthetic)
  tsdf_esdf_add_unit_test(product_contract tests/product_contract_test.cpp tsdf_esdf_snapshot)
  tsdf_esdf_add_unit_test(canonical_synthetic_gate tests/canonical_synthetic_gate_test.cpp
    tsdf_esdf_snapshot tsdf_esdf_esdf tsdf_esdf_synthetic)
  tsdf_esdf_add_unit_test(capture_contract tests/capture_contract_test.cpp tsdf_esdf_tsdf)
  tsdf_esdf_add_unit_test(ros_boundary_preparation tests/ros_boundary_preparation_test.cpp
    tsdf_esdf_snapshot tsdf_esdf_esdf)
  tsdf_esdf_add_unit_test(pre_ros_contracts tests/pre_ros_contracts_test.cpp
    tsdf_esdf_snapshot tsdf_esdf_esdf)
  tsdf_esdf_add_unit_test(calibrated_camera tests/calibrated_camera_test.cpp
    tsdf_esdf_tsdf tsdf_esdf_surface tsdf_esdf_synthetic)
endif()

install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(TARGETS
  tsdf_esdf_core
  tsdf_esdf_tsdf
  tsdf_esdf_esdf
  tsdf_esdf_surface
  tsdf_esdf_snapshot
  EXPORT tsdf_esdf_cpuTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})

write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/tsdf_esdf_cpuConfigVersion.cmake
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion)
configure_package_config_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/cmake/tsdf_esdf_cpuConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/tsdf_esdf_cpuConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/tsdf_esdf_cpu)
install(EXPORT tsdf_esdf_cpuTargets
  FILE tsdf_esdf_cpuTargets.cmake
  NAMESPACE tsdf_esdf::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/tsdf_esdf_cpu)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/tsdf_esdf_cpuConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/tsdf_esdf_cpuConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/tsdf_esdf_cpu)
