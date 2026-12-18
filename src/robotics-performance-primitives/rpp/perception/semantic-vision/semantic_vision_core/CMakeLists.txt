# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.16)
project(semantic_vision_core VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(CTest)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc)
find_package(OpenSSL REQUIRED COMPONENTS Crypto)
find_library(QHULL_R_LIBRARY NAMES qhull_r REQUIRED)

# OpenVINO's Python wheel also ships the CMake package used by this library.
# Prefer an explicit -DOpenVINO_DIR override, then discover standard locations.
if(NOT OpenVINO_DIR)
  set(_openvino_cmake_candidates)
  foreach(_openvino_environment OPENVINO_ENV VIRTUAL_ENV)
    if(DEFINED ENV{${_openvino_environment}} AND
      NOT "$ENV{${_openvino_environment}}" STREQUAL "")
      file(GLOB _openvino_environment_dirs
        "$ENV{${_openvino_environment}}/lib/python*/site-packages/openvino/cmake")
      list(APPEND _openvino_cmake_candidates ${_openvino_environment_dirs})
    endif()
  endforeach()
  file(GLOB _openvino_opt_dirs
    "/opt/openvino/lib/python*/site-packages/openvino/cmake")
  list(APPEND _openvino_cmake_candidates ${_openvino_opt_dirs})
  foreach(_openvino_candidate ${_openvino_cmake_candidates})
    if(EXISTS "${_openvino_candidate}/OpenVINOConfig.cmake")
      set(OpenVINO_DIR "${_openvino_candidate}")
      message(STATUS "Discovered OpenVINO CMake package: ${OpenVINO_DIR}")
      break()
    endif()
  endforeach()
endif()
find_package(OpenVINO REQUIRED COMPONENTS Runtime)

add_library(semantic_vision_yolo26_core
  src/batch_tensor_splitter.cpp
  src/class_manifest.cpp
  src/coordinate_mapper.cpp
  src/inference_scheduler.cpp
  src/mask_decoder.cpp
  src/mask_eroder.cpp
  src/model_catalog.cpp
  src/model_identity.cpp
  src/model_store.cpp
  src/passthrough_temporal_fusion.cpp
  src/preprocessor.cpp
  src/roi_mask_builder.cpp
  src/runtime.cpp
  src/semantic_surflet_frame.cpp
  src/semantic_surflet_geometry.cpp
  src/semantic_surflet_visual_geometry.cpp
  src/semantic_surflet_visualization.cpp
  src/session.cpp
  src/sha256_calculator.cpp
  src/source_pixel_roi.cpp
  src/stable_palette.cpp
  src/status.cpp
  src/yolo26_decoder.cpp
  src/yolo26_pipeline.cpp
  src/yolo26_postprocessor.cpp
)
add_library(semantic_vision::yolo26_core ALIAS semantic_vision_yolo26_core)
set_target_properties(semantic_vision_yolo26_core PROPERTIES
  EXPORT_NAME yolo26_core
)
target_include_directories(semantic_vision_yolo26_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(semantic_vision_yolo26_core
  PUBLIC
    openvino::runtime
    ${OpenCV_LIBS}
    OpenSSL::Crypto
)
target_compile_options(semantic_vision_yolo26_core PRIVATE
  -Wall
  -Wextra
  -Wpedantic
)

add_library(semantic_vision_multiview_core
  src/multiview_base_geometry.cpp
  src/multiview_cohort_assembler.cpp
  src/multiview_convex_hull_3d.cpp
  src/multiview_e03_clique_extractor.cpp
  src/multiview_marker_retention.cpp
  src/multiview_obb_contact.cpp
  src/multiview_object_color.cpp
  src/multiview_object_hypothesis.cpp
  src/multiview_object_tracker.cpp
  src/multiview_point_voxel_grid.cpp
  src/multiview_semantic_candidate_graph.cpp
  src/multiview_view_window.cpp
)
add_library(semantic_vision::multiview_core ALIAS semantic_vision_multiview_core)
set_target_properties(semantic_vision_multiview_core PROPERTIES
  EXPORT_NAME multiview_core
)
target_include_directories(semantic_vision_multiview_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(semantic_vision_multiview_core
  PUBLIC
    semantic_vision_yolo26_core
    ${OpenCV_LIBS}
    ${QHULL_R_LIBRARY}
)
target_compile_options(semantic_vision_multiview_core PRIVATE
  -Wall
  -Wextra
  -Wpedantic
)

if(BUILD_TESTING)
  find_package(GTest REQUIRED)

  set(SEMANTIC_VISION_TEST_MODELS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../models/yolo26")
  if(NOT EXISTS "${SEMANTIC_VISION_TEST_MODELS_ROOT}" AND EXISTS "/opt/rpp/models/yolo26")
    set(SEMANTIC_VISION_TEST_MODELS_ROOT "/opt/rpp/models/yolo26")
  endif()

  function(semantic_vision_add_unit_test target library)
    add_executable(${target} test/${target}.cpp)
    target_link_libraries(${target} PRIVATE ${library} GTest::gtest_main)
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    set_target_properties(${target} PROPERTIES
      BUILD_RPATH_USE_ORIGIN TRUE
    )
    add_test(NAME ${target} COMMAND ${target})
  endfunction()

  semantic_vision_add_unit_test(test_batch_tensor_splitter semantic_vision_yolo26_core)
  semantic_vision_add_unit_test(test_class_manifest semantic_vision_yolo26_core)
  target_compile_definitions(test_class_manifest PRIVATE
    SEMANTIC_VISION_TEST_CLASS_MANIFEST="${CMAKE_CURRENT_SOURCE_DIR}/config/class_manifests/coco80_robot_grasp.yaml"
  )
  semantic_vision_add_unit_test(test_coordinate_mapper semantic_vision_yolo26_core)
  semantic_vision_add_unit_test(test_inference_scheduler semantic_vision_yolo26_core)
  semantic_vision_add_unit_test(test_mask_decoder semantic_vision_yolo26_core)
  semantic_vision_add_unit_test(test_mask_eroder semantic_vision_yolo26_core)
  semantic_vision_add_unit_test(test_model_catalog semantic_vision_yolo26_core)
  semantic_vision_add_unit_test(test_model_store semantic_vision_yolo26_core)
  semantic_vision_add_unit_test(test_passthrough_temporal_fusion semantic_vision_yolo26_core)
  semantic_vision_add_unit_test(test_preprocessor semantic_vision_yolo26_core)
  semantic_vision_add_unit_test(test_roi_mask_builder semantic_vision_yolo26_core)
  semantic_vision_add_unit_test(test_runtime semantic_vision_yolo26_core)
  semantic_vision_add_unit_test(test_semantic_surflet_frame semantic_vision_yolo26_core)
  semantic_vision_add_unit_test(test_semantic_surflet_geometry semantic_vision_yolo26_core)
  semantic_vision_add_unit_test(test_semantic_surflet_visual_geometry semantic_vision_yolo26_core)
  semantic_vision_add_unit_test(test_semantic_surflet_visualization semantic_vision_yolo26_core)
  semantic_vision_add_unit_test(test_session semantic_vision_yolo26_core)
  target_compile_definitions(test_session PRIVATE
    SEMANTIC_VISION_TEST_MODELS_DIR="${SEMANTIC_VISION_TEST_MODELS_ROOT}"
  )
  semantic_vision_add_unit_test(test_sha256_calculator semantic_vision_yolo26_core)
  semantic_vision_add_unit_test(test_source_pixel_roi semantic_vision_yolo26_core)
  semantic_vision_add_unit_test(test_status semantic_vision_yolo26_core)
  semantic_vision_add_unit_test(test_yolo26_decoder semantic_vision_yolo26_core)
  semantic_vision_add_unit_test(test_yolo26_pipeline semantic_vision_yolo26_core)
  target_compile_definitions(test_yolo26_pipeline PRIVATE
    SEMANTIC_VISION_TEST_MODELS_DIR="${SEMANTIC_VISION_TEST_MODELS_ROOT}"
  )
  semantic_vision_add_unit_test(test_yolo26_postprocessor semantic_vision_yolo26_core)

  semantic_vision_add_unit_test(test_multiview_base_geometry semantic_vision_multiview_core)
  semantic_vision_add_unit_test(test_multiview_cohort_assembler semantic_vision_multiview_core)
  semantic_vision_add_unit_test(test_multiview_convex_hull_3d semantic_vision_multiview_core)
  semantic_vision_add_unit_test(test_multiview_e03_clique_extractor semantic_vision_multiview_core)
  semantic_vision_add_unit_test(test_multiview_marker_retention semantic_vision_multiview_core)
  semantic_vision_add_unit_test(test_multiview_obb_contact semantic_vision_multiview_core)
  semantic_vision_add_unit_test(test_multiview_object_color semantic_vision_multiview_core)
  semantic_vision_add_unit_test(test_multiview_object_hypothesis semantic_vision_multiview_core)
  semantic_vision_add_unit_test(test_multiview_object_tracker semantic_vision_multiview_core)
  semantic_vision_add_unit_test(test_multiview_point_voxel_grid semantic_vision_multiview_core)
  semantic_vision_add_unit_test(
    test_multiview_semantic_candidate_graph semantic_vision_multiview_core)
  semantic_vision_add_unit_test(test_multiview_view_window semantic_vision_multiview_core)

  # Optional ament linters when built inside a ROS 2 / colcon environment.
  find_package(ament_cmake_clang_format QUIET)
  if(ament_cmake_clang_format_FOUND)
    ament_clang_format(CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/.clang-format")
  endif()
  find_package(ament_cmake_lint_cmake QUIET)
  if(ament_cmake_lint_cmake_FOUND)
    ament_lint_cmake()
  endif()
  find_package(ament_cmake_xmllint QUIET)
  if(ament_cmake_xmllint_FOUND)
    ament_xmllint()
  endif()
endif()

install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(DIRECTORY config/ DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/config)
install(TARGETS
  semantic_vision_yolo26_core
  semantic_vision_multiview_core
  EXPORT semantic_vision_coreTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/semantic_vision_coreConfigVersion.cmake
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)
configure_package_config_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/cmake/semantic_vision_coreConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/semantic_vision_coreConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/semantic_vision_core
)
install(EXPORT semantic_vision_coreTargets
  FILE semantic_vision_coreTargets.cmake
  NAMESPACE semantic_vision::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/semantic_vision_core
)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/semantic_vision_coreConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/semantic_vision_coreConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/semantic_vision_core
)
