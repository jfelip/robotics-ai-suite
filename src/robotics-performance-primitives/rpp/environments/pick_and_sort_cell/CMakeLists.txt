# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.8)
project(pick_and_sort_cell)

find_package(ament_cmake REQUIRED)
find_package(xacro REQUIRED)

set(pole_camera_xacro
  ${CMAKE_CURRENT_SOURCE_DIR}/urdf/pole_with_cam.urdf.xacro
)
set(pole_camera_xacro_deps
  ${CMAKE_CURRENT_SOURCE_DIR}/urdf/pole_with_cam.urdf.xacro
  ${CMAKE_CURRENT_SOURCE_DIR}/urdf/pole_with_cam_macro.xacro
)
set(generated_urdf_dir ${CMAKE_CURRENT_BINARY_DIR}/generated_urdf)
file(MAKE_DIRECTORY ${generated_urdf_dir})

set(pole_camera_role_urdfs)
foreach(role back_yn front_yn back_yp front_yp)
  xacro_add_xacro_file(
    ${pole_camera_xacro}
    ${generated_urdf_dir}/pole_camera_${role}.urdf
    REMAP prefix:=${role}_ is_simulation:=true
    DEPENDS ${pole_camera_xacro_deps}
    OUTPUT pole_camera_${role}_urdf
  )
  list(APPEND pole_camera_role_urdfs ${pole_camera_${role}_urdf})
endforeach()

add_custom_target(generate_pick_and_sort_cell_pole_urdfs ALL
  DEPENDS ${pole_camera_role_urdfs}
)

install(
  DIRECTORY config meshes urdf
  DESTINATION share/${PROJECT_NAME}
)

install(
  FILES ${pole_camera_role_urdfs}
  DESTINATION share/${PROJECT_NAME}/urdf
)

ament_package()
