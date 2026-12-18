# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.5)
project(panda_umi_description)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(xacro REQUIRED)

set(pole_camera_xacro
  ${CMAKE_CURRENT_SOURCE_DIR}/urdf/objects/pole_with_cam.urdf.xacro
)
set(panda_umi_xacro
  ${CMAKE_CURRENT_SOURCE_DIR}/urdf/panda_umi.urdf.xacro
)
file(GLOB_RECURSE panda_umi_xacro_dependencies CONFIGURE_DEPENDS
  ${CMAKE_CURRENT_SOURCE_DIR}/urdf/*.xacro
)
set(generated_robot_urdf_dir ${CMAKE_CURRENT_BINARY_DIR}/generated_urdf)
file(MAKE_DIRECTORY ${generated_robot_urdf_dir})

xacro_add_xacro_file(
  ${panda_umi_xacro}
  ${generated_robot_urdf_dir}/panda_umi_sim.urdf
  REMAP prefix:=panda_umi_ is_simulation:=true
  DEPENDS ${panda_umi_xacro_dependencies}
  OUTPUT panda_umi_sim_urdf
)
xacro_add_xacro_file(
  ${panda_umi_xacro}
  ${generated_robot_urdf_dir}/panda_umi_real_ik.urdf
  REMAP prefix:=panda_umi_ is_simulation:=false use_upstream_franka:=true with_sc:=false
  DEPENDS ${panda_umi_xacro_dependencies}
  OUTPUT panda_umi_real_ik_urdf
)

set(generated_object_urdf_dir ${CMAKE_CURRENT_BINARY_DIR}/generated_urdf/objects)
file(MAKE_DIRECTORY ${generated_object_urdf_dir})

xacro_add_xacro_file(
  ${pole_camera_xacro}
  ${generated_object_urdf_dir}/pole_with_cam.urdf
  REMAP is_simulation:=false
  DEPENDS ${panda_umi_xacro_dependencies}
  OUTPUT pole_camera_urdf
)
xacro_add_xacro_file(
  ${pole_camera_xacro}
  ${generated_object_urdf_dir}/pole_with_cam_sim.urdf
  REMAP is_simulation:=true
  DEPENDS ${panda_umi_xacro_dependencies}
  OUTPUT pole_camera_sim_urdf
)
# One simulated pole per camera role, its links named after the role, so the scene can
# place the poles as separate bodies and the renderer finds each camera frame in its URDF.
set(pole_camera_role_urdfs)
foreach(role back_yn front_yn back_yp front_yp)
  xacro_add_xacro_file(
    ${pole_camera_xacro}
    ${generated_object_urdf_dir}/pole_camera_${role}.urdf
    REMAP is_simulation:=true prefix:=${role}_
    DEPENDS ${panda_umi_xacro_dependencies}
    OUTPUT pole_camera_${role}_urdf
  )
  list(APPEND pole_camera_role_urdfs ${pole_camera_${role}_urdf})
endforeach()
add_custom_target(generate_pole_camera_urdfs ALL
  DEPENDS
    ${panda_umi_sim_urdf}
    ${panda_umi_real_ik_urdf}
    ${pole_camera_urdf}
    ${pole_camera_sim_urdf}
    ${pole_camera_role_urdfs}
)

install(
  DIRECTORY launch meshes urdf config scripts
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/hardware_recovery.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME hardware_recovery
)

install(
  FILES ${panda_umi_sim_urdf} ${panda_umi_real_ik_urdf}
  DESTINATION share/${PROJECT_NAME}/urdf
)

install(
  FILES ${pole_camera_urdf} ${pole_camera_sim_urdf} ${pole_camera_role_urdfs}
  DESTINATION share/${PROJECT_NAME}/urdf/objects
)

install(
  FILES ${CMAKE_CURRENT_SOURCE_DIR}/../panda_umi_demo.rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
