cmake_minimum_required(VERSION 3.16)
project(mujoco_ros2_sim_core)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(simulation_interfaces REQUIRED)
find_package(simulation_extra_interfaces REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)
# MuJoCo: the C library of one fixed release (the physics changes between releases; change
# the version together with a re-run of the tests).
# -DMUJOCO_DIR=<an unpacked release> uses that instead of downloading.
set(MUJOCO_VERSION 4.2.0)
if(NOT MUJOCO_DIR)
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
    set(_mj_arch aarch64)
    set(_mj_sha 0c4d33b02f9089bfa3b935b5801e53fedd5907aed27a776e8ace91b0f8c18db8)
  else()
    set(_mj_arch x86_64)
    set(_mj_sha dcee29be206ff8a6505e976c92276943eefc5b7dc74a5ff3cd2522ef03df3152)
  endif()
  include(FetchContent)
  # DOWNLOAD_EXTRACT_TIMESTAMP came with CMake 3.24; Humble's CMake (3.22) takes it for a
  # part of URL_HASH and stops.
  set(_mj_timestamp)
  if(NOT CMAKE_VERSION VERSION_LESS 3.24)
    set(_mj_timestamp DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
  endif()
  FetchContent_Declare(mujoco_release
    URL https://github.com/google-deepmind/mujoco/releases/download/${MUJOCO_VERSION}/mujoco-${MUJOCO_VERSION}-linux-${_mj_arch}.tar.gz
    URL_HASH SHA256=${_mj_sha}
    ${_mj_timestamp})
  FetchContent_MakeAvailable(mujoco_release)
  set(MUJOCO_DIR ${mujoco_release_SOURCE_DIR})
endif()
if(NOT EXISTS ${MUJOCO_DIR}/lib/libmujoco.so.${MUJOCO_VERSION})
  message(FATAL_ERROR "no libmujoco.so.${MUJOCO_VERSION} in ${MUJOCO_DIR}/lib")
endif()
add_library(mujoco_c SHARED IMPORTED)
set_target_properties(mujoco_c PROPERTIES
  IMPORTED_LOCATION ${MUJOCO_DIR}/lib/libmujoco.so.${MUJOCO_VERSION}
  IMPORTED_SONAME libmujoco.so.${MUJOCO_VERSION})
target_include_directories(mujoco_c SYSTEM INTERFACE ${MUJOCO_DIR}/include)

# V-HACD: the header-only release 4.1.0 (BSD 3-Clause), to cut the robots' collision meshes
# into convex pieces. -DVHACD_DIR=<a directory with VHACD.h and LICENSE> uses that instead
# of downloading.
set(VHACD_VERSION 4.1.0)
if(NOT VHACD_DIR)
  set(VHACD_DIR ${CMAKE_CURRENT_BINARY_DIR}/vhacd-${VHACD_VERSION})
  if(NOT EXISTS ${VHACD_DIR}/VHACD.h)
    file(DOWNLOAD https://raw.githubusercontent.com/kmammou/v-hacd/v${VHACD_VERSION}/include/VHACD.h
      ${VHACD_DIR}/VHACD.h
      EXPECTED_HASH SHA256=02314c575909d656dc67d6e3c38cefc49c4403e8ca1dcb0ab4b05800cee61e1c)
  endif()
  if(NOT EXISTS ${VHACD_DIR}/LICENSE)
    file(DOWNLOAD https://raw.githubusercontent.com/kmammou/v-hacd/v${VHACD_VERSION}/LICENSE
      ${VHACD_DIR}/LICENSE
      EXPECTED_HASH SHA256=245c933225f5bd28a10336137b26f1f86551b6b1d29f804253eb5e1d73744c2e)
  endif()
endif()
if(NOT EXISTS ${VHACD_DIR}/VHACD.h)
  message(FATAL_ERROR "no VHACD.h in ${VHACD_DIR}")
endif()
find_package(Threads REQUIRED)

set(CMAKE_INSTALL_RPATH "$ORIGIN/..")

# The model library: the URDF's conversion and what the extensions share with the node. Shared,
# so that the node and the extensions loaded into it use one copy; the packages of the
# extensions link to it as mujoco_sim::model (cmake/mujoco_ros2_sim_core-extras.cmake.in).
add_library(mujoco_sim_model SHARED src/urdf_to_mjcf.cpp src/mesh_to_mjcf.cpp src/convex_decomposition.cpp
  src/scene.cpp
  src/resources.cpp
  src/servo.cpp)
target_include_directories(mujoco_sim_model PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_include_directories(mujoco_sim_model SYSTEM PRIVATE ${VHACD_DIR})
target_link_libraries(mujoco_sim_model PUBLIC tinyxml2::tinyxml2 Threads::Threads)
set_target_properties(mujoco_sim_model PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(urdf_to_mjcf src/urdf_to_mjcf_main.cpp)
target_link_libraries(urdf_to_mjcf mujoco_sim_model)

add_executable(mujoco_sim_node src/mujoco_sim_node.cpp src/drives_extension.cpp)
target_link_libraries(mujoco_sim_node mujoco_sim_model mujoco_c)
ament_target_dependencies(mujoco_sim_node pluginlib rclcpp rclcpp_action sensor_msgs geometry_msgs std_msgs rosgraph_msgs simulation_interfaces
  simulation_extra_interfaces)
install(TARGETS mujoco_sim_node urdf_to_mjcf DESTINATION lib/${PROJECT_NAME})
install(TARGETS mujoco_sim_model LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY ${MUJOCO_DIR}/include/mujoco DESTINATION include)
install(FILES ${MUJOCO_DIR}/lib/libmujoco.so.${MUJOCO_VERSION} DESTINATION lib)
install(FILES ${MUJOCO_DIR}/LICENSE ${MUJOCO_DIR}/THIRD_PARTY_NOTICES DESTINATION share/${PROJECT_NAME}/mujoco_license)
install(FILES ${VHACD_DIR}/LICENSE DESTINATION share/${PROJECT_NAME}/vhacd_license)
install(DIRECTORY worlds launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_scene test/test_scene.cpp)
  target_link_libraries(test_scene mujoco_sim_model)
  ament_add_gtest(test_resources test/test_resources.cpp)
  target_link_libraries(test_resources mujoco_sim_model)
  ament_add_gtest(test_servo test/test_servo.cpp)
  target_link_libraries(test_servo mujoco_sim_model)
  ament_add_gtest(test_commands test/test_commands.cpp)
  target_link_libraries(test_commands mujoco_sim_model)
endif()

ament_export_dependencies(pluginlib rclcpp tinyxml2_vendor TinyXML2)
ament_package(CONFIG_EXTRAS cmake/mujoco_ros2_sim_core-extras.cmake.in)
