cmake_minimum_required(VERSION 3.16)
project(mujoco_ros2_sim_gui)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(mujoco_ros2_sim_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(simulation_interfaces REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)
# The pictures of the window (key P) as PNG; without libpng they are PPM.
find_package(PNG QUIET)

# The window: GLFW. The one that is installed (apt install libglfw3-dev), or GLFW 3.4 built
# here from its sources and put into the extension (X11 only; it wants the headers of
# libx11-dev, libxrandr-dev, libxinerama-dev, libxcursor-dev and libxi-dev). Without a
# network: -DFETCHCONTENT_SOURCE_DIR_GLFW=<the unpacked sources>.
find_package(glfw3 3.3 QUIET)
if(NOT TARGET glfw)
  include(FetchContent)
  set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
  set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_WAYLAND OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_X11 ON CACHE BOOL "" FORCE)
  set(_gui_shared ${BUILD_SHARED_LIBS})
  set(BUILD_SHARED_LIBS OFF)
  set(CMAKE_POSITION_INDEPENDENT_CODE ON)
  FetchContent_Declare(glfw
    URL https://github.com/glfw/glfw/releases/download/3.4/glfw-3.4.zip
    URL_HASH SHA256=b5ec004b2712fd08e8861dc271428f048775200a2df719ccf575143ba749a3e9)
  FetchContent_MakeAvailable(glfw)
  set(BUILD_SHARED_LIBS ${_gui_shared})
endif()

# What the window shows and how it is counted: no MuJoCo, no ROS, no window.
add_library(mujoco_ros2_sim_gui_view STATIC src/view.cpp)
target_include_directories(mujoco_ros2_sim_gui_view PUBLIC include)
set_target_properties(mujoco_ros2_sim_gui_view PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The extension that mujoco_sim_node loads.
add_library(mujoco_ros2_sim_gui_extension SHARED src/extension.cpp)
target_link_libraries(mujoco_ros2_sim_gui_extension mujoco_ros2_sim_gui_view mujoco_sim::model glfw)
# The cameras' pictures in the window are drawn with OpenGL's own calls (apt install libgl-dev);
# without the library the window is built all the same, and shows no pictures.
find_package(OpenGL QUIET)
if(TARGET OpenGL::GL)
  target_link_libraries(mujoco_ros2_sim_gui_extension OpenGL::GL)
  target_compile_definitions(mujoco_ros2_sim_gui_extension PRIVATE MUJOCO_SIM_GUI_HAVE_GL)
else()
  message(WARNING "OpenGL was not found (libgl-dev): the window shows no camera pictures")
endif()
ament_target_dependencies(mujoco_ros2_sim_gui_extension pluginlib rclcpp sensor_msgs simulation_interfaces)
if(PNG_FOUND)
  target_link_libraries(mujoco_ros2_sim_gui_extension PNG::PNG)
  target_compile_definitions(mujoco_ros2_sim_gui_extension PRIVATE MUJOCO_SIM_GUI_HAVE_PNG)
else()
  message(WARNING "libpng not found: the window's pictures (key P) are written as PPM (apt install libpng-dev)")
endif()
pluginlib_export_plugin_description_file(mujoco_ros2_sim_core plugins.xml)

install(TARGETS mujoco_ros2_sim_gui_extension LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_view test/test_view.cpp)
  target_link_libraries(test_view mujoco_ros2_sim_gui_view mujoco_sim::model)
endif()

ament_package()
