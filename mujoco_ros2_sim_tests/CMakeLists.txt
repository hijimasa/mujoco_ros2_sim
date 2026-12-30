cmake_minimum_required(VERSION 3.16)
project(mujoco_ros2_sim_tests)

find_package(ament_cmake REQUIRED)

# Nothing is built: the package is its tests (README.md). They start
# mujoco_sim_node themselves, on the ROS domain MUJOCO_SIM_TEST_DOMAIN (default 96), so they
# neither see nor disturb a simulator that is running.
if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  # pytest is called here and not by ament_add_pytest_test: that one first asks pytest for its
  # version with every plugin the computer happens to have, and gives the tests up when one of
  # them does not load (an anyio newer than the pytest of Ubuntu 22.04 is enough). The
  # fixtures are in test/conftest.py; no other plugin is wanted.
  set(result_file "${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/node.xunit.xml")
  ament_add_test(node
    COMMAND "${Python3_EXECUTABLE}" -u -m pytest "${CMAKE_CURRENT_SOURCE_DIR}/test"
            -p no:cacheprovider -o junit_family=xunit2 "--junit-xml=${result_file}" -q
    RESULT_FILE "${result_file}"
    WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
    ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1
    TIMEOUT 600)
endif()

ament_package()
