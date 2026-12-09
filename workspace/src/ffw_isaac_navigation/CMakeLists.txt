cmake_minimum_required(VERSION 3.16)
project(ffw_isaac_navigation)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/aiw_common.cmake)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY launch config maps DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/save_map scripts/wait_for_robot.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  # Tests read config/, maps/ and README.md from the source tree, so a stale install never hides
  # a change under test.
  # The simulator suites reuse ffw_isaac_bringup's test harness and arena generator, which are not
  # installed: they are read from the sibling source package.
  set(_env "FFW_ISAAC_NAVIGATION_SRC=${CMAKE_CURRENT_SOURCE_DIR}"
    "FFW_ISAAC_BRINGUP_SRC=${CMAKE_CURRENT_SOURCE_DIR}/../ffw_isaac_bringup")

  # Tier 1: pure Python contract tests.
  foreach(_t sim_time_everywhere frames_contract launch_args nav_params)
    ament_add_pytest_test(test_${_t} test/test_${_t}.py ENV ${_env} TIMEOUT 120)
  endforeach()

  # Tier 3: Isaac Sim 6.2.0 + GPU, local only (dev.sh test-sim). Each suite starts its own Isaac
  # in test_arena (ffw_isaac_bringup's test/sim_harness.py).
  foreach(_t slam_map navigate_to_pose holonomic_goal)
    add_launch_test(test/test_${_t}.launch.py TARGET test_${_t} TIMEOUT 600 ENV ${_env})
    set_tests_properties(test_${_t} PROPERTIES
      LABELS simulator RESOURCE_LOCK "isaac_sim;ros_graph" COST 50)
  endforeach()

  aiw_add_lint_tests()
endif()

ament_package()
