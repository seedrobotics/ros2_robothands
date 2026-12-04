cmake_minimum_required(VERSION 3.16)
project(seed_rh8d_isaac)

find_package(ament_cmake REQUIRED)

# isaac/ holds the scripts Isaac Sim's own python runs (not ROS executables);
# isaac.launch.py finds them in the package share.
install(
  DIRECTORY launch config isaac
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
  PATTERN "__pycache__" EXCLUDE
)

# ros2 run seed_rh8d_isaac rh8d_demo.py
install(
  PROGRAMS scripts/rh8d_demo.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)

  # Tests that need neither Isaac Sim nor hardware.
  foreach(test_name tendon_model launch_files)
    ament_add_test(${test_name}
      COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/test/test_${test_name}.py"
      WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
      TIMEOUT 600
      GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    )
  endforeach()

  # The simulation test starts Isaac Sim (headless) and takes a few minutes,
  # so it is opt-in:
  #
  #   colcon build --cmake-args -DSEED_ISAAC_TESTS=ON
  #   colcon test --packages-select seed_rh8d_isaac
  #
  # It is runnable on its own too:
  #   python3 src/seed_rh8d_isaac/test/test_isaac_sim.py right
  option(SEED_ISAAC_TESTS
    "Also run the Isaac Sim integration test (slow; needs Isaac Sim, see ISAAC_SIM_DIR)"
    OFF)
  if(SEED_ISAAC_TESTS)
    foreach(side right left)
      ament_add_test(isaac_sim_${side}
        COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/test/test_isaac_sim.py" ${side}
        WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
        TIMEOUT 1200
        GENERATE_RESULT_FOR_RETURN_CODE_ZERO
      )
    endforeach()
  endif()
endif()

ament_package()
