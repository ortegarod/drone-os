cmake_minimum_required(VERSION 3.5)
project(drone_core)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(drone_interfaces REQUIRED)
find_package(std_msgs REQUIRED)

include_directories(include)

set(DRONE_CORE_GENERATED_INCLUDE_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated_include")
set(DRONE_CORE_VERSION_HEADER "${DRONE_CORE_GENERATED_INCLUDE_DIR}/drone_core_version.hpp")
add_custom_target(drone_core_git_version ALL
  COMMAND ${CMAKE_COMMAND}
    "-DSRC_DIR=${CMAKE_CURRENT_SOURCE_DIR}"
    "-DOUT_FILE=${DRONE_CORE_VERSION_HEADER}"
    "-DOVERRIDE_SHA=${DRONE_CORE_GIT_SHA}"
    -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/GenerateGitVersion.cmake"
  BYPRODUCTS "${DRONE_CORE_VERSION_HEADER}"
  COMMENT "Checking git build identity for drone_core"
)

# Core library (drone_core)
add_library(drone_core_lib
  src/drone_core/drone_controller.cpp
  src/drone_core/drone_controller_px4.cpp
  src/drone_core/drone_agent.cpp
  src/drone_core/offboard_control.cpp
  src/drone_core/drone_state.cpp
  src/drone_core/mission_manager.cpp
  src/utils/state_enums.cpp
)
add_dependencies(drone_core_lib drone_core_git_version)
target_include_directories(drone_core_lib PUBLIC include PRIVATE "${DRONE_CORE_GENERATED_INCLUDE_DIR}")
ament_target_dependencies(drone_core_lib rclcpp px4_msgs yaml-cpp std_srvs drone_interfaces std_msgs)
target_link_libraries(drone_core_lib yaml-cpp)

# --- New Executable: Drone Core Node (Decentralized Single Drone Runtime) ---
add_executable(drone_core
    src/main.cpp
    src/drone_core/drone_node.cpp
)
target_include_directories(drone_core PUBLIC include)
ament_target_dependencies(drone_core
    rclcpp
    std_srvs # For Trigger service
    drone_interfaces # Added dependency
    # Add dependencies for custom services/messages later if needed
)
target_link_libraries(drone_core
    drone_core_lib # Links against DroneController implementation
)

# Install targets
install(TARGETS
  drone_core_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS
  drone_core
  DESTINATION lib/${PROJECT_NAME}
)

# Install headers
install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_drone_state test/test_drone_state.cpp)
  target_include_directories(test_drone_state PUBLIC include)
  target_link_libraries(test_drone_state drone_core_lib)
  ament_target_dependencies(test_drone_state rclcpp px4_msgs drone_interfaces std_msgs)

  ament_add_gtest(test_safety_paths test/test_safety_paths.cpp)
  target_include_directories(test_safety_paths PUBLIC include)
  target_link_libraries(test_safety_paths drone_core_lib yaml-cpp)
  ament_target_dependencies(test_safety_paths rclcpp px4_msgs drone_interfaces std_msgs yaml-cpp)

  ament_add_gtest(test_mission_control test/test_mission_control.cpp)
  target_include_directories(test_mission_control PUBLIC include)
  target_link_libraries(test_mission_control drone_core_lib)
  ament_target_dependencies(test_mission_control rclcpp px4_msgs drone_interfaces std_msgs)

  ament_add_gtest(test_controller_surface test/test_controller_surface.cpp)
  target_include_directories(test_controller_surface PUBLIC include)
  target_link_libraries(test_controller_surface drone_core_lib)
  ament_target_dependencies(test_controller_surface rclcpp px4_msgs drone_interfaces std_msgs)

  ament_add_gtest(test_home_position test/test_home_position.cpp TIMEOUT 120)
  target_include_directories(test_home_position PUBLIC include)
  target_link_libraries(test_home_position drone_core_lib)
  ament_target_dependencies(test_home_position rclcpp px4_msgs drone_interfaces std_msgs)

  ament_add_gtest(test_offboard_control test/test_offboard_control.cpp)
  target_include_directories(test_offboard_control PUBLIC include)
  target_link_libraries(test_offboard_control drone_core_lib)
  ament_target_dependencies(test_offboard_control rclcpp px4_msgs)
endif()

ament_package()
