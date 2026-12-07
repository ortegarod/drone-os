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

if(NOT DEFINED DRONE_CORE_GIT_SHA OR DRONE_CORE_GIT_SHA STREQUAL "")
  execute_process(
    COMMAND git -c safe.directory=* --git-dir=${CMAKE_CURRENT_SOURCE_DIR}/../../.git rev-parse --short=12 HEAD
    OUTPUT_VARIABLE DRONE_CORE_GIT_SHA
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
  )
  if(NOT DRONE_CORE_GIT_SHA)
    set(DRONE_CORE_GIT_SHA "unknown")
  endif()
endif()

# Core library (drone_core)
add_library(drone_core_lib
  src/drone_core/drone_controller.cpp
  src/drone_core/drone_controller_px4.cpp
  src/drone_core/drone_agent.cpp
  src/drone_core/offboard_control.cpp
  src/drone_core/drone_state.cpp
  src/drone_core/mission_manager.cpp
  src/drone_core/failsafe_monitor.cpp
  src/utils/state_enums.cpp
)
target_include_directories(drone_core_lib PUBLIC include)
target_compile_definitions(drone_core_lib PRIVATE DRONE_CORE_GIT_SHA="${DRONE_CORE_GIT_SHA}")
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
endif()

ament_package()
