cmake_minimum_required(VERSION 3.5)
project(arena_robots)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)

install(
  DIRECTORY robots/
  DESTINATION share/${PROJECT_NAME}/robots
)

install(
  DIRECTORY components/
  DESTINATION share/${PROJECT_NAME}/components
  PATTERN ".git*" EXCLUDE
)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(
  DIRECTORY urdf/
  DESTINATION share/${PROJECT_NAME}/urdf
)

ament_python_install_package(${PROJECT_NAME})

add_executable(nav2_container src/nav2_container.cpp)
target_compile_features(nav2_container PRIVATE cxx_std_17)
set_target_properties(nav2_container PROPERTIES ENABLE_EXPORTS ON)
target_link_libraries(nav2_container rclcpp::rclcpp rclcpp_components::component_manager)
install(TARGETS nav2_container DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/task_server DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/goal_to_plan_bridge DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/clearance_speed_relay DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/power_publisher DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/acoustics_publisher DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/robot_helper DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/meshnav_obstacles DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/lever_door_opener DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(${PROJECT_NAME}_pytest tests
    TIMEOUT 600
  )
endif()

ament_package()