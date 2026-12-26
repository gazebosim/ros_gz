cmake_minimum_required(VERSION 3.5)

project(ros_gz_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra -Wpedantic")
endif()
set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)

find_package(CLI11 REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros_core REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(gz_math_vendor REQUIRED)
find_package(gz-math REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rcpputils REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
find_package(simulation_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# Needed in launch/gz_sim.launch.py.in
set(GZ_SIM_VER ${gz-sim_VERSION_MAJOR})

# Install the python module for this package
ament_python_install_package(${PROJECT_NAME})

# create
add_executable(create src/create.cpp)
target_link_libraries(create
  ament_cmake_ros_core::ament_ros_defaults
  gz-math::core
  gz-msgs::core
  gz-transport::core
  rclcpp::rclcpp
  rcpputils::rcpputils
  ${std_msgs_TARGETS}
)
target_include_directories(create PRIVATE ${CLI11_INCLUDE_DIRS})

# delete_entity library
add_library(${PROJECT_NAME}_delete_entity SHARED src/delete_entity.cpp)
target_link_libraries(${PROJECT_NAME}_delete_entity
                      ament_cmake_ros_core::ament_ros_defaults
                      ${builtin_interfaces_TARGETS}
                      ${ros_gz_interfaces_TARGETS}
                      rclcpp::rclcpp)
target_include_directories(
  ${PROJECT_NAME}_delete_entity
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# delete_entity
add_executable(delete_entity src/delete_entity_main.cpp)
target_link_libraries(delete_entity ament_cmake_ros_core::ament_ros_defaults ${PROJECT_NAME}_delete_entity
                      ${builtin_interfaces_TARGETS}
                      ${geometry_msgs_TARGETS}
                      ${ros_gz_interfaces_TARGETS}
                      gz-msgs::core
                      gz-transport::core
                      rclcpp::rclcpp)
target_include_directories(delete_entity PRIVATE ${CLI11_INCLUDE_DIRS})

set(gz_simulation_interfaces_sources
  src/gz_simulation_interfaces/gazebo_proxy.cpp
  src/gz_simulation_interfaces/gz_entity_filters.cpp
  src/gz_simulation_interfaces/gz_simulation_interfaces.cpp
  src/gz_simulation_interfaces/utils.cpp

  # Actions
  src/gz_simulation_interfaces/actions/simulate_steps.cpp

  # Services
  src/gz_simulation_interfaces/services/delete_entity.cpp
  src/gz_simulation_interfaces/services/get_entities.cpp
  src/gz_simulation_interfaces/services/get_entities_states.cpp
  src/gz_simulation_interfaces/services/get_entity_info.cpp
  src/gz_simulation_interfaces/services/get_entity_state.cpp
  src/gz_simulation_interfaces/services/get_simulation_state.cpp
  src/gz_simulation_interfaces/services/get_simulator_features.cpp
  src/gz_simulation_interfaces/services/reset_simulation.cpp
  src/gz_simulation_interfaces/services/set_entity_state.cpp
  src/gz_simulation_interfaces/services/set_simulation_state.cpp
  src/gz_simulation_interfaces/services/spawn_entity.cpp
  src/gz_simulation_interfaces/services/step_simulation.cpp
)

# gzserver_component
add_library(gzserver_component SHARED src/gzserver.cpp ${gz_simulation_interfaces_sources})
target_link_libraries(gzserver_component PUBLIC
  ament_cmake_ros_core::ament_ros_defaults
  ament_index_cpp::ament_index_cpp
  ${std_msgs_TARGETS}
  ${simulation_interfaces_TARGETS}
  gz-sim::core
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  rclcpp_components::component
  rclcpp_components::component_manager
)
rclcpp_components_register_node(
  gzserver_component
  PLUGIN "ros_gz_sim::GzServer"
  EXECUTABLE gzserver
)
target_include_directories(
  gzserver_component
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# spawn_entity library
add_library(${PROJECT_NAME}_spawn_entity SHARED src/spawn_entity.cpp)
target_link_libraries(${PROJECT_NAME}_spawn_entity
                      ament_cmake_ros_core::ament_ros_defaults
                      ${builtin_interfaces_TARGETS}
                      ${geometry_msgs_TARGETS}
                      ${ros_gz_interfaces_TARGETS}
                      rclcpp::rclcpp
                      tf2::tf2
                      tf2_ros::tf2_ros)
target_include_directories(
  ${PROJECT_NAME}_spawn_entity
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_include_directories(${PROJECT_NAME}_spawn_entity PRIVATE ${CLI11_INCLUDE_DIRS})

# set_entity_pose library
add_library(${PROJECT_NAME}_set_entity_pose SHARED src/set_entity_pose.cpp)
target_link_libraries(${PROJECT_NAME}_set_entity_pose
                      ament_cmake_ros_core::ament_ros_defaults
                      ${builtin_interfaces_TARGETS}
                      ${geometry_msgs_TARGETS}
                      ${ros_gz_interfaces_TARGETS}
                      rclcpp::rclcpp
                      tf2::tf2
                      tf2_ros::tf2_ros)
target_include_directories(
  ${PROJECT_NAME}_set_entity_pose
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# project library (Stopwatch)
add_library(${PROJECT_NAME} SHARED src/Stopwatch.cpp)
target_link_libraries(${PROJECT_NAME}
  ament_cmake_ros_core::ament_ros_defaults
  rclcpp::rclcpp
)
target_include_directories(
  ${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# remove
add_executable(remove src/remove.cpp)
target_link_libraries(remove
  ament_cmake_ros_core::ament_ros_defaults
  gz-msgs::core
  gz-transport::core
  rclcpp::rclcpp
  rcpputils::rcpputils
  ${std_msgs_TARGETS}
)

# set_entity_pose
add_executable(set_entity_pose src/set_entity_pose_main.cpp)
target_include_directories(set_entity_pose PRIVATE ${CLI11_INCLUDE_DIRS})
target_link_libraries(set_entity_pose ament_cmake_ros_core::ament_ros_defaults ${PROJECT_NAME}_set_entity_pose
                      ${builtin_interfaces_TARGETS}
                      ${geometry_msgs_TARGETS}
                      ${ros_gz_interfaces_TARGETS}
                      gz-msgs::core
                      gz-transport::core
                      rclcpp::rclcpp
                      tf2::tf2
                      tf2_ros::tf2_ros)

# spawn_entity executable
add_executable(spawn_entity src/spawn_entity_main.cpp)
target_link_libraries(spawn_entity ament_cmake_ros_core::ament_ros_defaults ${PROJECT_NAME}_spawn_entity
                      ${builtin_interfaces_TARGETS}
                      ${geometry_msgs_TARGETS}
                      ${ros_gz_interfaces_TARGETS}
                      gz-msgs::core
                      gz-transport::core
                      rclcpp::rclcpp
                      tf2::tf2
                      tf2_ros::tf2_ros)

# Headers
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION include/${PROJECT_NAME})

# Launch files
configure_file(launch/gz_sim.launch.py.in launch/gz_sim.launch.py.configured
  @ONLY)
file(
  GENERATE
  OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/launch/gz_sim.launch.py"
  INPUT "${CMAKE_CURRENT_BINARY_DIR}/launch/gz_sim.launch.py.configured")

install(FILES "${CMAKE_CURRENT_BINARY_DIR}/launch/gz_sim.launch.py"
        DESTINATION share/${PROJECT_NAME}/launch)

install(
  FILES launch/gz_remove_model.launch.py
        launch/gz_server.launch
        launch/gz_server.launch.py
        launch/gz_spawn_model.launch
        launch/gz_spawn_model.launch.py
        launch/ros_gz_sim.launch
        launch/ros_gz_sim.launch.py
        launch/ros_gz_spawn_model.launch
        launch/ros_gz_spawn_model.launch.py
  DESTINATION share/${PROJECT_NAME}/launch)

# Install targets
install(TARGETS
    create
    delete_entity
    remove
    set_entity_pose
    spawn_entity
  DESTINATION
    lib/${PROJECT_NAME})

install(TARGETS gzserver DESTINATION lib/${PROJECT_NAME})

ament_export_targets(export_gzserver_component)
install(
  TARGETS gzserver_component
  EXPORT  export_gzserver_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(
  TARGETS ${PROJECT_NAME}
  ${PROJECT_NAME}_spawn_entity
  ${PROJECT_NAME}_set_entity_pose
  ${PROJECT_NAME}_delete_entity
  EXPORT ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

ament_export_targets(${PROJECT_NAME})
ament_export_dependencies(
  ament_cmake_ros_core
  builtin_interfaces
  geometry_msgs
  gz_sim_vendor
  gz-sim
  rclcpp
  rclcpp_action
  rclcpp_components
  ros_gz_interfaces
  simulation_interfaces
  std_msgs
  tf2
  tf2_ros
)

# Tests
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # GTest
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_find_gtest()

  ament_add_gtest_executable(test_create test/test_create.cpp)
  ament_add_gtest_executable(test_remove test/test_remove.cpp)
  ament_add_gtest_executable(test_spawn_entity test/test_spawn_entity.cpp)
  ament_add_gtest_executable(
    test_gz_simulation_interfaces_spawn_entity
    test/test_gz_simulation_interfaces_spawn_entity.cpp)
  ament_add_gtest_executable(
    test_gz_simulation_interfaces_shutdown
    test/test_gz_simulation_interfaces_shutdown.cpp)
  ament_add_gtest_executable(test_set_entity_pose test/test_set_entity_pose.cpp)
  ament_add_gtest_executable(test_delete_entity test/test_delete_entity.cpp)
  ament_add_gtest_executable(test_world_selection test/test_world_selection.cpp)
  ament_add_gtest_executable(test_gz_worlds test/test_gz_worlds.cpp)
  ament_add_gtest_executable(test_stopwatch test/test_stopwatch.cpp)
  ament_add_gtest_executable(test_stop_signal test/test_stop_signal.cpp)

  target_include_directories(
    test_stopwatch PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                          $<INSTALL_INTERFACE:include>)
  target_include_directories(
    test_spawn_entity
    PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  target_include_directories(
    test_gz_simulation_interfaces_spawn_entity
    PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>)
  target_include_directories(
    test_gz_simulation_interfaces_shutdown
    PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
  target_include_directories(
    test_stop_signal
    PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>)
  target_include_directories(
    test_world_selection
    PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>)
  target_include_directories(
    test_set_entity_pose
    PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  target_include_directories(
    test_delete_entity
    PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)

  target_link_libraries(test_stopwatch ament_cmake_ros_core::ament_ros_defaults ${PROJECT_NAME} rclcpp::rclcpp)
  target_link_libraries(test_stop_signal ament_cmake_ros_core::ament_ros_defaults)
  target_link_libraries(test_create ament_cmake_ros_core::ament_ros_defaults gz-transport::core)
  target_link_libraries(test_remove ament_cmake_ros_core::ament_ros_defaults gz-transport::core)
  target_link_libraries(test_gz_worlds ament_cmake_ros_core::ament_ros_defaults
                        gz-msgs::core
                        gz-transport::core)
  target_link_libraries(test_world_selection ament_cmake_ros_core::ament_ros_defaults
                        ${PROJECT_NAME}_delete_entity
                        ${PROJECT_NAME}_set_entity_pose
                        ${PROJECT_NAME}_spawn_entity
                        ${ros_gz_interfaces_TARGETS}
                        gz-msgs::core
                        gz-transport::core
                        rclcpp::rclcpp)
  target_link_libraries(test_spawn_entity ament_cmake_ros_core::ament_ros_defaults ${PROJECT_NAME}_spawn_entity
                        ${builtin_interfaces_TARGETS}
                        ${geometry_msgs_TARGETS}
                        ${ros_gz_interfaces_TARGETS}
                        rclcpp::rclcpp
                        tf2::tf2
                        tf2_ros::tf2_ros)
  target_link_libraries(test_gz_simulation_interfaces_spawn_entity
                        ament_cmake_ros_core::ament_ros_defaults
                        gzserver_component
                        gz-msgs::core
                        gz-transport::core
                        ${simulation_interfaces_TARGETS}
                        rclcpp::rclcpp)
  target_link_libraries(test_gz_simulation_interfaces_shutdown
                        ament_cmake_ros_core::ament_ros_defaults
                        gzserver_component
                        rclcpp::rclcpp)
  target_link_libraries(test_set_entity_pose ament_cmake_ros_core::ament_ros_defaults ${PROJECT_NAME}_set_entity_pose
                        ${builtin_interfaces_TARGETS}
                        ${geometry_msgs_TARGETS}
                        ${ros_gz_interfaces_TARGETS}
                        rclcpp::rclcpp
                        tf2::tf2
                        tf2_ros::tf2_ros)
  target_link_libraries(test_delete_entity ament_cmake_ros_core::ament_ros_defaults ${PROJECT_NAME}_delete_entity
                        ${builtin_interfaces_TARGETS}
                        ${ros_gz_interfaces_TARGETS}
                        rclcpp::rclcpp)

  install(TARGETS
      test_create
      test_remove
      test_spawn_entity
      test_gz_simulation_interfaces_spawn_entity
      test_gz_simulation_interfaces_shutdown
      test_set_entity_pose
      test_delete_entity
      test_gz_worlds
      test_world_selection
      test_stopwatch
      test_stop_signal
    DESTINATION
      lib/${PROJECT_NAME})

  ament_add_gtest_test(test_stopwatch)
  ament_add_gtest_test(test_stop_signal)
  ament_add_gtest_test(test_spawn_entity)
  ament_add_gtest_test(test_gz_simulation_interfaces_spawn_entity)
  ament_add_gtest_test(test_gz_simulation_interfaces_shutdown)
  ament_add_gtest_test(test_set_entity_pose)
  ament_add_gtest_test(test_delete_entity)
  ament_add_gtest_test(test_world_selection TIMEOUT 120)

  add_launch_test(test/test_create_node.launch.py TIMEOUT 200)
  add_launch_test(test/test_create_empty_world_flag.launch.py TIMEOUT 120)
  add_launch_test(test/test_remove_node.launch.py TIMEOUT 200)
  # Use a ROS domain of its own. Discovering unrelated nodes, such as those of tests
  # running in parallel, makes it likelier that a service loses a request or response.
  add_launch_test(test/test_entity_tools_world.launch.py
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    TIMEOUT 450)
  add_launch_test(test/test_gz_simulation_interfaces.launch.py TIMEOUT 300)
  add_launch_test(test/test_gz_simulation_interfaces_disabled.launch.py TIMEOUT 200)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_gazebo_ros_paths test/test_gazebo_ros_paths.py)
  ament_add_pytest_test(test_xml_launch_files test/test_xml_launch_files.py)
endif()

ament_package()
