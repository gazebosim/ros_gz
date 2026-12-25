cmake_minimum_required(VERSION 3.5)

project(ros_gz_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra -Wpedantic")
endif()
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros_core REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)

find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)

# Install the python module for this package
ament_python_install_package(${PROJECT_NAME})

set(GZ_MSGS_VERSION_FULL ${gz-msgs_VERSION})

set(BRIDGE_MESSAGE_TYPES
  builtin_interfaces
  actuator_msgs
  geometry_msgs
  gps_msgs
  marine_acoustic_msgs
  nav_msgs
  rcl_interfaces
  ros_gz_interfaces
  rosgraph_msgs
  sensor_msgs
  std_msgs
  tf2_msgs
  trajectory_msgs
  vision_msgs
)

set(generated_path "${CMAKE_BINARY_DIR}/generated")
set(generated_files "${generated_path}/get_factory.cpp")
list(APPEND generated_files "${generated_path}/get_mappings.cpp")
set(convert_files "src/convert/utils.cpp")

foreach(package_name ${BRIDGE_MESSAGE_TYPES})
  find_package(${package_name} QUIET REQUIRED)
  message(STATUS "Found ${package_name}: ${${package_name}_VERSION} (${${package_name}_DIR})")

  list(APPEND generated_files "${generated_path}/factories/${package_name}.cpp")
  list(APPEND generated_files "${generated_path}/factories/${package_name}.hpp")

  list(APPEND convert_files "src/convert/${package_name}.cpp")
endforeach()

set(target_dependencies
  "bin/ros_gz_bridge_generate_factories"
  "resource/get_factory.cpp.em"
  "resource/get_mappings.cpp.em"
  "resource/pkg_factories.cpp.em"
  "resource/pkg_factories.hpp.em"
  "ros_gz_bridge/__init__.py"
  "ros_gz_bridge/mappings.py")

find_package(Python3 REQUIRED COMPONENTS Interpreter)

add_custom_command(
  OUTPUT ${generated_files}
  COMMAND Python3::Interpreter
  ARGS bin/ros_gz_bridge_generate_factories
    --output-path "${generated_path}" --template-dir resource
    --gz-msgs-ver "${GZ_MSGS_VERSION_FULL}"
  DEPENDS ${target_dependencies}
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "Generating factories for interface types")

set(bridge_lib
  ros_gz_bridge
)

add_library(${bridge_lib}
  SHARED
  src/bridge_config.cpp
  src/bridge_handle.cpp
  src/bridge_handle_ros_to_gz.cpp
  src/bridge_handle_gz_to_ros.cpp
  src/factory_interface.cpp
  src/service_factory_interface.cpp
  src/service_factories/ros_gz_interfaces.cpp
  src/ros_gz_bridge.cpp
  ${convert_files}
  ${generated_files}
)

include(GenerateExportHeader)
generate_export_header(${bridge_lib}
  EXPORT_FILE_NAME
    "${CMAKE_CURRENT_BINARY_DIR}/include/${PROJECT_NAME}/visibility_control.hpp"
  EXPORT_MACRO_NAME ROS_GZ_BRIDGE_VISIBLE
)

target_link_libraries(${bridge_lib}
  PUBLIC
    ament_cmake_ros_core::ament_ros_defaults
    gz-msgs::core
    gz-transport::core
    rclcpp::rclcpp
    rclcpp_components::component
    ${builtin_interfaces_TARGETS}
    ${actuator_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${gps_msgs_TARGETS}
    ${marine_acoustic_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${rcl_interfaces_TARGETS}
    ${ros_gz_interfaces_TARGETS}
    ${rosgraph_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${std_msgs_TARGETS}
    ${tf2_msgs_TARGETS}
    ${trajectory_msgs_TARGETS}
    ${vision_msgs_TARGETS}
  PRIVATE
    yaml-cpp::yaml-cpp
)

target_include_directories(${bridge_lib}
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>"
    "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
  PRIVATE
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>"
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/generated>"
)

# Many tests do not link ${bridge_lib} even if they include its headers,
# ensure that ${CMAKE_CURRENT_BINARY_DIR}/include that includes the visibility_control.hpp header
# is properly visible
include_directories(${CMAKE_CURRENT_BINARY_DIR}/include)

if(MSVC)
  target_compile_options(${bridge_lib} PRIVATE "/bigobj")
  # This is used to ensure that all the heavy-templated tests
  # defined in this directory use /bigobj,
  # without the need to manually specify if for each test
  add_compile_options("/bigobj")
endif()

rclcpp_components_register_node(
  ${bridge_lib}
  PLUGIN ros_gz_bridge::RosGzBridge
  EXECUTABLE bridge_node)

install(TARGETS ${bridge_lib} EXPORT export_${PROJECT_NAME}
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(
  FILES "${CMAKE_CURRENT_BINARY_DIR}/include/${PROJECT_NAME}/visibility_control.hpp"
  DESTINATION include/${PROJECT_NAME}/${PROJECT_NAME}
)

install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

set(bridge_executables
  parameter_bridge
  static_bridge
  bridge_types
)

foreach(bridge ${bridge_executables})
  add_executable(${bridge}
    src/${bridge}.cpp
  )
  target_link_libraries(${bridge}
    ament_cmake_ros_core::ament_ros_defaults
    ${bridge_lib}
    rclcpp::rclcpp
  )
  install(TARGETS ${bridge}
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
endforeach()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_find_gtest()

  ament_add_gtest(test_rcl_interfaces
    ${PROJECT_SOURCE_DIR}/src/convert/rcl_interfaces.cpp
    ${PROJECT_SOURCE_DIR}/src/convert/rcl_interfaces_TEST.cpp
  )
  target_link_libraries(test_rcl_interfaces
    ament_cmake_ros_core::ament_ros_defaults
    gz-msgs::core
    ${rcl_interfaces_TARGETS}
    rclcpp::rclcpp
    gtest
    gtest_main
  )
  target_include_directories(test_rcl_interfaces
    PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/src
  )

  ament_add_gtest(test_ros_gz_interfaces
    ${PROJECT_SOURCE_DIR}/src/convert/ros_gz_interfaces.cpp
    ${PROJECT_SOURCE_DIR}/src/convert/ros_gz_interfaces_TEST.cpp
  )
  target_link_libraries(test_ros_gz_interfaces
    ament_cmake_ros_core::ament_ros_defaults
    ${bridge_lib}
    ${ros_gz_interfaces_TARGETS}
    gtest
    gtest_main
  )
  target_include_directories(test_ros_gz_interfaces
    PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/src
  )

  ament_add_gtest(test_convert_logging
    ${PROJECT_SOURCE_DIR}/src/convert/logging_TEST.cpp
  )
  target_link_libraries(test_convert_logging
    ament_cmake_ros_core::ament_ros_defaults
    rclcpp::rclcpp
    gtest
    gtest_main
  )
  target_include_directories(test_convert_logging
    PRIVATE
    ${PROJECT_SOURCE_DIR}/src
  )

  ament_add_gtest(test_sensor_msgs
    ${PROJECT_SOURCE_DIR}/src/convert/sensor_msgs_TEST.cpp
  )
  target_link_libraries(test_sensor_msgs
    ament_cmake_ros_core::ament_ros_defaults
    ${bridge_lib}
    ${sensor_msgs_TARGETS}
    gtest
    gtest_main
  )
  target_include_directories(test_sensor_msgs
    PRIVATE
    ${PROJECT_SOURCE_DIR}/include
  )

  ament_add_gtest(test_gps_msgs
    ${PROJECT_SOURCE_DIR}/src/convert/gps_msgs_TEST.cpp
  )
  target_link_libraries(test_gps_msgs
    ${bridge_lib}
    ${gps_msgs_TARGETS}
    gtest
    gtest_main
  )
  target_include_directories(test_gps_msgs
    PRIVATE
    ${PROJECT_SOURCE_DIR}/include
  )

  # Static so the installed test binaries don't need libtest_utils.so on
  # their runtime loader path — the .so wasn't being installed, which made
  # `ros2 run ros_gz_bridge test_*` fail with linker error 127 under
  # colcon test.
  add_library(test_utils STATIC
    test/utils/gz_test_msg.cpp
    test/utils/ros_test_msg.cpp
  )

  target_include_directories(test_utils
    PUBLIC test ${GTEST_INCLUDE_DIRS} include
  )
  target_link_libraries(test_utils
    ament_cmake_ros_core::ament_ros_defaults
    ${GTEST_LIBRARIES}
    gz-msgs::core
    gz-transport::core
    rclcpp::rclcpp
    ${builtin_interfaces_TARGETS}
    ${actuator_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${gps_msgs_TARGETS}
    ${marine_acoustic_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${rcl_interfaces_TARGETS}
    ${ros_gz_interfaces_TARGETS}
    ${rosgraph_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${std_msgs_TARGETS}
    ${tf2_msgs_TARGETS}
    ${trajectory_msgs_TARGETS}
    ${vision_msgs_TARGETS}
  )

  set(generated_path "${CMAKE_BINARY_DIR}/generated/test")

  set(generated_files
    "${generated_path}/gz_publisher.cpp"
    "${generated_path}/gz_subscriber.cpp"
    "${generated_path}/ros_publisher.cpp"
  )

  set(ros_subscriber_files
    "test/subscribers/ros_subscriber.cpp"
  )

  foreach(package_name ${BRIDGE_MESSAGE_TYPES})
    list(APPEND generated_files "${generated_path}/${package_name}_subscriber.cpp")
    list(APPEND ros_subscriber_files "${generated_path}/${package_name}_subscriber.cpp")
  endforeach()

  set(target_dependencies
    "bin/ros_gz_bridge_generate_factories"
    "test/resource/gz_publisher.cpp.em"
    "test/resource/gz_subscriber.cpp.em"
    "test/resource/ros_publisher.cpp.em"
    "test/resource/ros_pkg_subscriber.cpp.em"
    "ros_gz_bridge/__init__.py"
    "ros_gz_bridge/mappings.py")

  add_custom_command(
    OUTPUT ${generated_files}
    COMMAND Python3::Interpreter
    ARGS bin/ros_gz_bridge_generate_tests
      --output-path "${generated_path}" --template-dir test/resource/
      --gz-msgs-ver "${GZ_MSGS_VERSION_FULL}"
    DEPENDS ${target_dependencies}
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    COMMENT "Generating test helpers")

  add_executable(test_gz_publisher ${generated_path}/gz_publisher.cpp)
  target_link_libraries(test_gz_publisher ament_cmake_ros_core::ament_ros_defaults test_utils)

  add_executable(test_ros_publisher ${generated_path}/ros_publisher.cpp)
  target_link_libraries(test_ros_publisher ament_cmake_ros_core::ament_ros_defaults test_utils)

  add_executable(test_gz_subscriber ${generated_path}/gz_subscriber.cpp)
  target_link_libraries(test_gz_subscriber ament_cmake_ros_core::ament_ros_defaults test_utils)

  add_executable(test_gz_server test/serverclient/gz_server.cpp)
  target_link_libraries(test_gz_server ament_cmake_ros_core::ament_ros_defaults test_utils)

  add_executable(test_ros_client test/serverclient/ros_client.cpp)
  target_link_libraries(test_ros_client ament_cmake_ros_core::ament_ros_defaults test_utils)

  add_executable(test_ros_subscriber ${ros_subscriber_files})
  target_link_libraries(test_ros_subscriber ament_cmake_ros_core::ament_ros_defaults test_utils)
  target_include_directories(test_ros_subscriber
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test/subscribers)

  add_executable(test_launch_action_subscriber test/subscribers/launch_action_subscriber.cpp)
  target_link_libraries(test_launch_action_subscriber ament_cmake_ros_core::ament_ros_defaults test_utils)
  target_include_directories(test_launch_action_subscriber
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test/subscribers)

  install(TARGETS
    test_launch_action_subscriber
    test_ros_publisher
    test_ros_subscriber
    test_gz_publisher
    test_gz_subscriber
    test_gz_server
    test_ros_client
    DESTINATION lib/${PROJECT_NAME}
  )

  add_launch_test(test/launch/test_ros_subscriber.launch.py
    TIMEOUT 200
    ARGS "gz_msgs_ver:=${GZ_MSGS_VERSION_FULL}"
  )

  add_launch_test(test/launch/test_gz_subscriber.launch.py
    TIMEOUT 200
    ARGS "gz_msgs_ver:=${GZ_MSGS_VERSION_FULL}"
  )

  add_launch_test(test/launch/test_gz_server.launch.py
    TIMEOUT 200
  )

  add_launch_test(test/launch/test_launch_action.launch.py
    TIMEOUT 200
  )

  add_launch_test(test/launch/test_launch_action_classic.launch.py
    TIMEOUT 200
  )

  ament_add_gtest(${PROJECT_NAME}_bridge_config test/bridge_config.cpp
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
  target_include_directories(${PROJECT_NAME}_bridge_config PRIVATE src)
  target_link_libraries(${PROJECT_NAME}_bridge_config ament_cmake_ros_core::ament_ros_defaults rclcpp::rclcpp ${bridge_lib})

  ament_add_gtest(${PROJECT_NAME}_service_only_config test/test_service_only_config.cpp
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
  target_link_libraries(${PROJECT_NAME}_service_only_config
    ament_cmake_ros_core::ament_ros_defaults
    rclcpp::rclcpp
    ${bridge_lib}
  )

  ament_add_gtest(${PROJECT_NAME}_gid_filtering test/test_gid_filtering.cpp)
  target_link_libraries(${PROJECT_NAME}_gid_filtering
    ament_cmake_ros_core::ament_ros_defaults
    rclcpp::rclcpp
    ${std_msgs_TARGETS}
  )

  ament_add_gtest(${PROJECT_NAME}_gz_callback_guard test/test_gz_callback_guard.cpp)
  target_include_directories(${PROJECT_NAME}_gz_callback_guard PRIVATE src)

  ament_add_gtest(${PROJECT_NAME}_gz_to_ros_teardown test/test_gz_to_ros_teardown.cpp
    TIMEOUT 120)
  target_include_directories(${PROJECT_NAME}_gz_to_ros_teardown PRIVATE src)
  target_link_libraries(${PROJECT_NAME}_gz_to_ros_teardown
    ${bridge_lib}
    rclcpp::rclcpp
    ${std_msgs_TARGETS}
  )

  ament_add_gtest(${PROJECT_NAME}_node_lifetime test/test_node_lifetime.cpp)
  target_link_libraries(${PROJECT_NAME}_node_lifetime ament_cmake_ros_core::ament_ros_defaults ${bridge_lib} rclcpp::rclcpp)

  ament_add_gtest(${PROJECT_NAME}_bridge_node test/test_bridge_node.cpp TIMEOUT 120)
  target_link_libraries(${PROJECT_NAME}_bridge_node
    ament_cmake_ros_core::ament_ros_defaults
    ${bridge_lib}
    gz-msgs::core
    gz-transport::core
    rclcpp::rclcpp
    ${std_msgs_TARGETS}
  )

  ament_add_gtest(${PROJECT_NAME}_intra_process test/test_intra_process.cpp)
  target_include_directories(${PROJECT_NAME}_intra_process PRIVATE src)
  target_link_libraries(${PROJECT_NAME}_intra_process
    ament_cmake_ros_core::ament_ros_defaults
    ${bridge_lib}
    test_utils
  )
endif()

# Export old-style CMake variables
ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_libraries(${bridge_lib})

# Export modern CMake targets
ament_export_targets(export_${PROJECT_NAME})

# specific order: dependents before dependencies
ament_export_dependencies(ament_cmake_ros_core)
ament_export_dependencies(rclcpp)
ament_export_dependencies(rclcpp_components)
ament_export_dependencies(gz_msgs_vendor)
ament_export_dependencies(gz-msgs)
ament_export_dependencies(gz_transport_vendor)
ament_export_dependencies(gz-transport)
ament_export_dependencies(${BRIDGE_MESSAGE_TYPES})

ament_package()
