cmake_minimum_required(VERSION 3.16)
project(hector_gamepad_manager_plugins LANGUAGES CXX)

option(ENABLE_COVERAGE "Enable coverage flags" OFF)
if(ENABLE_COVERAGE AND (CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang"))
  add_compile_options(-O0 -g --coverage)
  add_link_options(--coverage)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_gen_version_h REQUIRED)

# Define a list of dependencies in alphabetical order
set(DEPENDENCIES
    action_msgs
    controller_manager_msgs
    controller_orchestrator
    geometry_msgs
    hector_gamepad_plugin_interface
    hector_ros_controllers_msgs
    hector_robot_pose_preview_msgs
    hector_ros2_utils
    moveit_msgs
    pluginlib
    ros_babel_fish
    rcl_interfaces
    rclcpp
    rclcpp_action
    sensor_msgs
    srdfdom
    std_msgs
    std_srvs
    tf2_eigen)
set(DEPENDENCIES_TARGETS
    action_msgs::action_msgs
    controller_manager_msgs::controller_manager_msgs
    controller_orchestrator::controller_orchestrator
    geometry_msgs::geometry_msgs
    hector_gamepad_plugin_interface::hector_gamepad_plugin_interface
    hector_ros_controllers_msgs::hector_ros_controllers_msgs
    hector_robot_pose_preview_msgs::hector_robot_pose_preview_msgs
    hector_ros2_utils::hector_ros2_utils
    moveit_msgs::moveit_msgs
    pluginlib::pluginlib
    ros_babel_fish::ros_babel_fish
    rcl_interfaces::rcl_interfaces
    rclcpp::rclcpp
    rclcpp_action::rclcpp_action
    sensor_msgs::sensor_msgs
    srdfdom::srdfdom
    std_msgs::std_msgs
    std_srvs::std_srvs
    tf2_eigen::tf2_eigen)

foreach(dependency IN LISTS DEPENDENCIES)
  find_package(${dependency} REQUIRED)
endforeach()
find_package(backward_ros REQUIRED)
set(HEADERS
    include/hector_gamepad_manager_plugins/drive_plugin.hpp
    include/hector_gamepad_manager_plugins/battery_monitor_plugin.hpp
    include/hector_gamepad_manager_plugins/flipper_plugin.hpp
    include/hector_gamepad_manager_plugins/manipulation_plugin.hpp
    include/hector_gamepad_manager_plugins/moveit_plugin.hpp
    include/hector_gamepad_manager_plugins/blackboard_plugin.hpp
    include/hector_gamepad_manager_plugins/test_probe_plugin.hpp
    include/hector_gamepad_manager_plugins/virtual_camera_plugin.hpp)

set(SOURCES
    src/drive_plugin.cpp
    src/flipper_plugin.cpp
    src/battery_monitor_plugin.cpp
    src/manipulation_plugin.cpp
    src/moveit_plugin.cpp
    src/blackboard_plugin.cpp
    src/test_probe_plugin.cpp
    src/virtual_camera_plugin.cpp)

add_library(${PROJECT_NAME} SHARED ${SOURCES} ${HEADERS})
target_include_directories(
  ${PROJECT_NAME} PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                         $<INSTALL_INTERFACE:include>)

target_link_libraries(${PROJECT_NAME} PUBLIC ${DEPENDENCIES_TARGETS})

if(BUILD_TESTING)
  # Here we create a library with test doubles to be used in tests rtest
  # provides mocks for rclcpp entities like publishers, subscriptions, services,
  # and service clients. This allows us to test our code without a running ROS2
  # graph.
  find_package(ament_cmake_gmock REQUIRED)
  find_package(GTest CONFIG REQUIRED COMPONENTS GTest GMock)
  find_package(rtest REQUIRED)
  add_library(${PROJECT_NAME}_test_doubles SHARED ${SOURCES} ${HEADERS})
  target_include_directories(
    ${PROJECT_NAME}_test_doubles
    PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
           $<INSTALL_INTERFACE:include>)
  target_link_libraries(${PROJECT_NAME}_test_doubles
                        PUBLIC ${DEPENDENCIES_TARGETS})
  # Compile only: a static gmock linked into this plugin would be a second copy
  # next to the test executable's (double free at exit). Its gmock and rtest
  # symbols resolve from the executable.
  target_link_libraries(
    ${PROJECT_NAME}_test_doubles
    PRIVATE $<COMPILE_ONLY:rtest::publisher_mock>
            $<COMPILE_ONLY:rtest::subscription_mock>
            $<COMPILE_ONLY:rtest::service_mock>
            $<COMPILE_ONLY:rtest::service_client_mock>)
  set_target_properties(
    ${PROJECT_NAME}_test_doubles
    PROPERTIES LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/lib"
               ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/lib"
               RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/lib")

  # Standalone test for FlipperPlugin's action-client paths. We can't fold the
  # action_client_mock into ${PROJECT_NAME}_test_doubles because
  # BatteryMonitorPlugin transitively pulls ros_babel_fish, which specializes
  # rclcpp_action::Client and is incompatible with the mocked Client class. So
  # we link a flipper-only object set against the mock here.
  ament_add_gmock(test_flipper_plugin test/test_flipper_plugin.cpp
                  src/flipper_plugin.cpp)
  target_include_directories(
    test_flipper_plugin
    PRIVATE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
  target_link_libraries(test_flipper_plugin ${DEPENDENCIES_TARGETS}
                        ${rtest_TARGETS})
  target_link_libraries(
    test_flipper_plugin
    rtest::publisher_mock
    rtest::subscription_mock
    rtest::service_mock
    rtest::service_client_mock
    rtest::action_client_mock
    rtest::rtest_common)

  # FlipperPlugin's controller switching against a fake controller manager.
  ament_add_gmock(
    test_flipper_controller_switch test/test_flipper_controller_switch.cpp
    src/flipper_plugin.cpp)
  target_include_directories(
    test_flipper_controller_switch
    PRIVATE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
  target_link_libraries(test_flipper_controller_switch ${DEPENDENCIES_TARGETS})

  # MoveitPlugin against a fake controller manager, fold manager and move_group.
  ament_add_gmock(test_moveit_plugin test/test_moveit_plugin.cpp
                  src/moveit_plugin.cpp)
  target_include_directories(
    test_moveit_plugin
    PRIVATE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
  target_link_libraries(test_moveit_plugin ${DEPENDENCIES_TARGETS})

  # ManipulationPlugin against a fake hold_mode service of the twist controller.
  ament_add_gmock(test_manipulation_plugin test/test_manipulation_plugin.cpp
                  src/manipulation_plugin.cpp)
  target_include_directories(
    test_manipulation_plugin
    PRIVATE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
  target_link_libraries(test_manipulation_plugin ${DEPENDENCIES_TARGETS})

  file(MAKE_DIRECTORY
       "${CMAKE_CURRENT_BINARY_DIR}/share/hector_gamepad_manager_plugins")
  file(MAKE_DIRECTORY
       "${CMAKE_CURRENT_BINARY_DIR}/share/ament_index/resource_index/"
       "hector_gamepad_manager__pluginlib__plugin")
  file(MAKE_DIRECTORY
       "${CMAKE_CURRENT_BINARY_DIR}/share/ament_index/resource_index/packages")
  configure_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/plugins_test.xml
    ${CMAKE_CURRENT_BINARY_DIR}/share/hector_gamepad_manager_plugins/plugins_test.xml
    COPYONLY)
  configure_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/package.xml
    ${CMAKE_CURRENT_BINARY_DIR}/share/hector_gamepad_manager_plugins/package.xml
    COPYONLY)
  file(
    WRITE
    "${CMAKE_CURRENT_BINARY_DIR}/share/ament_index/resource_index/hector_gamepad_manager__pluginlib__plugin/hector_gamepad_manager_plugins"
    "share/hector_gamepad_manager_plugins/plugins_test.xml\n")
  file(
    WRITE
    "${CMAKE_CURRENT_BINARY_DIR}/share/ament_index/resource_index/packages/hector_gamepad_manager_plugins"
    "${CMAKE_CURRENT_BINARY_DIR}\n")
endif()

install(
  TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}-targets
  LIBRARY DESTINATION lib)

install(DIRECTORY include/ DESTINATION include)

# Install the library to the plugins directory
install(TARGETS ${PROJECT_NAME} DESTINATION lib/${PROJECT_NAME})

# Install the plugin XML
install(FILES plugins.xml DESTINATION share/${PROJECT_NAME})

pluginlib_export_plugin_description_file(hector_gamepad_manager plugins.xml)

ament_export_targets(${PROJECT_NAME}-targets)
ament_export_include_directories(include)
ament_export_dependencies(${DEPENDENCIES})

ament_package()
