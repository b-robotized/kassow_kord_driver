cmake_minimum_required(VERSION 3.8)
project(kassow_kord_hardware_interface)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Werror=conversion -Werror=unused-but-set-variable -Werror=return-type -Werror=shadow)
endif()

set(THIS_PACKAGE_DEPS
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  kassow_kord_vendor
  control_msgs
  realtime_tools
  std_msgs
)

# find dependencies
find_package(ament_cmake REQUIRED)

foreach(PACKAGE ${THIS_PACKAGE_DEPS})
  find_package(${PACKAGE} REQUIRED)
endforeach()

add_library(
  ${PROJECT_NAME}
  SHARED
  src/kassow_kord_hardware_interface.cpp
  src/kord_flags.cpp
  src/robot_flags.cpp
  src/kassow_ros_services.cpp
)
target_include_directories(
  ${PROJECT_NAME}
  PUBLIC
  include
)
target_link_libraries(${PROJECT_NAME}
  PUBLIC
    hardware_interface::hardware_interface
    pluginlib::pluginlib
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
    kord-api::kord-api
    realtime_tools::realtime_tools
    ${control_msgs_TARGETS}
    ${std_msgs_TARGETS}
)

# prevent pluginlib from using boost
target_compile_definitions(${PROJECT_NAME} PUBLIC "PLUGINLIB__DISABLE_BOOST_FUNCTIONS")

pluginlib_export_plugin_description_file(
  hardware_interface kassow_kord_hardware_interface.xml)

install(
  TARGETS
  ${PROJECT_NAME}
  DESTINATION lib
)

install(
  DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  ament_add_gmock(test_flags
    test/test_kord_flags.cpp
    test/test_robot_flags.cpp
    src/kord_flags.cpp
    src/robot_flags.cpp
  )
  target_include_directories(test_flags PRIVATE include)

  ament_add_gmock(test_kord_version test/test_kord_version.cpp)
  target_include_directories(test_kord_version PRIVATE include)

  ament_add_gmock(test_kord_services test/test_kord_services.cpp)
  target_include_directories(test_kord_services PRIVATE include)
  target_link_libraries(test_kord_services kord-api::kord-api)
endif()

ament_export_include_directories(
  include
)
ament_export_libraries(
  ${PROJECT_NAME}
)
ament_export_dependencies(
  hardware_interface
  ${THIS_PACKAGE_DEPS}
)

ament_package()
