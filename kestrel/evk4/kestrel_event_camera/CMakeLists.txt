cmake_minimum_required(VERSION 3.16)
project(kestrel_event_camera LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-msgs10 REQUIRED)
find_package(gz-transport13 REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/EventArray.msg"
  DEPENDENCIES builtin_interfaces std_msgs)
rosidl_get_typesupport_target(cpp_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)

add_library(event_model INTERFACE)
target_include_directories(event_model INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(event_model INTERFACE cxx_std_17)

add_executable(event_camera_node src/event_camera_node.cpp)
ament_target_dependencies(event_camera_node PUBLIC builtin_interfaces rcl_interfaces rclcpp)
target_link_libraries(event_camera_node PRIVATE
  event_model "${cpp_typesupport}" gz-transport13::gz-transport13 gz-msgs10::gz-msgs10)
install(TARGETS event_camera_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_event_model test/test_event_model.cpp)
  target_link_libraries(test_event_model PRIVATE event_model)
  add_test(NAME test_event_model COMMAND test_event_model)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
