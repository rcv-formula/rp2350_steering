cmake_minimum_required(VERSION 3.20)
project(rp2350_steering LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(asio_cmake_module REQUIRED)
find_package(ASIO REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Threads REQUIRED)
find_path(LIBSERIALPORT_INCLUDE_DIR NAMES libserialport.h REQUIRED)
find_library(LIBSERIALPORT_LIBRARY NAMES serialport libserialport REQUIRED)

add_executable(steering_node src/steering_node.cpp src/serial_link.cpp)
target_compile_features(steering_node PRIVATE cxx_std_17)
target_compile_definitions(steering_node PRIVATE ${ASIO_DEFINITIONS})
target_include_directories(steering_node SYSTEM PRIVATE
  ${ASIO_INCLUDE_DIRS} ${LIBSERIALPORT_INCLUDE_DIR}
)
target_link_libraries(steering_node PRIVATE
  rclcpp::rclcpp ${rcl_interfaces_TARGETS} ${std_msgs_TARGETS}
  Threads::Threads ${LIBSERIALPORT_LIBRARY}
)

install(TARGETS steering_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_package()
