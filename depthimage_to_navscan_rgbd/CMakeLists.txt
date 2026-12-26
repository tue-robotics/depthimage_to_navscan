cmake_minimum_required(VERSION 3.8)
project(depthimage_to_navscan_rgbd)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_compile_options(-Wall -Werror=all)
add_compile_options(-Wextra -Werror=extra)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core)
find_package(depthimage_to_navscan REQUIRED)
find_package(geolib2 REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rgbd REQUIRED)
find_package(rgbd_image_buffer REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(${PROJECT_NAME}_component SHARED
  src/${PROJECT_NAME}_component.cpp
)
target_link_libraries(${PROJECT_NAME}_component
  PRIVATE
  depthimage_to_navscan::depthimage_to_navscan
  geolib2::geolib
  opencv_core
  rcl_interfaces::rcl_interfaces
  rclcpp::rclcpp
  rclcpp_components::component
  rgbd::rgbd
  rgbd_image_buffer::rgbd_image_buffer
  sensor_msgs::sensor_msgs
)
# The generated main of the executable isn't linted
set(CMAKE_EXPORT_COMPILE_COMMANDS OFF)
rclcpp_components_register_node(${PROJECT_NAME}_component
  PLUGIN "depthimage_to_navscan_rgbd::DepthimageToNavscanRGBD"
  EXECUTABLE ${PROJECT_NAME}
)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

install(
  TARGETS ${PROJECT_NAME}_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY example
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_clang_format REQUIRED)
  find_package(ament_cmake_clang_tidy REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)
  find_package(tue_lint_config REQUIRED)

  ament_clang_format(
    CONFIG_FILE ${tue_lint_config_DIR}/../config/.clang-format
    --clang-format-version=21
  )
  ament_clang_tidy(
    CONFIG_FILE ${tue_lint_config_DIR}/../config/.clang-tidy
    --clang-tidy-version=21
    ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_BINARY_DIR}/compile_commands.json
  )
  ament_lint_cmake(MAX_LINE_LENGTH 120 "--filter=
    +convention/filename,
    +linelength,
    +package/consistency,
    +package/stdargs,
    +readability/logic,
    +readability/mixedcase,
    +readability/wonkycase,
    +syntax,+whitespace/eol,
    +whitespace/extra,
    +whitespace/indent,
    +whitespace/mismatch,
    +whitespace/newline,
    +whitespace/tabs"
  )
  ament_xmllint(MAX_LINE_LENGTH 120)
endif()

ament_package()
