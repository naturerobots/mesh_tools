cmake_minimum_required(VERSION 3.16)
project(mesh_msgs_transform)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(DEPENDENCIES
  rclcpp
  mesh_msgs
  tf2
  tf2_ros
  geometry_msgs
)

find_package(ament_cmake REQUIRED)
foreach(dep IN ITEMS ${DEPENDENCIES})
  find_package(${dep} REQUIRED)
endforeach()
find_package(Eigen3 REQUIRED)

add_library(${PROJECT_NAME}
  src/transforms.cpp
)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

# Headers are installed to include/${PROJECT_NAME} (see install(DIRECTORY ...) below)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

target_link_libraries(${PROJECT_NAME} PUBLIC
  ${rclcpp_TARGETS}
  ${mesh_msgs_TARGETS}
  ${tf2_TARGETS}
  ${tf2_ros_TARGETS}
  ${geometry_msgs_TARGETS}
)
target_link_libraries(${PROJECT_NAME} PRIVATE
  Eigen3::Eigen
)

target_compile_definitions(${PROJECT_NAME} PRIVATE "MESH_MSGS_TRANSFORM_BUILDING_LIBRARY")

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${DEPENDENCIES})

ament_package()
