cmake_minimum_required(VERSION 3.16)
project(rviz_mesh_tools_plugins)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if (NOT EXISTS ${CMAKE_BINARY_DIR}/CMakeCache.txt)
  if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "" FORCE)
  endif()
endif()

add_definitions(-D_BUILD_DIR_PATH="${CMAKE_CURRENT_BINARY_DIR}")
add_definitions(-D_SRC_DIR_PATH="${CMAKE_CURRENT_SOURCE_DIR}")

set(DEPENDENCIES
  ament_index_cpp
  geometry_msgs
  sensor_msgs
  rclcpp
  rmw
  rviz_common
  rviz_rendering
  # rviz_rendering/mesh_loader.hpp includes resource_retriever headers, but since
  # Lyrical rviz_rendering does not export resource_retriever anymore
  resource_retriever
  std_msgs
  mesh_msgs
  tf2_ros
  pluginlib
  message_filters
)

find_package(ament_cmake REQUIRED)
foreach(dep IN ITEMS ${DEPENDENCIES})
  find_package(${dep} REQUIRED)
endforeach()
find_package(rviz_ogre_vendor REQUIRED)

# rviz_assimp_vendor only wraps the system assimp and was removed after Jazzy
find_package(assimp REQUIRED)

# lvr2 brings HighFive and HDF5 (used by MapDisplay via lvr2's HDF5 IO)
find_package(lvr2 REQUIRED)

# Use the same Qt major version as rviz_common: Qt5 up to Jazzy, Qt6 since Lyrical.
# rviz_common's exported dependencies have already found it at this point.
if(TARGET Qt6::Widgets)
  set(RVIZ_MESH_TOOLS_PLUGINS_QT_VERSION 6)
else()
  set(RVIZ_MESH_TOOLS_PLUGINS_QT_VERSION 5)
endif()
find_package(Qt${RVIZ_MESH_TOOLS_PLUGINS_QT_VERSION} REQUIRED COMPONENTS Core Widgets)
message(STATUS "rviz_mesh_tools_plugins: using Qt${RVIZ_MESH_TOOLS_PLUGINS_QT_VERSION}")

set(CMAKE_AUTOMOC ON)

set(SOURCE_FILES
  src/ClusterLabelDisplay.cpp
  src/ClusterLabelPanel.cpp
  src/ClusterLabelTool.cpp
  src/ClusterLabelVisual.cpp
  src/MapDisplay.cpp
  src/MeshDisplay.cpp
  src/MeshVisual.cpp
  src/RvizFileProperty.cpp
  src/MeshPoseTool.cpp
  src/MeshGoalTool.cpp
  src/MeshPoseGuessTool.cpp
  src/InteractionHelper.cpp
)


set(MOC_HEADER_FILES
  include/rviz_mesh_tools_plugins/ClusterLabelDisplay.hpp
  include/rviz_mesh_tools_plugins/ClusterLabelPanel.hpp
  include/rviz_mesh_tools_plugins/ClusterLabelVisual.hpp
  include/rviz_mesh_tools_plugins/MapDisplay.hpp
  include/rviz_mesh_tools_plugins/MeshDisplay.hpp
  include/rviz_mesh_tools_plugins/MeshVisual.hpp
  include/rviz_mesh_tools_plugins/ClusterLabelTool.hpp
  include/rviz_mesh_tools_plugins/RvizFileProperty.hpp
  include/rviz_mesh_tools_plugins/MeshPoseTool.hpp
  include/rviz_mesh_tools_plugins/MeshGoalTool.hpp
  include/rviz_mesh_tools_plugins/MeshPoseGuessTool.hpp
  include/rviz_mesh_tools_plugins/InteractionHelper.hpp
)

add_library(${PROJECT_NAME} SHARED
  ${SOURCE_FILES}
  ${MOC_HEADER_FILES}
)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

# Headers are installed to include/${PROJECT_NAME} (see install(DIRECTORY ...) below)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

target_link_libraries(${PROJECT_NAME} PUBLIC
  lvr2::lvr2
  ${ament_index_cpp_TARGETS}
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  rviz_ogre_vendor::OgreMain
  rviz_ogre_vendor::OgreOverlay
  Qt${RVIZ_MESH_TOOLS_PLUGINS_QT_VERSION}::Core
  Qt${RVIZ_MESH_TOOLS_PLUGINS_QT_VERSION}::Widgets
  ${rclcpp_TARGETS}
  ${rmw_TARGETS}
  ${rviz_common_TARGETS}
  ${rviz_rendering_TARGETS}
  ${resource_retriever_TARGETS}
  ${std_msgs_TARGETS}
  ${mesh_msgs_TARGETS}
  ${tf2_ros_TARGETS}
  ${pluginlib_TARGETS}
  ${message_filters_TARGETS}
)

target_link_libraries(${PROJECT_NAME} PRIVATE
  assimp::assimp
)

target_compile_definitions(${PROJECT_NAME} PRIVATE "RVIZ_MESH_TOOLS_PLUGINS_BUILDING_LIBRARY")

pluginlib_export_plugin_description_file(rviz_common plugins_description.xml)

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

install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/icons"
  DESTINATION share/${PROJECT_NAME})

ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${DEPENDENCIES} rviz_ogre_vendor lvr2)

# Configured with the Qt major version chosen above
ament_package(
  CONFIG_EXTRAS "rviz_mesh_tools_plugins-extras.cmake.in"
)
