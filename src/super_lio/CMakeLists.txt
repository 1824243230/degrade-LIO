cmake_minimum_required(VERSION 3.16)
project(super_lio)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(catkin REQUIRED COMPONENTS
  basic roscpp roslib std_msgs geometry_msgs sensor_msgs nav_msgs tf2_ros
  pcl_conversions message_generation)
# Prefer the libraries used by the distribution's pcl_conversions.
find_package(Eigen3 REQUIRED CONFIG HINTS /usr/lib/cmake/eigen3)
find_package(PCL REQUIRED CONFIG COMPONENTS common io filters registration
  HINTS "/usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}/cmake/pcl")
find_package(TBB REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GLOG REQUIRED IMPORTED_TARGET libglog)

add_message_files(FILES CloudPose.msg CloudPose2.msg)
generate_messages(DEPENDENCIES std_msgs geometry_msgs sensor_msgs)

catkin_package(
  INCLUDE_DIRS include third_party/include
  # Public mapping headers use parallel STL algorithms backed by TBB.
  LIBRARIES lio TBB::tbb
  CATKIN_DEPENDS basic roscpp std_msgs geometry_msgs sensor_msgs nav_msgs
                 tf2_ros pcl_conversions message_runtime
  DEPENDS EIGEN3 PCL GLOG)

add_library(lio SHARED
  src/lio/params.cpp
  src/lio/ESKF.cpp
  src/lio/corridor_geometry.cpp
  src/lio/corridor_odometry.cpp
  src/lio/normal_consistency.cpp
  src/lio/super_lio.cpp
  src/lio/super_lio_reloc.cpp
  src/ros/ROSWrapper.cpp)
add_dependencies(lio ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_include_directories(lio PUBLIC
  include third_party/include ${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
target_link_libraries(lio PUBLIC ${catkin_LIBRARIES} Eigen3::Eigen
  ${PCL_LIBRARIES} PkgConfig::GLOG TBB::tbb)

foreach(node super_lio_node relocation_node)
  add_executable(${node} src/apps/${node}.cpp)
  target_link_libraries(${node} PRIVATE lio)
endforeach()

install(TARGETS lio super_lio_node relocation_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/ third_party/include/ DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION})
install(DIRECTORY launch config rviz DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

# The bundled registration libraries are optional for odometry-only builds.
set(SUPER_LIO_REGISTRATION_DIR "${PROJECT_SOURCE_DIR}/third_party/registration")
set(_loop_default OFF)
if(EXISTS "${SUPER_LIO_REGISTRATION_DIR}/kiss_matcher/CMakeLists.txt")
  set(_loop_default ON)
endif()
option(SUPER_LIO_WITH_LOOP "Build the standalone Scan Context / iSAM2 backend" ${_loop_default})
if(SUPER_LIO_WITH_LOOP)
  add_subdirectory(src/loop)
  add_executable(sc_pgo_node src/apps/sc_pgo_node.cpp)
  add_dependencies(sc_pgo_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
  target_include_directories(sc_pgo_node PRIVATE ${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
  target_link_libraries(sc_pgo_node PRIVATE super_loop ${catkin_LIBRARIES} pcl_common pcl_io)
  set_target_properties(sc_pgo_node PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
  install(TARGETS sc_pgo_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
endif()

if(CATKIN_ENABLE_TESTING)
  add_subdirectory(tools)
  add_subdirectory(test)
endif()
