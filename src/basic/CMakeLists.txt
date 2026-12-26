cmake_minimum_required(VERSION 3.16)
project(basic)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(catkin REQUIRED)
find_package(Eigen3 REQUIRED CONFIG HINTS /usr/lib/cmake/eigen3)
find_package(PCL REQUIRED CONFIG COMPONENTS common
  HINTS "/usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}/cmake/pcl")
find_package(PkgConfig REQUIRED)
pkg_check_modules(GLOG REQUIRED IMPORTED_TARGET libglog)

catkin_package(INCLUDE_DIRS include LIBRARIES basic gflags DEPENDS EIGEN3 PCL GLOG)

add_library(basic SHARED src/Manifold.cpp src/logs.cpp)
target_compile_features(basic PUBLIC cxx_std_17)
target_include_directories(basic PUBLIC include ${PCL_INCLUDE_DIRS})
target_link_libraries(basic PUBLIC Eigen3::Eigen ${PCL_LIBRARIES} PkgConfig::GLOG gflags)

install(TARGETS basic
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
install(DIRECTORY include/basic/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
