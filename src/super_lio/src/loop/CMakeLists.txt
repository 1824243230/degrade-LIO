set(CMAKE_POSITION_INDEPENDENT_CODE ON)
find_package(GTSAM CONFIG REQUIRED HINTS "${PROJECT_SOURCE_DIR}/../../.deps/gtsam/opt/ros/noetic")
find_package(yaml-cpp REQUIRED)
find_package(OpenMP REQUIRED)
find_package(Threads REQUIRED)

# Use the supplied offline dependency bundle. Keep its build options local.
set(_vendor "${SUPER_LIO_REGISTRATION_DIR}")
if(EXISTS "${_vendor}/kiss_matcher/CMakeLists.txt")
  set(CMAKE_POLICY_DEFAULT_CMP0077 NEW)
  set(BUILD_TESTS OFF)
  set(BUILD_SHARED_LIBS OFF)
  set(PMC_BUILD_SHARED OFF)
  set(ROBIN_VENDOR_ROOT "${_vendor}")
  set(ROBIN_OFFLINE ON)
  set(CMAKE_EXPORT_NO_PACKAGE_REGISTRY ON)
  set(CMAKE_DISABLE_FIND_PACKAGE_robin TRUE)
  set(KISS_MATCHER_OFFLINE ON)
  set(USE_SYSTEM_TBB ON)
  add_subdirectory("${_vendor}/robin" robin EXCLUDE_FROM_ALL)
  add_subdirectory("${_vendor}/kiss_matcher" kiss_matcher EXCLUDE_FROM_ALL)
  add_subdirectory("${_vendor}/small_gicp" small_gicp EXCLUDE_FROM_ALL)
  set(_match_libs kiss_matcher_core small_gicp)
else()
  find_package(kiss_matcher REQUIRED CONFIG)
  find_package(small_gicp REQUIRED CONFIG)
  set(_match_libs kiss_matcher::kiss_matcher_core small_gicp::small_gicp)
endif()

add_library(super_loop STATIC
  backend.cpp
  export.cpp
  pose_graph.cpp
  registration.cpp
  scan_context.cpp)
target_include_directories(super_loop PUBLIC "${PROJECT_SOURCE_DIR}/include")
target_link_libraries(super_loop PUBLIC Eigen3::Eigen PRIVATE
  gtsam ${_match_libs} yaml-cpp OpenMP::OpenMP_CXX TBB::tbb Threads::Threads)
if(UNIX AND NOT APPLE)
  # The relocatable Noetic GTSAM package has an indirect libmetis dependency.
  target_link_options(super_loop INTERFACE "-Wl,--disable-new-dtags")
endif()
