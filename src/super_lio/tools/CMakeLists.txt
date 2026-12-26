# Offline replay tools use test-only ROS dependencies.
find_package(rosbag REQUIRED)
add_executable(hawkins_replay hawkins_replay.cpp)
target_include_directories(hawkins_replay PRIVATE ${rosbag_INCLUDE_DIRS})
target_link_libraries(hawkins_replay PRIVATE lio ${rosbag_LIBRARIES})

if(SUPER_LIO_WITH_LOOP)
  add_executable(pgo_replay pgo_replay.cpp)
  target_link_libraries(pgo_replay PRIVATE super_loop)
endif()
