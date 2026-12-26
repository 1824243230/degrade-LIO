function(add_lio_tests module library)
  foreach(name IN LISTS ARGN)
    catkin_add_gtest(${name}_test ${module}/${name}_test.cpp)
    if(TARGET ${name}_test)
      target_link_libraries(${name}_test ${library} gtest_main)
    endif()
  endforeach()
endfunction()

catkin_add_nosetests(test_score_hawkins.py)
add_lio_tests(lio lio
  static_imu_init scan_voxel adaptive_plane scan_matching estimator
  corridor_geometry corridor_pose inertial_offset corridor_odometry normal_consistency)

if(SUPER_LIO_WITH_LOOP)
  catkin_add_nosetests(test_score_loops.py)
  add_lio_tests(loop super_loop scan_context pose_graph loop_registration loop_backend)
endif()
