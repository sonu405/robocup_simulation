add_executable(motion_test
    TestSingleDOF.cpp
    TestSynced2D.cpp
    TestLinearTrajectory.cpp
    TestBallTrajectory.cpp
    TestSpliceTrajectory.cpp
)

target_link_libraries(motion_test PRIVATE motion_lib gtest_main cfg_lib)
add_test(NAME motion_test COMMAND motion_test)
