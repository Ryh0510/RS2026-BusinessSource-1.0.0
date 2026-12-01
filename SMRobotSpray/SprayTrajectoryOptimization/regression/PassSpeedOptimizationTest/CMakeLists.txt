cmake_minimum_required(VERSION 3.20)

add_executable(PassSpeedOptimizationTest main.cpp)
target_link_libraries(PassSpeedOptimizationTest
    PRIVATE
        SMRobotSpray::SprayTrajectoryOptimization
        SMRobotSpray::SprayTrajectoryCore
)
target_compile_features(PassSpeedOptimizationTest PRIVATE cxx_std_17)
set_target_properties(PassSpeedOptimizationTest PROPERTIES FOLDER tests/SMRobotSpray)
add_test(NAME PassSpeedOptimizationTest COMMAND $<TARGET_FILE:PassSpeedOptimizationTest>)
