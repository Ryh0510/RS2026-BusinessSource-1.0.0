cmake_minimum_required(VERSION 3.20)

set(TEST_TARGET_NAME RobotQtModulesShared-DocumentTransactionTest)

add_executable(${TEST_TARGET_NAME} main.cpp)
target_link_libraries(${TEST_TARGET_NAME}
    PRIVATE
        SMRobotWorkbenchCommon::RobotQtModulesShared
)
target_compile_features(${TEST_TARGET_NAME} PRIVATE cxx_std_17)
set_target_properties(${TEST_TARGET_NAME} PROPERTIES
    FOLDER tests/SMRobotWorkbenchCommon
    DEBUG_POSTFIX ${CMAKE_DEBUG_POSTFIX}
    RELEASE_POSTFIX ${CMAKE_RELEASE_POSTFIX}
)

copy_runtime_dlls(${TEST_TARGET_NAME})

add_test(
    NAME RobotQtModulesShared-DocumentTransactionTest
    COMMAND $<TARGET_FILE:${TEST_TARGET_NAME}>
)
set_tests_properties(RobotQtModulesShared-DocumentTransactionTest PROPERTIES
    LABELS "SMRobotWorkbenchCommon;RobotQtViewer;Document;Transaction"
    WORKING_DIRECTORY $<TARGET_FILE_DIR:${TEST_TARGET_NAME}>
)

add_executable(RobotQtModulesShared-TrajectoryViewEventTest TrajectoryViewEventTest.cpp)
target_link_libraries(RobotQtModulesShared-TrajectoryViewEventTest PRIVATE SMRobotWorkbenchCommon::RobotQtModulesShared)
target_compile_features(RobotQtModulesShared-TrajectoryViewEventTest PRIVATE cxx_std_17)
copy_runtime_dlls(RobotQtModulesShared-TrajectoryViewEventTest)
add_test(NAME RobotQtModulesShared-TrajectoryViewEventTest COMMAND $<TARGET_FILE:RobotQtModulesShared-TrajectoryViewEventTest>)
