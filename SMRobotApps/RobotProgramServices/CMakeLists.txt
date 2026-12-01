cmake_minimum_required(VERSION 3.20)
# Qt JSON, program-file IO, calibrated asset loading and cancellable application
# services live above the numerical planning domain. No GUI is required here.
set(TARGET_NAME NativeRobotProgramServices)
set(program_sources
    src/CalibratedCntPath.cpp
    src/CollisionOptimizationService.cpp
    src/CollisionTrajectoryIo.cpp
    src/GeometricCntPath.cpp
    src/PlacementSearch.cpp
    src/ProgramDemoTrajectory.cpp
    src/ProjectTrajectoryRecord.cpp
    src/RobotProgramExport.cpp
)
add_library(${TARGET_NAME} STATIC ${program_sources})
add_library(SMRobotWorkbenchCommon::${TARGET_NAME} ALIAS ${TARGET_NAME})
target_compile_features(${TARGET_NAME} PUBLIC cxx_std_17)
target_include_directories(${TARGET_NAME}
    PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
           $<INSTALL_INTERFACE:SMRobotWorkbenchCommon/include>
    PRIVATE ${PROJECT_SOURCE_DIR}/SMRobotMotionPlanning/NativePlanning/ProjectMotionPlanning/src)
target_link_libraries(${TARGET_NAME} PUBLIC
    SMRobotMotionPlanning::ProjectMotionPlanning Qt5::Core
    PRIVATE SMRobotSpray::SprayTrajectoryCore)
if(MSVC)
    target_compile_options(${TARGET_NAME} PRIVATE /utf-8 /bigobj /MP3)
endif()
set_target_properties(${TARGET_NAME} PROPERTIES
    FOLDER SMRobotApps DEBUG_POSTFIX ${CMAKE_DEBUG_POSTFIX} RELEASE_POSTFIX ${CMAKE_RELEASE_POSTFIX})
if(ExportPacakgeSMRobotWorkbenchCommon)
    function_InstallTarget(TARGET_NAME ${TARGET_NAME} PACKAGE_NAME SMRobotWorkbenchCommon
        PACKAGE_INTERFACE_HEADERS ${CMAKE_CURRENT_SOURCE_DIR}/include)
endif()

foreach(tool_ CntParameterScan CoordinatedIkDiagnostic)
    add_executable(Rws${tool_} tools/${tool_}.cpp)
    target_compile_features(Rws${tool_} PRIVATE cxx_std_17)
    target_link_libraries(Rws${tool_} PRIVATE SMRobotWorkbenchCommon::NativeRobotProgramServices
        SMRobotSpray::SprayTrajectoryCore)
    if(MSVC)
        target_compile_options(Rws${tool_} PRIVATE /utf-8 /bigobj /MP3)
    endif()
    copy_runtime_dlls(Rws${tool_})
endforeach()
