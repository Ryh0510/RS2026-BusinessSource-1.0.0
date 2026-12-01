cmake_minimum_required(VERSION 3.20)

set(TARGET_NAME RobotRunMotionControl)

set(SOURCES
    ../NativeRun/CoordinatedMotionController.cpp
    ../NativeRun/NativePlacementSearchDialog.cpp
    ../NativeRun/NativePlacementSearchDialog.h
    ../NativeRun/NativeRunModuleController.cpp
    ../NativeRun/NativeRunModuleController.h
    ../NativeRun/NativeRunWidget.cpp
    ../NativeRun/NativeRunWidget.h
    ../NativeRun/NativeRunWorkbenchLifecycle.cpp
    ../NativeRun/NativeRunWorkbenchLifecycle.h
    ../NativeRun/PlacementSearchController.cpp
    ../NativeRun/TrajectoryExportController.cpp
    ../NativeRun/TrajectoryOptimizationController.cpp
    ../CollisionOptimization/CollisionOptimizationDocumentAdapter.cpp
    ../CollisionOptimization/CollisionOptimizationModuleController.cpp
    ../CollisionOptimization/CollisionOptimizationPanel.cpp
    ../CollisionOptimization/CollisionOptimizationWorkbenchContribution.cpp
    TrajectoryFileController.cpp
    TrajectoryPlacementController.cpp
    TrajectoryOptimizationController.cpp
    CoordinatedMotionController.cpp
    MotionControlModuleController.cpp
    MotionControlModuleController.h
    MotionControlWidget.cpp
    MotionControlWidget.h
    RobotRunWorkbenchLifecycle.cpp
    RobotRunWorkbenchLifecycle.h
    RobotRunWorkbenchShellPort.h
)

add_library(${TARGET_NAME} STATIC ${SOURCES})
add_library(RobotQtModulesMotionControl ALIAS ${TARGET_NAME})
add_library(RobotQtViewerMotionControl ALIAS ${TARGET_NAME})
add_library(SMRobotWorkbenchRobotRun::${TARGET_NAME} ALIAS ${TARGET_NAME})

target_include_directories(${TARGET_NAME}
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../NativeRun>
        $<INSTALL_INTERFACE:${PACKAGE_NAME}/include/${TARGET_NAME}>
)

target_link_libraries(${TARGET_NAME}
    PUBLIC
        SMRobotWorkbenchCommon::NativeRobotProgramServices
        SMRobotMotionPlanning::MotionPlanningCore
        $<BUILD_INTERFACE:RobotQtModulesShared>
        $<INSTALL_INTERFACE:SMRobotWorkbenchCommon::RobotQtModulesShared>
    PRIVATE
        SMRobotMotionPlanning::ProjectMotionPlanning
        SMRobotCore::RobotRuntime
        SMRobotWorkbenchCommon::CollisionRuntimeResultsView
        $<BUILD_INTERFACE:RobotQtModulesCoreWidgets>
        $<INSTALL_INTERFACE:SMRobotWorkbenchCommon::RobotQtModulesCoreWidgets>
)

target_compile_features(${TARGET_NAME}
    PUBLIC
        cxx_std_17
)

set_target_properties(${TARGET_NAME}
    PROPERTIES
        FOLDER SMRobotWorkbenchRobotRun/RobotRunWorkbench
        DEBUG_POSTFIX ${CMAKE_DEBUG_POSTFIX}
        RELEASE_POSTFIX ${CMAKE_RELEASE_POSTFIX}
)

if(ExportPacakge${PACKAGE_NAME})
    set(${TARGET_NAME}_INSTALL_PUBLIC_DEPENDENCIES
        SMRobotWorkbenchCommon::RobotQtModulesShared
        SMRobotWorkbenchCommon::RobotQtModulesCoreWidgets
        SMRobotWorkbenchCommon::CollisionRuntimeResultsView
        SMRobotCore::RobotRuntime
        SMRobotMotionPlanning::MotionPlanningCore
        SMRobotMotionPlanning::ProjectMotionPlanning
    )

    set(${TARGET_NAME}_INSTALL_HEADER_STAGING_DIR
        ${CMAKE_CURRENT_BINARY_DIR}/install_headers)
    file(REMOVE_RECURSE ${${TARGET_NAME}_INSTALL_HEADER_STAGING_DIR})
    file(MAKE_DIRECTORY ${${TARGET_NAME}_INSTALL_HEADER_STAGING_DIR}/${TARGET_NAME})

    foreach(header_ IN LISTS SOURCES)
        if(header_ MATCHES "\\.h$")
            get_filename_component(_header_name "${header_}" NAME)
            configure_file(
                ${CMAKE_CURRENT_SOURCE_DIR}/${header_}
                ${${TARGET_NAME}_INSTALL_HEADER_STAGING_DIR}/${TARGET_NAME}/${_header_name}
                COPYONLY)
        endif()
    endforeach()
    unset(header_)

    function_InstallTarget(
        TARGET_NAME ${TARGET_NAME}
        PACKAGE_NAME ${PACKAGE_NAME}
        PACKAGE_INTERFACE_HEADERS ${${TARGET_NAME}_INSTALL_HEADER_STAGING_DIR}
    )
endif()

if(MSVC)
    target_compile_options(${TARGET_NAME} PRIVATE /utf-8 /bigobj /MP3)
endif()

if(BuildTests)
    rs2026_add_test_unit(regression)
endif()
