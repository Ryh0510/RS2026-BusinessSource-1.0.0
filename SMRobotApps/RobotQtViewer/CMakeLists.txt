cmake_minimum_required(VERSION 3.20)

set(APP_TARGET_NAME RobotQtViewer)

if(NOT TARGET Qt5::Widgets)
    message(FATAL_ERROR "${APP_TARGET_NAME} requires Qt5::Widgets.")
endif()

if(NOT TARGET SMRobotCore::RobotSDK)
    message(FATAL_ERROR "${APP_TARGET_NAME} requires SMRobotCore::RobotSDK.")
endif()

set(${APP_TARGET_NAME}_REQUIRED_TARGETS
    ${${PACKAGE_NAME}${APP_TARGET_NAME}_RequiredLibsPublic}
)

set(${APP_TARGET_NAME}_MISSING_TARGETS)
foreach(required_target_ IN LISTS ${APP_TARGET_NAME}_REQUIRED_TARGETS)
    if(NOT TARGET ${required_target_})
        list(APPEND ${APP_TARGET_NAME}_MISSING_TARGETS ${required_target_})
    endif()
endforeach()

if(${APP_TARGET_NAME}_MISSING_TARGETS)
    message(STATUS
        "Skip ${APP_TARGET_NAME} because required targets are missing: "
        "${${APP_TARGET_NAME}_MISSING_TARGETS}"
    )
    return()
endif()

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)

set(ROBOT_QT_VIEWER_BUILTIN_WORKBENCH_TARGETS)
foreach(required_target_ IN LISTS ${APP_TARGET_NAME}_REQUIRED_TARGETS)
    get_target_property(workbench_registrar_header_
        ${required_target_} SMROBOT_WORKBENCH_REGISTRAR_HEADER)
    get_target_property(workbench_registrar_function_
        ${required_target_} SMROBOT_WORKBENCH_REGISTRAR_FUNCTION)
    if(workbench_registrar_header_ OR workbench_registrar_function_)
        if(NOT workbench_registrar_header_ OR NOT workbench_registrar_function_)
            message(FATAL_ERROR
                "Workbench target ${required_target_} exposes incomplete registrar metadata.")
        endif()
        list(APPEND ROBOT_QT_VIEWER_BUILTIN_WORKBENCH_TARGETS ${required_target_})
    endif()
endforeach()
set(SMROBOT_ROBOT_QT_VIEWER_EXTRA_WORKBENCH_TARGETS "" CACHE STRING
    "Additional static Workbench targets contributing to RobotQtViewer.")
list(APPEND ROBOT_QT_VIEWER_BUILTIN_WORKBENCH_TARGETS
    ${SMROBOT_ROBOT_QT_VIEWER_EXTRA_WORKBENCH_TARGETS})
list(REMOVE_DUPLICATES ROBOT_QT_VIEWER_BUILTIN_WORKBENCH_TARGETS)

set(ROBOT_QT_VIEWER_WORKBENCH_REGISTRAR_INCLUDES)
set(ROBOT_QT_VIEWER_WORKBENCH_REGISTRAR_CALLS)
foreach(workbench_target_ IN LISTS ROBOT_QT_VIEWER_BUILTIN_WORKBENCH_TARGETS)
    if(NOT TARGET ${workbench_target_})
        message(FATAL_ERROR
            "RobotQtViewer Workbench contribution target is missing: ${workbench_target_}")
    endif()
    get_target_property(workbench_registrar_header_
        ${workbench_target_} SMROBOT_WORKBENCH_REGISTRAR_HEADER)
    get_target_property(workbench_registrar_function_
        ${workbench_target_} SMROBOT_WORKBENCH_REGISTRAR_FUNCTION)
    if(NOT workbench_registrar_header_ OR NOT workbench_registrar_function_)
        message(FATAL_ERROR
            "Workbench target ${workbench_target_} does not expose registrar metadata.")
    endif()
    string(APPEND ROBOT_QT_VIEWER_WORKBENCH_REGISTRAR_INCLUDES
        "#include \"${workbench_registrar_header_}\"\n")
    string(APPEND ROBOT_QT_VIEWER_WORKBENCH_REGISTRAR_CALLS
        "        if(!${workbench_registrar_function_}(catalog)) {\n"
        "            if(errorMessage != nullptr) {\n"
        "                *errorMessage = QStringLiteral(\"Workbench contribution registration failed: ${workbench_target_}\");\n"
        "            }\n"
        "            return {};\n"
        "        }\n")
endforeach()

set(ROBOT_QT_VIEWER_GENERATED_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated)
file(MAKE_DIRECTORY ${ROBOT_QT_VIEWER_GENERATED_DIR})
configure_file(
    RobotQtViewerBuiltWorkbenchCatalog.cpp.in
    ${ROBOT_QT_VIEWER_GENERATED_DIR}/RobotQtViewerBuiltWorkbenchCatalog.cpp
    @ONLY)

set(${APP_TARGET_NAME}_SHELL_SOURCES
    main.cpp
    regression/ProgramDemoWindowProfile.cpp
    regression/TrajectoryVisibilityWindowProfile.cpp
    regression/PlaybackWindowProfile.cpp
    regression/PlaybackWindowProfile.h
    MainWindow.cpp
    MainWindow.h
    RobotQtViewerEnvironmentController.cpp
    RobotQtViewerEnvironmentSource.cpp
    RobotQtViewerEnvironmentController.h
    RobotQtViewerBuiltWorkbenchCatalog.h
    ${ROBOT_QT_VIEWER_GENERATED_DIR}/RobotQtViewerBuiltWorkbenchCatalog.cpp
    RobotQtViewerPlatformConfigurationDialog.cpp
    RobotQtViewerPlatformConfigurationDialog.h
    RobotQtViewerRibbonModel.cpp
    RobotQtViewerRibbonModel.h
    RobotQtViewerResources.qrc
    RobotQtViewerSceneExplorerActionRouter.cpp
    RobotQtViewerSceneExplorerActionRouter.h
    RobotQtViewerToolbarController.cpp
    RobotQtViewerToolbarController.h
    RobotQtViewerCollisionWorkbenchServicesAdapter.cpp
    RobotQtViewerCollisionWorkbenchServicesAdapter.h
    RobotQtViewerToolSetupAppServicesAdapter.cpp
    RobotQtViewerToolSetupAppServicesAdapter.h
    RobotQtViewerViewportEventController.cpp
    RobotQtViewerViewportEventController.h
    RobotQtViewerViewportPresentationController.cpp
    RobotQtViewerViewportPresentationController.h
    RobotQtViewerViewportServicesAdapter.cpp
    RobotQtViewerViewportServicesAdapter.h
    RobotQtViewerTheme.cpp
    RobotQtViewerTheme.h
)

if(WIN32)
    list(APPEND ${APP_TARGET_NAME}_SHELL_SOURCES
        RobotQtViewer.rc
        RobotQtViewerResource.h
    )
endif()

add_executable(${APP_TARGET_NAME}
    ${${APP_TARGET_NAME}_SHELL_SOURCES}
)

target_include_directories(${APP_TARGET_NAME}
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${ROBOT_QT_VIEWER_GENERATED_DIR}
)

add_executable(SMRobotApps::${APP_TARGET_NAME} ALIAS ${APP_TARGET_NAME})
add_executable(Applications::${APP_TARGET_NAME} ALIAS ${APP_TARGET_NAME})

add_subdirectory(Integration/InterprocessCommunication)

target_link_libraries(${APP_TARGET_NAME}
    PRIVATE
        RobotQtViewer::InterprocessCommunication
        ProjectAssemblyEditors
        RobotQtModulesStatus
        ${${APP_TARGET_NAME}_REQUIRED_TARGETS}
)

if(WIN32)
    target_link_libraries(${APP_TARGET_NAME}
        PRIVATE
            dwmapi
    )
endif()

target_compile_features(${APP_TARGET_NAME}
    PRIVATE
        cxx_std_17
)

target_compile_definitions(${APP_TARGET_NAME}
    PRIVATE
        ROBOT_QT_VIEWER_DEFAULT_PROJECT_PATH="projects/ABB4600-Aburnner.sys.json"
)

set_target_properties(${APP_TARGET_NAME}
    PROPERTIES
        FOLDER SMRobotApps
        DEBUG_POSTFIX ${CMAKE_DEBUG_POSTFIX}
        RELEASE_POSTFIX ${CMAKE_RELEASE_POSTFIX}
)
set(RobotQtViewer_OUTPUT_NAME "" CACHE STRING "Optional viewer executable name for testing beside a running viewer")
set(RobotQtViewer_SDK_DIRECTORY "" CACHE PATH "Optional SDK channel directory when launching from Visual Studio")
if(RobotQtViewer_OUTPUT_NAME)
    set_target_properties(${APP_TARGET_NAME} PROPERTIES OUTPUT_NAME "${RobotQtViewer_OUTPUT_NAME}" RELEASE_POSTFIX "" DEBUG_POSTFIX "")
endif()

if(CMAKE_SYSTEM_NAME MATCHES "Windows")
    set_target_properties(${APP_TARGET_NAME} PROPERTIES
        VS_DEBUGGER_COMMAND "$<TARGET_FILE:${APP_TARGET_NAME}>"
        VS_DEBUGGER_WORKING_DIRECTORY "$<TARGET_FILE_DIR:${APP_TARGET_NAME}>"
    )
    if(RobotQtViewer_SDK_DIRECTORY)
        set_target_properties(${APP_TARGET_NAME} PROPERTIES
            VS_DEBUGGER_COMMAND_ARGUMENTS "--rws-sdk-dir \"${RobotQtViewer_SDK_DIRECTORY}\"")
    endif()
    set_property(TARGET ${APP_TARGET_NAME} PROPERTY
        VS_DEBUGGER_ENVIRONMENT "${VSDebugEnvPath}")
endif()

#############################################################
#	Copy the runtime files to release directory for current target
#############################################################
copy_runtime_dlls( ${APP_TARGET_NAME} )

if(TARGET CoACD::coacd AND COMMAND CoACD_CopyRuntimeDependencies)
    CoACD_CopyRuntimeDependencies(${APP_TARGET_NAME})
endif()

deploy_qt( ${APP_TARGET_NAME} )

# Configuration and its scene-local assets must also refresh on an incremental
# build with no relink. Keep workpiece assets beside the scene, so an older
# deployed data directory cannot hide newly added source assets.
add_custom_target(${APP_TARGET_NAME}RuntimeConfig
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${PROJECT_SOURCE_DIR}/config"
        "$<TARGET_FILE_DIR:${APP_TARGET_NAME}>/config"
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${PROJECT_SOURCE_DIR}/data/fanuc_m710ic50"
        "$<TARGET_FILE_DIR:${APP_TARGET_NAME}>/config/projects/fanuc_m710ic50"
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${SMROBOT_DATA_ROOT}/environments/factory-detailed/runtime"
        "$<TARGET_FILE_DIR:${APP_TARGET_NAME}>/data/environments/factory-detailed/runtime"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${SMROBOT_DATA_ROOT}/environments/factory-detailed/README.md"
        "${SMROBOT_DATA_ROOT}/environments/factory-detailed/LICENSE.txt"
        "${SMROBOT_DATA_ROOT}/environments/factory-detailed/export-report.json"
        "$<TARGET_FILE_DIR:${APP_TARGET_NAME}>/data/environments/factory-detailed"
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${SMROBOT_DATA_ROOT}/shader_gen2"
        "$<TARGET_FILE_DIR:${APP_TARGET_NAME}>/data/shader_gen2"
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${PROJECT_SOURCE_DIR}/data/robot/franka_panda_turntable"
        "$<TARGET_FILE_DIR:${APP_TARGET_NAME}>/data/robot/franka_panda_turntable"
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${PROJECT_SOURCE_DIR}/data/robot/fanuc_m710ic50_urdf"
        "$<TARGET_FILE_DIR:${APP_TARGET_NAME}>/data/robot/fanuc_m710ic50_urdf"
    COMMENT "Deploy RobotQtViewer runtime configuration, scene assets and environment"
    VERBATIM
)
add_dependencies(${APP_TARGET_NAME} ${APP_TARGET_NAME}RuntimeConfig)

# Plane optimization and its initial solution are linked into the application.
# Visual Studio F5 and normal startup require no external optimization runtime.

rs_example_category_enabled(_build_regression Regression ${PACKAGE_NAME})
if(_build_regression)
    add_subdirectory(regression)
endif()

if(ExportPacakge${PACKAGE_NAME})
    set(${APP_TARGET_NAME}_INSTALL_HEADER_STAGING_DIR ${CMAKE_CURRENT_BINARY_DIR}/install_headers)
    file(MAKE_DIRECTORY ${${APP_TARGET_NAME}_INSTALL_HEADER_STAGING_DIR})

    function_InstallTarget(
        TARGET_NAME ${APP_TARGET_NAME}
        PACKAGE_NAME ${PACKAGE_NAME}
        PACKAGE_INTERFACE_HEADERS ${${APP_TARGET_NAME}_INSTALL_HEADER_STAGING_DIR}
    )

    install(DIRECTORY ${PROJECT_SOURCE_DIR}/config/environments/
        DESTINATION ${PACKAGE_NAME}/bin/config/environments)
    install(DIRECTORY ${SMROBOT_DATA_ROOT}/environments/factory-detailed/runtime/
        DESTINATION ${PACKAGE_NAME}/bin/data/environments/factory-detailed/runtime)
    install(DIRECTORY ${SMROBOT_DATA_ROOT}/shader_gen2/
        DESTINATION ${PACKAGE_NAME}/bin/data/shader_gen2)
    install(DIRECTORY ${PROJECT_SOURCE_DIR}/data/robot/franka_panda_turntable/
        DESTINATION ${PACKAGE_NAME}/bin/data/robot/franka_panda_turntable)
    install(FILES
        $<TARGET_RUNTIME_DLLS:${APP_TARGET_NAME}>
        DESTINATION ${PACKAGE_NAME}/bin
        CONFIGURATIONS Release
    )

    install(DIRECTORY
        $<TARGET_FILE_DIR:${APP_TARGET_NAME}>/
        DESTINATION ${PACKAGE_NAME}/bin
        CONFIGURATIONS Release
        FILES_MATCHING
            PATTERN "*.dll"
            PATTERN "iconengines/*"
            PATTERN "imageformats/*"
            PATTERN "platforms/*"
            PATTERN "styles/*"
    )

    install(DIRECTORY
        ${PROJECT_SOURCE_DIR}/config/platforms/
        DESTINATION ${PACKAGE_NAME}/bin/config/platforms
        FILES_MATCHING PATTERN "*.platform.json"
    )

    install(FILES
        ${PROJECT_SOURCE_DIR}/config/simulation-platform.json
        DESTINATION ${PACKAGE_NAME}/bin/config
    )
endif()

option(BuildSceneAssemblyTests "Build focused scene deletion and mount regression tests" OFF)
if(BuildSceneAssemblyTests AND NOT BuildRegression_SMRobotApps)
    rs2026_add_test_unit(regression/ThemeStateSmokeTest)
endif()

# Controller capture utility uses the same deployment tree as the desktop host.
add_subdirectory("${PROJECT_SOURCE_DIR}/SMRobotApps/RoboguideCapture" "${CMAKE_CURRENT_BINARY_DIR}/RoboguideCapture")
if(TARGET RoboguideCaptureBridge)
    add_dependencies(${APP_TARGET_NAME} RoboguideCaptureBridge)
endif()

if(MSVC)
    target_compile_options(RobotQtViewer PRIVATE /utf-8 /bigobj /MP3)
endif()
foreach(native_tool_ RwsNativeTrajectoryEvaluate RwsLocalSearchWorker RwsModelKinematics RwsIkBenchmark)
    if(TARGET ${native_tool_})
        add_dependencies(RobotQtViewer ${native_tool_})
    endif()
endforeach()
