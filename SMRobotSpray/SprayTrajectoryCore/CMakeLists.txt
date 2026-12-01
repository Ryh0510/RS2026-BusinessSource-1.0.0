#############################################################
# CMake requirement (From Modern CMake)
#############################################################
cmake_minimum_required(VERSION 3.20)

get_filename_component( TARGET_NAME ${CMAKE_CURRENT_SOURCE_DIR} NAME )
message( STATUS "\n-------------  Config ${PACKAGE_NAME}::${TARGET_NAME}: ${CMAKE_CURRENT_SOURCE_DIR}  -------------" )

file(GLOB SOURCES CONFIGURE_DEPENDS src/*.cpp src/*.c)
file(GLOB HEADERS src/*.h       src/*.hpp   )
file(GLOB INTERFACE_HEADERS include/${TARGET_NAME}/*.h include/${TARGET_NAME}/*.hpp )

set(FANUC_HEADERS FanucKinematicModel.h FanucTrajectoryInterpolator.h)
set(FANUC_INCLUDE_DIR "${CMAKE_CURRENT_BINARY_DIR}/include")
foreach(header IN LISTS FANUC_HEADERS)
    configure_file("FanucKinematics/${header}"
        "${FANUC_INCLUDE_DIR}/${TARGET_NAME}/FanucKinematics/${header}" COPYONLY)
endforeach()
list(TRANSFORM FANUC_HEADERS PREPEND "FanucKinematics/")
list(APPEND SOURCES FanucKinematics/FanucKinematicModel.cpp
    FanucKinematics/FanucTrajectoryInterpolator.cpp)

cmake_path(SET abs_include_dir NORMALIZE "${CMAKE_CURRENT_SOURCE_DIR}/include")

add_library( ${TARGET_NAME} STATIC ${SOURCES} ${HEADERS} ${INTERFACE_HEADERS} ${FANUC_HEADERS} )
add_library( ${PACKAGE_NAME}::${TARGET_NAME} ALIAS ${TARGET_NAME})
if(MSVC)
    target_compile_definitions(${TARGET_NAME} PRIVATE _ENABLE_EXTENDED_ALIGNED_STORAGE)
endif()

target_include_directories(${TARGET_NAME}
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<BUILD_INTERFACE:${FANUC_INCLUDE_DIR}>
        $<INSTALL_INTERFACE:${PACKAGE_NAME}/include>
    PRIVATE
        $<BUILD_INTERFACE:${PROJECT_BINARY_DIR}/include>
)

target_link_libraries ( ${TARGET_NAME}
    PUBLIC ${${PACKAGE_NAME}${TARGET_NAME}_RequiredLibsPublic}
    PRIVATE ${${PACKAGE_NAME}${TARGET_NAME}_RequiredLibsPrivate}
)

set_target_properties( ${TARGET_NAME} PROPERTIES
    FOLDER ${PACKAGE_NAME}
    DEBUG_POSTFIX _shared_${CMAKE_DEBUG_POSTFIX}
    RELEASE_POSTFIX _shared_${CMAKE_RELEASE_POSTFIX}
)

if( ExportPacakge${PACKAGE_NAME}_${TARGET_NAME} )
    install(FILES ${FANUC_HEADERS}
        DESTINATION ${PACKAGE_NAME}/include/${TARGET_NAME}/FanucKinematics)
    function_InstallTarget(
        TARGET_NAME ${TARGET_NAME}
        PACKAGE_NAME ${PACKAGE_NAME}
        PACKAGE_INTERFACE_HEADERS ${abs_include_dir}
    )
endif()

message( STATUS "-------------  Config ${PACKAGE_NAME}::${TARGET_NAME}: ${CMAKE_CURRENT_SOURCE_DIR}  -------------\n" )
