#############################################################
# CMake requirement (From Modern CMake)
#############################################################
cmake_minimum_required(VERSION 3.20)

get_filename_component( TARGET_NAME ${CMAKE_CURRENT_SOURCE_DIR} NAME )
message( STATUS "\n-------------  Config ${PACKAGE_NAME}::${TARGET_NAME}: ${CMAKE_CURRENT_SOURCE_DIR}  -------------" )

file(GLOB SOURCES src/*.cpp     src/*.c     )
file(GLOB HEADERS src/*.h       src/*.hpp   )
file(GLOB INTERFACE_HEADERS include/${TARGET_NAME}/*.h include/${TARGET_NAME}/*.hpp )

cmake_path(SET abs_include_dir NORMALIZE "${CMAKE_CURRENT_SOURCE_DIR}/include")


add_library( ${TARGET_NAME} STATIC ${SOURCES} ${HEADERS} ${INTERFACE_HEADERS} )
add_library( ${PACKAGE_NAME}::${TARGET_NAME} ALIAS ${TARGET_NAME})
target_include_directories(${TARGET_NAME}
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${PACKAGE_NAME}/include>
    PRIVATE
        $<BUILD_INTERFACE:${PROJECT_BINARY_DIR}/include>
)

target_link_libraries ( ${TARGET_NAME}
    PUBLIC ${${PACKAGE_NAME}${TARGET_NAME}_RequiredLibsPublic}
    PRIVATE
        ${${PACKAGE_NAME}${TARGET_NAME}_RequiredLibsPrivate}
)

# The face-limit guard uses the CGAL 5.5.2 split sequence. CGAL is a
# build-only dependency here, while the static library exports OpenMP.
set(CGAL_DISABLE_GMP ON)
find_package(CGAL 5.5.2 EXACT CONFIG REQUIRED
    HINTS "${SMROBOT_CGAL_ROOT}" "${PROJECT_SOURCE_DIR}/../prebuild/CGAL-5.5.2")
find_package(OpenMP REQUIRED COMPONENTS CXX)
target_link_libraries(${TARGET_NAME} PRIVATE $<BUILD_INTERFACE:CGAL::CGAL> OpenMP::OpenMP_CXX)
set(${TARGET_NAME}_INSTALL_PUBLIC_DEPENDENCIES
    ${${PACKAGE_NAME}${TARGET_NAME}_RequiredLibsPublic}
    OpenMP::OpenMP_CXX)
target_compile_features(${TARGET_NAME} PUBLIC cxx_std_17)
if(MSVC)
    set_source_files_properties(src/SprayFootprintRemesher.cpp PROPERTIES COMPILE_OPTIONS /bigobj)
endif()

set_target_properties( ${TARGET_NAME} PROPERTIES
    FOLDER ${PACKAGE_NAME}
    DEBUG_POSTFIX _shared_${CMAKE_DEBUG_POSTFIX}
    RELEASE_POSTFIX _shared_${CMAKE_RELEASE_POSTFIX}
)

if(BuildTests)
    rs2026_add_test_unit(regression/DemoThicknessPredictionTest)
    rs2026_add_test_unit(regression/AlgorithmReproductionTest)
    rs2026_add_test_unit(regression/OptimalTrackSpacingTest)
    rs2026_add_test_unit(regression/RotationalSurfaceFitterTest)
    rs2026_add_test_unit(regression/SprayFootprintRemesherTest)
endif()

if( ExportPacakge${PACKAGE_NAME}_${TARGET_NAME} )
    function_InstallTarget(
        TARGET_NAME ${TARGET_NAME}
        PACKAGE_NAME ${PACKAGE_NAME}
        PACKAGE_INTERFACE_HEADERS ${abs_include_dir}
    )
endif()

message( STATUS "-------------  Config ${PACKAGE_NAME}::${TARGET_NAME}: ${CMAKE_CURRENT_SOURCE_DIR}  -------------\n" )
