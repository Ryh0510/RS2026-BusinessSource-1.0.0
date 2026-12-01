add_executable(SprayFootprintRemesherTest main.cpp)
target_link_libraries(SprayFootprintRemesherTest PRIVATE SMRobotSpray::SprayThicknessPrediction CGAL::CGAL)
set_target_properties(SprayFootprintRemesherTest PROPERTIES FOLDER tests/SMRobotSpray)
add_test(NAME SprayFootprintRemesherTest COMMAND $<TARGET_FILE:SprayFootprintRemesherTest>)
set(SMROBOT_FOOTPRINT_TEST_MESH "${PROJECT_SOURCE_DIR}/data/model/Azhaunhau.STL" CACHE FILEPATH
    "Optional real STL fixture for the upstream remesher regression")
if(EXISTS "${SMROBOT_FOOTPRINT_TEST_MESH}")
    add_test(NAME SprayFootprintRemesherModelTest COMMAND $<TARGET_FILE:SprayFootprintRemesherTest>
        "${SMROBOT_FOOTPRINT_TEST_MESH}")
endif()
