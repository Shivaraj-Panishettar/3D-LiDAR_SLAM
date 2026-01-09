
file(GLOB SOURCES "*.cpp")
add_executable(unit_tests ${SOURCES})
target_link_libraries(unit_tests slam_core_lib GTest::GTest GTest::Main)
