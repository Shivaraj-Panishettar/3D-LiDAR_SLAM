
file(GLOB_RECURSE SOURCES "*.cpp")
file(GLOB_RECURSE HEADERS "*.hpp")

add_library(slam_middleware_lib ${SOURCES} ${HEADERS})
target_include_directories(slam_middleware_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../..)
target_include_directories(slam_middleware_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include) # if exists
    