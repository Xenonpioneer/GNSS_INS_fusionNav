cmake_minimum_required(VERSION 3.10)

project(ESKF_project)

set(CMAKE_CXX_STANDARD 14)

find_package(Eigen3 REQUIRED)

add_library(eskf_engine src/eskf_fusion.cpp)

target_include_directories(
    eskf_engine PUBLIC 
    ${PROJECT_SOURCE_DIR}/include
    ${EIGEN3_INCLUDE_DIRS}
)

add_executable(my_fusion_node src/main.cpp)

target_link_libraries(my_fusion_node eskf_engine Eigen3::Eigen pthread)
