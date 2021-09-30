cmake_minimum_required(VERSION 3.0.2)
project(traace_mpc)

set(UNITAIR_PATH "${PROJECT_SOURCE_DIR}/../../unitair")
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

include_directories(
  "${UNITAIR_PATH}/src"
  ${EIGEN3_INCLUDE_DIR}
  ${YAML_CPP_INCLUDE_DIR}
)

add_compile_options(-std=c++14)
add_compile_options(-O3 -ffast-math)
add_compile_options(-Wall)

add_executable(gentraj gentraj.cpp "${UNITAIR_PATH}/src/guidance/planner.cpp")
target_link_libraries(gentraj ${YAML_CPP_LIBRARIES})
