cmake_minimum_required(VERSION 3.16)
project(hw4_p4_cpp_eigen_racing LANGUAGES CXX)

# Enforce Modern C++17 (mirrors PRBonn kinematic-icp target-based CMake style)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

# Header-only library target for student implementation
add_library(hw4_racing_core INTERFACE)
target_include_directories(hw4_racing_core INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(hw4_racing_core INTERFACE Eigen3::Eigen)
target_compile_features(hw4_racing_core INTERFACE cxx_std_17)

# Test executable with strict runtime heap-allocation trap enabled
add_executable(test_hw4_main tests/test_hw4_main.cpp)
target_link_libraries(test_hw4_main PRIVATE hw4_racing_core)
target_compile_definitions(test_hw4_main PRIVATE EIGEN_RUNTIME_NO_MALLOC)
target_compile_options(test_hw4_main PRIVATE
  -O2
  -Wall
  -Wextra
  -Wconversion
  -Wno-sign-conversion
  -Wcast-align
)

enable_testing()
add_test(NAME hw4_ttc COMMAND test_hw4_main ttc)
add_test(NAME hw4_se2_interp COMMAND test_hw4_main se2)
add_test(NAME hw4_transform_zero_malloc COMMAND test_hw4_main transform)
