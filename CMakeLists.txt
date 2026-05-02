cmake_minimum_required(VERSION 3.14)
project(UWB_IMU_Fusion LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ── Fetch Eigen ──────────────────────────────────────────────────────────────
include(FetchContent)
FetchContent_Declare(
    eigen
    GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
    GIT_TAG        3.4.0
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(eigen)

# ── Header-only library (interface target) ───────────────────────────────────
add_library(uwb_imu_fusion INTERFACE)
target_include_directories(uwb_imu_fusion INTERFACE include)
target_link_libraries(uwb_imu_fusion INTERFACE Eigen3::Eigen)

# ── Demo executable ──────────────────────────────────────────────────────────
add_executable(uwb_imu_demo examples/uwb_imu_demo.cpp)
target_link_libraries(uwb_imu_demo PRIVATE uwb_imu_fusion)
