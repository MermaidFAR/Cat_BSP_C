cmake_minimum_required(VERSION 3.22)
project(H7_Algorithm_Bench LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
get_filename_component(BSP_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(ALGORITHM "${BSP_ROOT}/User_File/Middleware/Algorithm")
set(MODULE_SOURCES
    Basic/alg_basic ADRC/alg_adrc CBF/alg_cbf DOB/alg_dob ESO/alg_eso
    LQR/alg_lqr PID/alg_pid RLS/alg_rls Quaternion/alg_quaternion Complex/alg_complex
    FSM/alg_fsm Queue/alg_queue Pulse/alg_pulse Slope/alg_slope Trajectory/alg_trajectory
    SMC/alg_smc Fuzzy/alg_fuzzy Filter/AlphaBeta/alg_filter_alpha_beta
    Filter/IIR/alg_filter_iir Filter/Frequency/alg_filter_frequency
    Filter/OneEuro/alg_filter_one_euro Filter/Polynomial/alg_filter_polynomial
    Filter/VQF/alg_filter_vqf)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-Wall -Wextra)
endif()
add_library(bench_algorithms STATIC)
if(UNIX)
    target_link_libraries(bench_algorithms PUBLIC m)
endif()
foreach(stem IN LISTS MODULE_SOURCES)
    get_filename_component(folder "${stem}" DIRECTORY)
    target_sources(bench_algorithms PRIVATE "${ALGORITHM}/${stem}.c")
    target_include_directories(bench_algorithms PUBLIC "${ALGORITHM}/${folder}")
endforeach()

enable_testing()
foreach(suite test_modern_control test_filters_and_shaping test_math_and_containers)
    add_executable(${suite} ${suite}.cpp)
    target_include_directories(${suite} PRIVATE "${ALGORITHM}/../Algorithm_Cpp")
    target_link_libraries(${suite} PRIVATE bench_algorithms)
    add_test(NAME ${suite} COMMAND ${suite} "${CMAKE_CURRENT_BINARY_DIR}/${suite}.json")
endforeach()
add_executable(vqf_cli_runner vqf_cli_runner.cpp)
target_link_libraries(vqf_cli_runner PRIVATE bench_algorithms)

# Exercise the C ABI from a standalone translation unit.
add_executable(quaternion_link_probe quaternion_link_probe.c)
target_link_libraries(quaternion_link_probe PRIVATE bench_algorithms)

# Reuse the estimator boundary cases to exercise both optional filter templates.
add_executable(kalman_ekf_boundary ../Audit_20261130/estimators/kalman_ekf_boundary.cpp)
target_include_directories(kalman_ekf_boundary PRIVATE "${ALGORITHM}/../Algorithm_Cpp")
target_link_libraries(kalman_ekf_boundary PRIVATE bench_algorithms)
add_test(NAME kalman_ekf_boundary COMMAND kalman_ekf_boundary)
add_test(NAME quaternion_link_probe COMMAND quaternion_link_probe)
