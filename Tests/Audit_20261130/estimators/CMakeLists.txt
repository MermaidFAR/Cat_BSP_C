add_library(audit_estimation STATIC
    ${ALGORITHM}/Basic/alg_basic.c
    ${ALGORITHM}/Quaternion/alg_quaternion.c
    ${ALGORITHM}/PID/alg_pid.c
    ${ALGORITHM}/Filter/VQF/alg_filter_vqf.c
    ${ALGORITHM}/Filter/IIR/alg_filter_iir.c
    ${ALGORITHM}/Filter/Polynomial/alg_filter_polynomial.c)
target_include_directories(audit_estimation PUBLIC
    ${ALGORITHM}/Basic ${ALGORITHM}/Quaternion
    ${ALGORITHM}/PID
    ${ALGORITHM}/Filter/VQF ${ALGORITHM}/Filter/IIR ${ALGORITHM}/Filter/Polynomial)

foreach(module pid_boundary kalman_ekf_boundary vqf_numerical)
    add_executable(${module} ${module}.cpp)
    target_link_libraries(${module} PRIVATE audit_estimation)
    add_test(NAME ${module} COMMAND ${module})
endforeach()

target_include_directories(kalman_ekf_boundary PRIVATE ${ALGORITHM}/../Algorithm_Cpp)
