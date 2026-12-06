cmake_minimum_required(VERSION 3.22)
project(H7_System_HIL LANGUAGES C CXX)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

get_filename_component(ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(USER "${ROOT}/User_File")
set(ALG "${USER}/Middleware/Algorithm")
set(MOTOR "${USER}/Device/Peripheral/Motor")
find_package(Boost CONFIG REQUIRED COMPONENTS json)

add_executable(system_hil
    test_system_hil_scenarios.cpp virtual_robot_rig.cpp stubs/virtual_hal.cpp)
set(PRODUCTION
    ${USER}/System/Health/sys_health.c ${USER}/BSP/CAN/bsp_can.c
    ${MOTOR}/DJImotor/dji_motor.c ${MOTOR}/DMmotor/dm_motor.c ${MOTOR}/QDrive/qd4310.c
    ${USER}/Application/PowerControl/power_control.c ${USER}/Application/SpinMode/spin_mode.c
    ${ALG}/RLS/alg_rls.c ${ALG}/PID/alg_pid.c ${ALG}/FSM/alg_fsm.c
    ${ALG}/Basic/alg_basic.c ${ALG}/Filter/IIR/alg_filter_iir.c)
target_sources(system_hil PRIVATE ${PRODUCTION})
target_include_directories(system_hil PRIVATE stubs ${USER}/System/Critical ${USER}/System/Init)
foreach(source IN LISTS PRODUCTION)
    get_filename_component(directory "${source}" DIRECTORY)
    target_include_directories(system_hil PRIVATE "${directory}")
endforeach()
target_compile_options(system_hil PRIVATE -Wall -Wextra -Werror=return-type -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
target_link_options(system_hil PRIVATE -fsanitize=address,undefined -no-pie)
target_link_libraries(system_hil PRIVATE Boost::json m)

enable_testing()
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/reports")
foreach(scenario IN ITEMS normal_boot_and_spin_cruise single_motor_disconnect_and_recovery
        power_brownout_and_compound_fault can_bus_backpressure_isolation
        power_control_rls_and_budget_cap health_seqlock_and_stale_guard)
    add_test(NAME ${scenario} COMMAND system_hil "${scenario}" "${CMAKE_CURRENT_BINARY_DIR}/reports/${scenario}.json")
endforeach()
