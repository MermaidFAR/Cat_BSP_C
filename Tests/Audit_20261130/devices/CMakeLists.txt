set(MOTOR "${BSP_ROOT}/User_File/Device/Peripheral/Motor")
set(PROJECT_STUBS "${BSP_ROOT}/Tests/Boundary/stubs")

add_executable(motor_protocol_boundary
    motor_protocol_boundary.cpp
    ${BSP_ROOT}/User_File/System/Health/sys_health.c
    ${MOTOR}/DJImotor/dji_motor.c
    ${MOTOR}/QDrive/qd4310.c
    ${MOTOR}/DMmotor/dm_motor.c
    ${ALGORITHM}/PID/alg_pid.c
    ${ALGORITHM}/Filter/IIR/alg_filter_iir.c
    ${ALGORITHM}/Basic/alg_basic.c)
target_include_directories(motor_protocol_boundary PRIVATE
    stubs ${PROJECT_STUBS}
    ${BSP_ROOT}/User_File/BSP/CAN
    ${BSP_ROOT}/User_File/System/Health ${BSP_ROOT}/User_File/System/Init
    ${MOTOR}/DJImotor ${MOTOR}/QDrive ${MOTOR}/DMmotor
    ${ALGORITHM}/PID ${ALGORITHM}/Filter/IIR ${ALGORITHM}/Basic)
add_test(NAME motor_protocol_boundary COMMAND motor_protocol_boundary)

add_executable(dob_adrc_eso_boundary
    dob_adrc_eso_boundary.c
    ${ALGORITHM}/DOB/alg_dob.c
    ${ALGORITHM}/ADRC/alg_adrc.c
    ${ALGORITHM}/ESO/alg_eso.c
    ${ALGORITHM}/Basic/alg_basic.c)
target_include_directories(dob_adrc_eso_boundary PRIVATE
    ${PROJECT_STUBS}
    ${ALGORITHM}/Basic ${ALGORITHM}/DOB ${ALGORITHM}/ADRC ${ALGORITHM}/ESO)
add_test(NAME dob_adrc_eso_boundary COMMAND dob_adrc_eso_boundary)

if(UNIX)
    target_link_libraries(dob_adrc_eso_boundary PRIVATE m)
endif()

set(ERICTOOL "${BSP_ROOT}/User_File/Device/Peripheral/EricTool")
add_executable(erictool_boundary erictool_boundary.c ${ERICTOOL}/erictool.c ${ALGORITHM}/Basic/alg_basic.c)
target_include_directories(erictool_boundary PRIVATE stubs ${ERICTOOL} ${ALGORITHM}/Basic)
if(UNIX)
    target_link_libraries(erictool_boundary PRIVATE m)
endif()
add_test(NAME erictool_boundary COMMAND erictool_boundary)
