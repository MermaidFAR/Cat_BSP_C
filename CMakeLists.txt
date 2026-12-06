cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME H7_BSP)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME} LANGUAGES C ASM)
message("Build type: " ${CMAKE_BUILD_TYPE})

set(CMAKE_C_FLAGS_DEBUG "-Og -g3")

set(H7_FREERTOS_DTCM_HEAP_SIZE "49152" CACHE STRING
    "FreeRTOS heap bytes retained in DTCMRAM; the remainder is placed in RAM_D1")
if(NOT H7_FREERTOS_DTCM_HEAP_SIZE MATCHES "^[0-9]+$")
    message(FATAL_ERROR "H7_FREERTOS_DTCM_HEAP_SIZE must be an unsigned integer")
endif()
if(H7_FREERTOS_DTCM_HEAP_SIZE LESS 1024 OR
   H7_FREERTOS_DTCM_HEAP_SIZE GREATER_EQUAL 65536)
    message(FATAL_ERROR
        "H7_FREERTOS_DTCM_HEAP_SIZE must be in [1024, 65535]")
endif()
math(EXPR H7_FREERTOS_DTCM_HEAP_REMAINDER
    "${H7_FREERTOS_DTCM_HEAP_SIZE} % 8")
if(NOT H7_FREERTOS_DTCM_HEAP_REMAINDER EQUAL 0)
    message(FATAL_ERROR
        "H7_FREERTOS_DTCM_HEAP_SIZE must be 8-byte aligned")
endif()
message(STATUS
    "FreeRTOS heap: ${H7_FREERTOS_DTCM_HEAP_SIZE} bytes in DTCMRAM, remainder in RAM_D1")

include_directories(
    ${CMAKE_SOURCE_DIR}/SystemView/SEGGER
    ${CMAKE_SOURCE_DIR}/SystemView/FreeRTOS
    ${CMAKE_SOURCE_DIR}/SystemView/Config
    ${CMAKE_SOURCE_DIR}/SystemView/FreeRTOS/Config

)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
   
)
include("${CMAKE_SOURCE_DIR}/User_Config/Linker/h7_linker.cmake")

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

get_target_property(RTOS_SRC FreeRTOS SOURCES)

list(FILTER RTOS_SRC EXCLUDE REGEX "port\\.c$")

list(APPEND RTOS_SRC
    "${CMAKE_SOURCE_DIR}/User_Config/FreeRTOS_Patch/port_patched.c"
    "${CMAKE_SOURCE_DIR}/User_Config/FreeRTOS_Patch/heap_regions_patched.c"
)

set_target_properties(FreeRTOS PROPERTIES SOURCES "${RTOS_SRC}")
target_compile_definitions(FreeRTOS PRIVATE
    configHEAP_5_REGIONS=SYS_FreeRTOS_Heap_Regions
    H7_FREERTOS_DTCM_HEAP_SIZE=${H7_FREERTOS_DTCM_HEAP_SIZE}U
)

# CMSIS-DSP prebuilt library
set(CMSIS_DSP_LIBRARY
    "${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/ARM/DSP/Lib/libarm_cortexM7lfsp_math.a"
)

if(NOT EXISTS "${CMSIS_DSP_LIBRARY}")
    message(FATAL_ERROR
        "CMSIS-DSP library is missing: ${CMSIS_DSP_LIBRARY}"
    )
endif()

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/CBF/alg_cbf.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/LQR/alg_lqr.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/ADRC/alg_adrc.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Basic/alg_basic.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/DOB/alg_dob.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/ESO/alg_eso.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/AlphaBeta/alg_filter_alpha_beta.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/FSM/alg_fsm.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Fuzzy/alg_fuzzy.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/Frequency/alg_filter_frequency.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/IIR/alg_filter_iir.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/OneEuro/alg_filter_one_euro.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/Polynomial/alg_filter_polynomial.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/VQF/alg_filter_vqf.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/PID/alg_pid.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Complex/alg_complex.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Quaternion/alg_quaternion.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Queue/alg_queue.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/RLS/alg_rls.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Slope/alg_slope.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Trajectory/alg_trajectory.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/SMC/alg_smc.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/BSP/ADC/bsp_adc.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/BSP/SPI/bsp_spi.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/Callback/callback.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/Timestamp/sys_timestamp.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/IMU/sys_imu.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/Power/bsp_power.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/BMI088/bsp_bmi088.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/BMI088/Accel/bsp_bmi088_accel.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/BMI088/Accel/bsp_bmi088_accel_register.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/BMI088/Gyro/bsp_bmi088_gyro.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/BMI088/Gyro/bsp_bmi088_gyro_register.c
        ${CMAKE_CURRENT_LIST_DIR}/SystemView/SEGGER/SEGGER_RTT.c
        ${CMAKE_CURRENT_LIST_DIR}/SystemView/SEGGER/SEGGER_SYSVIEW.c
        ${CMAKE_CURRENT_LIST_DIR}/SystemView/SEGGER/SEGGER_RTT_printf.c
        ${CMAKE_CURRENT_LIST_DIR}/SystemView/FreeRTOS/SEGGER_SYSVIEW_FreeRTOS.c
        ${CMAKE_CURRENT_LIST_DIR}/SystemView/FreeRTOS/Config/SEGGER_SYSVIEW_Config_FreeRTOS.c
        ${CMAKE_CURRENT_LIST_DIR}/SystemView/SEGGER/SEGGER_RTT_ASM_ARMv7M.S
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/Init/sys_init.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Task/Ins_Task.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Task/Transport_Task.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Task/Can_Tx_Task.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/BSP/CAN/bsp_can.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/BSP/UART/bsp_uart.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/BSP/USB/bsp_usb.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/BSP/OSPI/bsp_ospi.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/W25Q64JV/bsp_w25q64jv_register.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/W25Q64JV/bsp_w25q64jv.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/Buzzer/bsp_buzzer.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/Key/bsp_key.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/WS2812/bsp_ws2812.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Peripheral/EricTool/erictool.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Task/TIM_1ms_Task.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Task/BMI088_Task.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Task/Storage_Task.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Task/Status_Task.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/Health/sys_health.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Peripheral/Motor/QDrive/qd4310.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Peripheral/Motor/DMmotor/dm_motor.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Peripheral/Motor/DJImotor/dji_motor.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Pulse/alg_pulse.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Task/Control_Task.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Application/SpinMode/spin_mode.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Application/PowerControl/power_control.c

)

get_target_property(H7_BSP_USER_SOURCES ${CMAKE_PROJECT_NAME} SOURCES)
list(FILTER H7_BSP_USER_SOURCES INCLUDE REGEX "(^|/)User_File/.*\\.c$")
set_property(SOURCE ${H7_BSP_USER_SOURCES} APPEND PROPERTY
    COMPILE_OPTIONS -Wextra -Wdouble-promotion -Wshadow -Wstrict-prototypes
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
        User_File/Middleware/Algorithm/ADRC
        User_File/Middleware/Algorithm/Basic
        User_File/Middleware/Algorithm/Complex
        User_File/Middleware/Algorithm/DOB
        User_File/Middleware/Algorithm/ESO
        User_File/Middleware/Algorithm/Filter/AlphaBeta
        User_File/Middleware/Algorithm/Filter/Frequency
        User_File/Middleware/Algorithm/Filter/IIR
        User_File/Middleware/Algorithm/Filter/OneEuro
        User_File/Middleware/Algorithm/Filter/Polynomial
        User_File/Middleware/Algorithm/Filter/VQF
        User_File/Middleware/Algorithm/FSM
        User_File/Middleware/Algorithm/Fuzzy
        User_File/Middleware/Algorithm/CBF
        User_File/Middleware/Algorithm/LQR
        User_File/Middleware/Algorithm/PID
        User_File/Middleware/Algorithm/Quaternion
        User_File/Middleware/Algorithm/Queue
        User_File/Middleware/Algorithm/RLS
        User_File/Middleware/Algorithm/Slope
        User_File/Middleware/Algorithm/Trajectory
        User_File/Middleware/Algorithm/SMC
        User_File/BSP/ADC
        User_File/BSP/SPI
        User_File/System/Critical
        User_File/System/Callback
        User_File/System/Timestamp
        User_File/System/IMU
        User_File/Device/Onboard/Power
        User_File/Device/Onboard/BMI088
        User_File/Device/Onboard/BMI088/Accel
        User_File/Device/Onboard/BMI088/Gyro
        Middlewares/ST/ARM/DSP/Inc
        User_File/System/Init
        User_File/Task
        User_File/System/Health
        User_File/BSP/CAN
        User_File/BSP/UART
        User_File/BSP/USB
        User_File/BSP/OSPI
        User_File/Device/Onboard/W25Q64JV
        User_File/Device/Onboard/Buzzer
        User_File/Device/Onboard/Key
        User_File/Device/Onboard/WS2812
        User_File/Device/Peripheral/EricTool
        User_File/Device/Peripheral/Motor/QDrive
        User_File/Device/Peripheral/Motor/DMmotor
        User_File/Device/Peripheral/Motor/DJImotor
        User_File/Middleware/Algorithm/Pulse
        User_File/Application/SpinMode
        User_File/Application/PowerControl
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
    "${CMSIS_DSP_LIBRARY}"
)
