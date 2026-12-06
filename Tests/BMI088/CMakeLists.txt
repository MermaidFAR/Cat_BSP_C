cmake_minimum_required(VERSION 3.22)
project(H7_BSP_BMI088_Tests LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
get_filename_component(BSP_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
set(ALGORITHM "${BSP_ROOT}/User_File/Middleware/Algorithm")
set(IMU "${BSP_ROOT}/User_File/Device/Onboard/BMI088")

add_executable(bmi088_calibration_test
    bmi088_calibration_test.c
    ${IMU}/bsp_bmi088.c
    ${ALGORITHM}/Filter/VQF/alg_filter_vqf.c
    ${ALGORITHM}/Quaternion/alg_quaternion.c
    ${ALGORITHM}/Basic/alg_basic.c
)
target_compile_definitions(bmi088_calibration_test PRIVATE USE_HAL_DRIVER STM32H723xx)
target_include_directories(bmi088_calibration_test PRIVATE
    ${BSP_ROOT}/Tests/SPIRecovery/stubs
    ${BSP_ROOT}/User_File/BSP/SPI
    ${BSP_ROOT}/Core/Inc
    ${IMU}
    ${ALGORITHM}/Basic
    ${ALGORITHM}/PID
    ${ALGORITHM}/Filter/IIR
    ${ALGORITHM}/Filter/VQF
    ${ALGORITHM}/Quaternion
    ${BSP_ROOT}/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2
)
target_include_directories(bmi088_calibration_test SYSTEM PRIVATE
    ${BSP_ROOT}/Drivers/STM32H7xx_HAL_Driver/Inc
    ${BSP_ROOT}/Drivers/CMSIS/Device/ST/STM32H7xx/Include
    ${BSP_ROOT}/Drivers/CMSIS/Include
)
target_compile_options(bmi088_calibration_test PRIVATE
    -Wall -Wextra -Werror=return-type -Wno-int-to-pointer-cast -Wno-pointer-to-int-cast
    -ffunction-sections -fdata-sections
)
target_link_libraries(bmi088_calibration_test PRIVATE m)
target_link_options(bmi088_calibration_test PRIVATE -Wl,--gc-sections)

enable_testing()
foreach(scenario
    default_identity
    calibration_independent_of_heater
    mount_rotation_upside_down
    mount_rotation_tilted_dynamic
    api_validation
    raw_yaw_after_init
    raw_yaw_after_timeout_reset)
    add_test(NAME bmi088_${scenario} COMMAND bmi088_calibration_test ${scenario})
endforeach()
