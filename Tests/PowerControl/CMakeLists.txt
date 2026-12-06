cmake_minimum_required(VERSION 3.22)
project(H7_BSP_PowerControl_Tests LANGUAGES C)

get_filename_component(BSP_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
set(ALGORITHM "${BSP_ROOT}/User_File/Middleware/Algorithm")
set(APPLICATION "${BSP_ROOT}/User_File/Application/PowerControl")

add_executable(power_control_tests
    power_control_tests.c
    ${APPLICATION}/power_control.c
    ${ALGORITHM}/RLS/alg_rls.c
    ${ALGORITHM}/Basic/alg_basic.c
)
set_target_properties(power_control_tests PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
target_include_directories(power_control_tests PRIVATE
    ${APPLICATION}
    ${ALGORITHM}/RLS
    ${ALGORITHM}/Basic
)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_link_libraries(power_control_tests PRIVATE m)
    target_compile_options(power_control_tests PRIVATE -Wall -Wextra -Werror=return-type)
elseif(MSVC)
    target_compile_options(power_control_tests PRIVATE /utf-8)
endif()

enable_testing()
foreach(group limit identification invalid sustained_identification)
    add_test(NAME power_control_${group} COMMAND power_control_tests ${group})
endforeach()
