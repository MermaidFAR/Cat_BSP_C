/**
 * @file    sys_init.c
 * @author  zzm
 * @brief   板级外设、时基与系统初始化入口
 */

/* Includes ------------------------------------------------------------------*/

#include "sys_init.h"

#include "SEGGER_SYSVIEW.h"
#include "bsp_adc.h"
#include "bsp_bmi088.h"
#include "bsp_buzzer.h"
#include "bsp_can.h"
#include "bsp_key.h"
#include "bsp_ospi.h"
#include "bsp_power.h"
#include "bsp_spi.h"
#include "bsp_uart.h"
#include "bsp_usb.h"
#include "bsp_w25q64jv.h"
#include "bsp_ws2812.h"
#include "callback.h"
#include "erictool.h"
#include "sys_imu.h"
#include "sys_timestamp.h"
#include "usart.h"

/* Private variables ---------------------------------------------------------*/

// 全局初始化完成标志位
volatile bool init_finished = false;
static unsigned int init_errors = SYSTEM_INIT_ERROR_NONE;

/* Exported functions --------------------------------------------------------*/

unsigned int System_Get_Init_Errors(void)
{
    return init_errors;
}

void System_Init(void)
{
    init_finished = false;
    init_errors = SYSTEM_INIT_ERROR_NONE;

    SEGGER_SYSVIEW_Conf();
    // SEGGER_SYSVIEW_Stop();
    SYS_Timestamp_Init(&htim5);

    // 托管板载通信总线；按需接入的外部设备由应用层绑定对应回调。
    UART_Init(&huart1, NULL);
    UART_Init(&huart2, NULL);
    UART_Init(&huart3, NULL);
    UART_Init(&huart5, NULL);
    UART_Init(&huart6, NULL);
    UART_Init(&huart7, NULL);
    UART_Init(&huart10, NULL);
    USB_Init(NULL);

    // 陀螺仪 SPI 与 WS2812 SPI
    SPI_Init(&hspi2, SPI2_Callback);
    SPI_Init(&hspi6, NULL);

    // 片外 Flash OSPI
    OSPI_Init(&hospi2, OSPI2_Polling_Callback, OSPI2_Rx_Callback, OSPI2_Tx_Callback);

    // TIM5 为后续器件初始化提供微秒时间基准，TIM4 控制唤醒由 init_finished 放行。
    HAL_TIM_Base_Start_IT(&htim4);
    HAL_TIM_Base_Start_IT(&htim5);

    System_IMU_Configure();
    if (!BMI088_Init(&BSP_BMI088))
    {
        init_errors |= SYSTEM_INIT_ERROR_BMI088;
    }

    WS2812_Init(&BSP_WS2812);
    Buzzer_Init(&BSP_Buzzer);
    Key_Init(&BSP_Key);

    if (!W25Q64JV_Init(&BSP_W25Q64JV))
    {
        init_errors |= SYSTEM_INIT_ERROR_FLASH;
    }
    if (!ADC_Init(&hadc1, 1))
    {
        init_errors |= SYSTEM_INIT_ERROR_ADC1;
    }

    Power_Init_Outputs(&BSP_Power, true, true, true);
    EricTool_USB_Init(&EricTool_USB, NULL);

    // 完成寄存器配置和 VQF 初始化后，再启动陀螺仪 FIFO 采集。
    if (BMI088_Is_Initialized(&BSP_BMI088))
    {
        BMI088_Gyro_Start_FIFO_Acquisition(&BSP_BMI088.BMI088_Gyro);
    }

    init_finished = true;
}
