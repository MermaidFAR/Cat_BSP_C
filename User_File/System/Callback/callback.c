/**
 * @file    callback.c
 * @brief   中断回调统一分发中心
 * @author  zzm
 * @version 1.0
 * @date    2026-04-09
 *
 * @details 本文件集中实现 HAL 弱回调的覆写与分发，
 *          包括 GPIO 外部中断(EXTI)、定时器(TIM)周期中断与 SPI 完成回调，
 *          按外设实例路由到对应的设备层处理函数
 *
 * @note    使用前请确保相关外设已正确初始化，且 init_finished 已置位
 *
 * @copyright Copyright (c) 2024
 */

#include "callback.h"
#include "bsp_bmi088.h"
#include "bsp_w25q64jv.h"
#include "cmsis_os2.h"
#include "sys_timestamp.h"
#include <stdint.h>

extern osThreadId_t ControlTaskHandle;

/**
 * @brief 每3600s调用一次
 *
 */
static void Task3600s_Callback(void)
{
    SYS_Timestamp_TIM_3600s_PeriodElapsedCallback();
}

/** @brief 使用 TIM4 的 1 ms 节拍提供 1 kHz 控制基准。 */
static void Task1ms_Callback(void)
{
    if (ControlTaskHandle != NULL)
    {
        osThreadFlagsSet(ControlTaskHandle, 0x0001);
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (!init_finished)
    {
        return;
    }

    if (GPIO_Pin == BMI088_ACCEL__INTERRUPT_Pin ||
        GPIO_Pin == BMI088_GYRO__INTERRUPT_Pin)
    {
        BMI088_EXTI_Flag_Callback(&BSP_BMI088, GPIO_Pin);
    }
}

void TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (!init_finished)
    {
        return;
    }
    else if (htim->Instance == TIM4)
    {
        Task1ms_Callback();
    }
    else if (htim->Instance == TIM5)
    {
        Task3600s_Callback();
    }
}

void SPI2_Callback(uint8_t *tx, uint8_t *rx, uint16_t tx_len, uint16_t rx_len)
{
    (void) tx;
    (void) rx;
    (void) tx_len;
    (void) rx_len;
    if ((SPI2_Manage_Object.Activate_GPIOx == BMI088_ACCEL__SPI_CS_GPIO_Port &&
         SPI2_Manage_Object.Activate_GPIO_Pin == BMI088_ACCEL__SPI_CS_Pin) ||
        (SPI2_Manage_Object.Activate_GPIOx == BMI088_GYRO__SPI_CS_GPIO_Port &&
         SPI2_Manage_Object.Activate_GPIO_Pin == BMI088_GYRO__SPI_CS_Pin))
    {
        BMI088_SPI_RxCpltCallback(&BSP_BMI088);
    }
}

void OSPI2_Polling_Callback(void)
{
    W25Q64JV_OSPI_StatusMatchCallback(&BSP_W25Q64JV);
}

void OSPI2_Rx_Callback(uint8_t *buffer)
{
    (void) buffer;
    W25Q64JV_OSPI_RxCallback(&BSP_W25Q64JV);
}

void OSPI2_Tx_Callback(uint8_t *buffer)
{
    (void) buffer;
    W25Q64JV_OSPI_TxCallback(&BSP_W25Q64JV);
}
