/**
 * @file sys_imu.c
 * @author zzm
 * @brief IMU系统级参数配置
 * @version 1.0
 * @date 2026-08-12
 */

/* Includes ------------------------------------------------------------------*/

#include "sys_imu.h"

#include "bsp_bmi088.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 设置BMI088使用的VQF姿态与零偏估计参数
 *
 * @details
 * 此处只选择整机参数并交给BMI088，不包含传感器操作或算法实现。
 * 参数在BMI088_Init()中用于初始化VQF，因此必须先配置、后初始化。
 */
void System_IMU_Configure(void)
{
    Struct_BMI088_VQF_Config config;

    BMI088_VQF_Config_Default(&config);
    // 板级静止判定允许 3.5 deg/s 的陀螺仪振动。
    config.Parameter.Rest_Threshold_Gyro_Deg_S = 3.5f;
    BMI088_Set_VQF_Config(&BSP_BMI088, &config);
}
