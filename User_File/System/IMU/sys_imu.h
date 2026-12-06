/**
 * @file sys_imu.h
 * @author zzm
 * @brief IMU系统级参数配置入口
 * @version 1.0
 * @date 2026-08-12
 *
 * @details
 * 本模块只集中设置整机使用的IMU参数，不执行传感器初始化、数据采集或姿态解算。
 * 器件采集与滤波分别由 BMI088 和 VQF 实现。
 */

#ifndef SYS_IMU_H
#define SYS_IMU_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /* Includes ------------------------------------------------------------------*/

    /* Exported macros -----------------------------------------------------------*/

    /* Exported types ------------------------------------------------------------*/

    /* Exported variables --------------------------------------------------------*/

    /* Exported function declarations --------------------------------------------*/

    /**
     * @brief 将整机选定的VQF参数写入BMI088
     *
     * @details
     * 必须在BMI088_Init()之前调用。该函数只写入配置，便于在一个位置调整
     * 采样周期、姿态修正速度、零偏估计和静止判定策略。
     */
    void System_IMU_Configure(void);

#ifdef __cplusplus
}
#endif

#endif
