/**
 * @file alg_fsm.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 有限自动机
 * @version 1.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2025-08-15 1.1 修改为模板类更易于适配
 *
 * @copyright USTC-RoboWalker (c) 2023-2025
 *
 */

#ifndef ALG_FSM_H
#define ALG_FSM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

typedef enum Enum_Status_Stage
{
    FSM_STATUS_STAGE_DISABLE = 0,
    FSM_STATUS_STAGE_ENABLE
} Enum_Status_Stage;

typedef struct Struct_Status
{
    Enum_Status_Stage Status_Stage;
    uint32_t Count_Time;
} Struct_Status;

/**
 * @brief 按固定周期累计当前状态停留时间的有限状态机
 * 状态数组由调用者持有，宏可静态分配并绑定该数组。
 *
 */
typedef struct Struct_FSM
{
    Struct_Status *Status;
    uint8_t Status_Max;
    uint8_t Now_Status_Serial;
} Struct_FSM;

#define ALG_FSM_DEFINE(name, status_max)                                                                   \
    static Struct_Status name##_status[(status_max) > 0 && (status_max) <= UINT8_MAX ? (status_max) : -1]; \
    static Struct_FSM name = {name##_status, (status_max), 0}

bool FSM_Init(Struct_FSM *self, Struct_Status *status, uint8_t status_max, uint8_t now_status_serial);
uint8_t FSM_Get_Now_Status_Serial(const Struct_FSM *self);
void FSM_Set_Status(Struct_FSM *self, uint8_t next);
void FSM_TIM_Calculate_PeriodElapsedCallback(Struct_FSM *self);

#ifdef __cplusplus
}
#endif

#endif
