#ifndef USER_TASK_H
#define USER_TASK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cmsis_os2.h"

#ifdef __cplusplus
extern "C"
{
#endif

    void BMI088_Task(void *argument);
    void Can_Tx_Task(void *argument);
    void Control_Task(void *argument);
    void Ins_Task(void *argument);
    void Status_Task(void *argument);
    void Storage_Task(void *argument);
    void TIM1msTask(void *argument);
    void Transport_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* USER_TASK_H */