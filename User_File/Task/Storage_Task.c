/**
 * @file Storage_Task.c
 * @author zzm
 * @brief 预留存储任务入口
 */

/* Includes ------------------------------------------------------------------*/

#include "cmsis_os2.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

void Storage_Task(void *argument)
{
    (void) argument;
    osThreadExit();
}
