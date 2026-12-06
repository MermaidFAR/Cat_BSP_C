#include "alg_fsm.h"
#include <string.h>

bool FSM_Init(Struct_FSM *self, Struct_Status *status, uint8_t status_max, uint8_t now_status_serial)
{
    if (!self || !status || !status_max)
    {
        return false;
    }
    self->Status = status;
    self->Status_Max = status_max;
    self->Now_Status_Serial = now_status_serial < status_max ? now_status_serial : 0;
    memset(status, 0, sizeof(*status) * status_max);
    status[self->Now_Status_Serial].Status_Stage = FSM_STATUS_STAGE_ENABLE;
    return true;
}

uint8_t FSM_Get_Now_Status_Serial(const Struct_FSM *self)
{
    return self->Now_Status_Serial;
}

void FSM_Set_Status(Struct_FSM *self, uint8_t next)
{
    if (next >= self->Status_Max)
        return;
    if (self->Now_Status_Serial < self->Status_Max)
    {
        self->Status[self->Now_Status_Serial] = (Struct_Status){0};
    }
    self->Status[next].Status_Stage = FSM_STATUS_STAGE_ENABLE;
    self->Now_Status_Serial = next;
}

void FSM_TIM_Calculate_PeriodElapsedCallback(Struct_FSM *self)
{
    if (self->Now_Status_Serial < self->Status_Max)
    {
        self->Status[self->Now_Status_Serial].Count_Time++;
    }
}
