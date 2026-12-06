#ifndef AUDIT_DEVICES_BMI088_H
#define AUDIT_DEVICES_BMI088_H

#include <stdint.h>

typedef struct Struct_BMI088_Health_Snapshot
{
    uint64_t Published_At_Us;
    uint32_t SPI2_Error_Counter, SPI_Transfer_Timeout_Counter, SPI_Recovery_Counter;
    uint32_t Gyro_Queue_Drop_Count, Gyro_FIFO_Overrun_Count, Gyro_Outlier_Counter;
    uint32_t Accel_Update_Rejected_Counter, Timestamp_Anomaly_Counter, VQF_Reset_Counter;
} Struct_BMI088_Health_Snapshot;

#include <stdbool.h>
#include <stdint.h>

typedef struct { uint8_t unused; } Struct_BMI088;
static Struct_BMI088 BSP_BMI088;
static inline bool BMI088_Is_Initialized(const Struct_BMI088 *self) { (void)self; return false; }
static inline bool BMI088_Get_Health_Snapshot(const Struct_BMI088 *self, Struct_BMI088_Health_Snapshot *snapshot, uint64_t *sample_us)
{
    (void) self;
    *snapshot = (Struct_BMI088_Health_Snapshot){0};
    *sample_us = 0;
    return false;
}

#endif
