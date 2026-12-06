#ifndef HIL_BSP_BMI088_H
#define HIL_BSP_BMI088_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct Struct_BMI088_Health_Snapshot
{
    uint64_t Published_At_Us;
    uint32_t SPI2_Error_Counter, SPI_Transfer_Timeout_Counter, SPI_Recovery_Counter;
    uint32_t Gyro_Queue_Drop_Count, Gyro_FIFO_Overrun_Count, Gyro_Outlier_Counter;
    uint32_t Accel_Update_Rejected_Counter, Timestamp_Anomaly_Counter, VQF_Reset_Counter;
} Struct_BMI088_Health_Snapshot;

typedef struct Struct_BMI088
{
    bool initialized;
} Struct_BMI088;

extern Struct_BMI088 BSP_BMI088;
bool BMI088_Is_Initialized(const Struct_BMI088 *self);
bool BMI088_Get_Health_Snapshot(const Struct_BMI088 *self, Struct_BMI088_Health_Snapshot *snapshot, uint64_t *sample_us);

#ifdef __cplusplus
}
#endif
#endif
