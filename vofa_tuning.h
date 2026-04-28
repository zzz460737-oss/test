#ifndef VOFA_TUNING_H
#define VOFA_TUNING_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "main.h"

void VofaTuning_Init(void);
void VofaTuning_Process(void);
uint8_t VofaTuning_TakePidUpdate(uint8_t *index, float *value);
void VofaTuning_PrintPidAck(uint8_t index, float value);
void VofaTuning_PrintPidState(float p1, float p2, float p3, float p4, float p5, float p6);
void VofaTuning_PrintTelemetry(float target,
                               float target_cm_s,
                               float requested_target,
                               float requested_target_cm_s,
                               float distance_cm,
                               float speed_ticks_s,
                               float speed_cm_s,
                               float right_target,
                               float left_target,
                               float right_speed,
                               float left_speed,
                               uint8_t right_pwm,
                               uint8_t left_pwm,
                               float yaw_target,
                               float yaw_error,
                               float yaw_correction,
                               float roll,
                               float pitch,
                               float yaw);
void VofaTuning_RxCpltCallback(UART_HandleTypeDef *huart);
void VofaTuning_TxCpltCallback(UART_HandleTypeDef *huart);
void VofaTuning_ErrorCallback(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif
