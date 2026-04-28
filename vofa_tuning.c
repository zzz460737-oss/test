#include "vofa_tuning.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "usart.h"

#define VOFA_TUNING_PACKET_MAX_LEN  31U
#define VOFA_TUNING_TX_MAX_LEN      192U

static uint8_t g_vofa_rx_byte = 0U;
static char g_vofa_rx_buffer[VOFA_TUNING_PACKET_MAX_LEN + 1U];
static char g_vofa_packet[VOFA_TUNING_PACKET_MAX_LEN + 1U];
static char g_vofa_tx_buffer[VOFA_TUNING_TX_MAX_LEN];
static uint8_t g_vofa_rx_index = 0U;
static volatile uint8_t g_vofa_packet_ready = 0U;
static volatile uint8_t g_vofa_tx_busy = 0U;

static void VofaTuning_StartReceive(void)
{
    (void)HAL_UART_Receive_IT(&huart2, &g_vofa_rx_byte, 1U);
}

static uint8_t VofaTuning_SendLine(const char *line)
{
    size_t len;

    if ((line == 0) || (g_vofa_tx_busy != 0U))
    {
        return 0U;
    }

    len = strlen(line);
    if ((len == 0U) || (len >= VOFA_TUNING_TX_MAX_LEN))
    {
        return 0U;
    }

    memcpy(g_vofa_tx_buffer, line, len + 1U);
    g_vofa_tx_busy = 1U;
    if (HAL_UART_Transmit_DMA(&huart2, (uint8_t *)g_vofa_tx_buffer, (uint16_t)len) != HAL_OK)
    {
        g_vofa_tx_busy = 0U;
        return 0U;
    }

    return 1U;
}

static uint8_t VofaTuning_ParsePacket(const char *packet, uint8_t *index, float *value)
{
    char *end_ptr;
    unsigned long parsed_index;
    float parsed_value;

    if ((packet == 0) || (index == 0) || (value == 0))
    {
        return 0U;
    }

    if ((packet[0] != '#') || (packet[1] != 'P'))
    {
        return 0U;
    }

    parsed_index = strtoul(&packet[2], &end_ptr, 10);
    if ((end_ptr == &packet[2]) || (*end_ptr != '='))
    {
        return 0U;
    }

    parsed_value = strtof(end_ptr + 1, &end_ptr);
    if ((*end_ptr != '!') || (end_ptr[1] != '\0'))
    {
        return 0U;
    }

    *index = (uint8_t)parsed_index;
    *value = parsed_value;
    return 1U;
}

void VofaTuning_Init(void)
{
    g_vofa_rx_byte = 0U;
    g_vofa_rx_index = 0U;
    g_vofa_packet_ready = 0U;
    g_vofa_tx_busy = 0U;
    g_vofa_rx_buffer[0] = '\0';
    g_vofa_packet[0] = '\0';
    g_vofa_tx_buffer[0] = '\0';
    VofaTuning_StartReceive();
}

void VofaTuning_Process(void)
{
    if (HAL_UART_GetState(&huart2) == HAL_UART_STATE_READY)
    {
        VofaTuning_StartReceive();
    }
}

uint8_t VofaTuning_TakePidUpdate(uint8_t *index, float *value)
{
    if (g_vofa_packet_ready == 0U)
    {
        return 0U;
    }

    g_vofa_packet_ready = 0U;
    return VofaTuning_ParsePacket(g_vofa_packet, index, value);
}

void VofaTuning_PrintPidAck(uint8_t index, float value)
{
    char line[64];

    snprintf(line, sizeof(line), "ack_p:%u,ack_val:%.3f\n", index, value);
    (void)VofaTuning_SendLine(line);
}

void VofaTuning_PrintPidState(float p1, float p2, float p3, float p4, float p5, float p6)
{
    char line[160];

    snprintf(line, sizeof(line),
             "param,yaw_kp=%.3f,yaw_ki=%.3f,yaw_kd=%.3f,spd_kp=%.3f,spd_ki=%.3f,spd_kd=%.3f\n",
             p1,
             p2,
             p3,
             p4,
             p5,
             p6);
    (void)VofaTuning_SendLine(line);
}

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
                               float yaw)
{
    char line[VOFA_TUNING_TX_MAX_LEN];

    (void)yaw_target;
    (void)roll;
    (void)pitch;

    snprintf(line, sizeof(line),
             "C,req=%.0f,reqcm=%.1f,t=%.0f,tcm=%.1f,d=%.1f,v=%.0f,vcm=%.1f,rt=%.0f,lt=%.0f,rv=%.0f,lv=%.0f,rp=%u,lp=%u,yaw=%.2f,ye=%.2f,yc=%.0f\n",
             requested_target,
             requested_target_cm_s,
             target,
             target_cm_s,
             distance_cm,
             speed_ticks_s,
             speed_cm_s,
             right_target,
             left_target,
             right_speed,
             left_speed,
             right_pwm,
             left_pwm,
             yaw,
             yaw_error,
             yaw_correction);
    (void)VofaTuning_SendLine(line);
}

void VofaTuning_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart2)
    {
        return;
    }

    if (g_vofa_rx_byte == '#')
    {
        g_vofa_rx_index = 0U;
    }

    if (g_vofa_rx_index < VOFA_TUNING_PACKET_MAX_LEN)
    {
        g_vofa_rx_buffer[g_vofa_rx_index++] = (char)g_vofa_rx_byte;
        g_vofa_rx_buffer[g_vofa_rx_index] = '\0';
    }
    else
    {
        g_vofa_rx_index = 0U;
    }

    if (g_vofa_rx_byte == '!')
    {
        uint8_t copy_index;

        for (copy_index = 0U; copy_index <= g_vofa_rx_index; copy_index++)
        {
            g_vofa_packet[copy_index] = g_vofa_rx_buffer[copy_index];
        }

        g_vofa_packet_ready = 1U;
        g_vofa_rx_index = 0U;
        g_vofa_rx_buffer[0] = '\0';
    }

    VofaTuning_StartReceive();
}

void VofaTuning_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart2)
    {
        return;
    }

    g_vofa_tx_busy = 0U;
}

void VofaTuning_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart2)
    {
        return;
    }

    __HAL_UART_CLEAR_PEFLAG(&huart2);
    __HAL_UART_CLEAR_FEFLAG(&huart2);
    __HAL_UART_CLEAR_NEFLAG(&huart2);
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    g_vofa_tx_busy = 0U;
    VofaTuning_StartReceive();
}
