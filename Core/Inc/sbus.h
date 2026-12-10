#ifndef SBUS_H
#define SBUS_H

#include "main.h"
#include <stdint.h>

#define SBUS_CHANNEL_COUNT 16U
#define SBUS_FRAME_SIZE    25U
#define SBUS_TIMEOUT_MS    100U

typedef struct
{
    uint16_t channel[SBUS_CHANNEL_COUNT];

    uint8_t frame_lost;
    uint8_t failsafe;
    uint8_t valid;

} SBUS_Data_t;

/* Initialize SBUS reception on USART3 */
void SBUS_Init(void);

/* Process one received byte */
void SBUS_ProcessByte(uint8_t byte);

/*
 * Get the latest receiver data.
 * Returns 1 when out is non-NULL.
 * out->valid becomes 0 if no valid frame has arrived
 * or the receiver has timed out.
 */
uint8_t SBUS_GetData(SBUS_Data_t *out);

/* Forward UART HAL callbacks from main.c */
void SBUS_UART_RxCpltCallback(UART_HandleTypeDef *huart);
void SBUS_UART_ErrorCallback(UART_HandleTypeDef *huart);

#endif
