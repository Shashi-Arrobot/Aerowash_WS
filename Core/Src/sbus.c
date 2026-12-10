#include "sbus.h"
#include <string.h>

extern UART_HandleTypeDef huart3;

/* UART receive byte */
static uint8_t rx_byte;

/* SBUS frame buffer */
static uint8_t frame[SBUS_FRAME_SIZE];
static uint8_t frame_index = 0;

/* Latest decoded receiver data */
static volatile SBUS_Data_t sbus_data;

/* Timestamp of last valid frame */
static volatile uint32_t last_frame_tick = 0;


/* Check whether the SBUS footer is valid */
static uint8_t valid_end_byte(uint8_t b)
{
    return (b == 0x00U ||
            b == 0x04U ||
            b == 0x14U ||
            b == 0x24U ||
            b == 0x34U);
}


/* Decode one complete SBUS frame */
static void decode_frame(const uint8_t *f)
{
    SBUS_Data_t d = {0};

    if (f[0] != 0x0FU || !valid_end_byte(f[24]))
    {
        return;
    }

    /* Decode 16 channels: 11 bits each */

    d.channel[0]  = ((uint16_t)f[1] |
                    ((uint16_t)f[2] << 8)) & 0x07FFU;

    d.channel[1]  = (((uint16_t)f[2] >> 3) |
                    ((uint16_t)f[3] << 5)) & 0x07FFU;

    d.channel[2]  = (((uint16_t)f[3] >> 6) |
                    ((uint16_t)f[4] << 2) |
                    ((uint16_t)f[5] << 10)) & 0x07FFU;

    d.channel[3]  = (((uint16_t)f[5] >> 1) |
                    ((uint16_t)f[6] << 7)) & 0x07FFU;

    d.channel[4]  = (((uint16_t)f[6] >> 4) |
                    ((uint16_t)f[7] << 4)) & 0x07FFU;

    d.channel[5]  = (((uint16_t)f[7] >> 7) |
                    ((uint16_t)f[8] << 1) |
                    ((uint16_t)f[9] << 9)) & 0x07FFU;

    d.channel[6]  = (((uint16_t)f[9] >> 2) |
                    ((uint16_t)f[10] << 6)) & 0x07FFU;

    d.channel[7]  = (((uint16_t)f[10] >> 5) |
                    ((uint16_t)f[11] << 3)) & 0x07FFU;

    d.channel[8]  = ((uint16_t)f[12] |
                    ((uint16_t)f[13] << 8)) & 0x07FFU;

    d.channel[9]  = (((uint16_t)f[13] >> 3) |
                    ((uint16_t)f[14] << 5)) & 0x07FFU;

    d.channel[10] = (((uint16_t)f[14] >> 6) |
                    ((uint16_t)f[15] << 2) |
                    ((uint16_t)f[16] << 10)) & 0x07FFU;

    d.channel[11] = (((uint16_t)f[16] >> 1) |
                    ((uint16_t)f[17] << 7)) & 0x07FFU;

    d.channel[12] = (((uint16_t)f[17] >> 4) |
                    ((uint16_t)f[18] << 4)) & 0x07FFU;

    d.channel[13] = (((uint16_t)f[18] >> 7) |
                    ((uint16_t)f[19] << 1) |
                    ((uint16_t)f[20] << 9)) & 0x07FFU;

    d.channel[14] = (((uint16_t)f[20] >> 2) |
                    ((uint16_t)f[21] << 6)) & 0x07FFU;

    d.channel[15] = (((uint16_t)f[21] >> 5) |
                    ((uint16_t)f[22] << 3)) & 0x07FFU;

    /* Decode flags */
    d.frame_lost = (f[23] & 0x04U) ? 1U : 0U;
    d.failsafe   = (f[23] & 0x08U) ? 1U : 0U;

    d.valid = 1U;

    /* Update shared data atomically */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    memcpy((void *)&sbus_data, &d, sizeof(d));

    last_frame_tick = HAL_GetTick();

    __set_PRIMASK(primask);
}


/* Initialize SBUS reception */
void SBUS_Init(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    frame_index = 0;
    last_frame_tick = 0;

    memset((void *)&sbus_data, 0, sizeof(sbus_data));

    __set_PRIMASK(primask);

    if (HAL_UART_Receive_IT(&huart3, &rx_byte, 1U) != HAL_OK)
    {
        Error_Handler();
    }
}


/* Process each received byte */
void SBUS_ProcessByte(uint8_t byte)
{
    /* Wait for SBUS start byte */
    if (frame_index == 0U)
    {
        if (byte == 0x0FU)
        {
            frame[frame_index++] = byte;
        }

        return;
    }

    frame[frame_index++] = byte;

    /* Complete 25-byte frame */
    if (frame_index >= SBUS_FRAME_SIZE)
    {
        decode_frame(frame);

        frame_index = 0U;
    }
}


/*
 * Return latest receiver data.
 * The valid flag is cleared when data becomes stale.
 */
uint8_t SBUS_GetData(SBUS_Data_t *out)
{
    if (out == NULL)
    {
        return 0U;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    memcpy(out, (const void *)&sbus_data, sizeof(*out));

    uint32_t last_tick = last_frame_tick;

    __set_PRIMASK(primask);

    uint32_t now = HAL_GetTick();

    if (last_tick == 0U ||
        (uint32_t)(now - last_tick) > SBUS_TIMEOUT_MS)
    {
        out->valid = 0U;
    }

    return 1U;
}


/* UART receive complete callback handler for USART3 */
void SBUS_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        SBUS_ProcessByte(rx_byte);

        if (HAL_UART_Receive_IT(&huart3, &rx_byte, 1U) != HAL_OK)
        {
            frame_index = 0U;
        }
    }
}


/* UART error callback handler for USART3 */
void SBUS_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        __HAL_UART_CLEAR_OREFLAG(&huart3);
        __HAL_UART_CLEAR_FEFLAG(&huart3);
        __HAL_UART_CLEAR_PEFLAG(&huart3);
        HAL_UART_AbortReceive_IT(&huart3);

        frame_index = 0U;
        HAL_UART_Receive_IT(&huart3, &rx_byte, 1U);
    }
}
