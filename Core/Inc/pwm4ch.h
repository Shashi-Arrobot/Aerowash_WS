#ifndef PWM4CH_H
#define PWM4CH_H

#include "stm32f4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PWM4CH_CHANNELS 4u
#define PWM4CH_FRAME_MAX 64u

#define PWM4CH_REG_SERIAL_PARAM 0x2000u
#define PWM4CH_REG_DEVICE_ADDR  0x4000u
#define PWM4CH_REG_VERSION      0x8000u

typedef enum {
    PWM4CH_OK = 0,
    PWM4CH_ERR_ARG = -1,
    PWM4CH_ERR_RANGE = -2,
    PWM4CH_ERR_IO = -3,
    PWM4CH_ERR_CRC = -4,
    PWM4CH_ERR_REPLY = -5,
    PWM4CH_ERR_EXCEPTION = -6
} PWM4CH_Status;

typedef struct {
    float frequency_hz;
    float duty_percent;
} PWM4CH_Output;

/*
 * STM32 HAL transport selected by the application.
 * The PWM library does not fix a UART instance or any GPIO pin. The device
 * object receives this bus explicitly on every read/write operation.
 */
typedef struct {
    UART_HandleTypeDef *uart;
    GPIO_TypeDef *de_port;
    uint16_t de_pin;
    GPIO_PinState tx_enable_state;
    uint32_t timeout_ms;
    uint32_t inter_byte_timeout_ms;
} PWM4CH_Bus;

typedef struct PWM4CH_Device PWM4CH_Device;

struct PWM4CH_Device {
    uint8_t address;
    PWM4CH_Output channel[PWM4CH_CHANNELS];

    uint16_t serial_param;
    uint8_t parity;
    uint8_t baudrate_code;
    uint32_t baudrate;
    uint16_t software_version;

    uint8_t tx[PWM4CH_FRAME_MAX];
    uint16_t tx_len;
    uint8_t rx[PWM4CH_FRAME_MAX];
    uint16_t rx_len;
    uint8_t modbus_exception;

    PWM4CH_Status (*write_frequency)(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                     uint8_t channel, float frequency_hz);
    PWM4CH_Status (*read_frequency)(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                    uint8_t channel);
    PWM4CH_Status (*write_duty)(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                uint8_t channel, float duty_percent);
    PWM4CH_Status (*read_duty)(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                               uint8_t channel);
    PWM4CH_Status (*write_channel)(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                   uint8_t channel,
                                   float frequency_hz,
                                   float duty_percent);
    PWM4CH_Status (*read_channel)(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                  uint8_t channel);
    PWM4CH_Status (*write_channels)(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                    uint8_t start_channel,
                                    uint8_t channel_count,
                                    const PWM4CH_Output *values);
    PWM4CH_Status (*read_channels)(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                   uint8_t start_channel,
                                   uint8_t channel_count);
    PWM4CH_Status (*read_serial_param)(PWM4CH_Device *dev, PWM4CH_Bus *bus);
    PWM4CH_Status (*write_serial_param)(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                        uint8_t parity,
                                        uint8_t baudrate_code);
    PWM4CH_Status (*read_address)(PWM4CH_Device *dev, PWM4CH_Bus *bus);
    PWM4CH_Status (*write_address)(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                   uint8_t new_address);
    PWM4CH_Status (*read_version)(PWM4CH_Device *dev, PWM4CH_Bus *bus);
};

/*
 * Configure the transport in application code. Set de_port to NULL when the
 * RS485 transceiver changes direction automatically.
 */
void PWM4CH_BusInit(PWM4CH_Bus *bus,
                    UART_HandleTypeDef *uart,
                    GPIO_TypeDef *de_port,
                    uint16_t de_pin,
                    GPIO_PinState tx_enable_state,
                    uint32_t timeout_ms);
void PWM4CH_BusSetTimeout(PWM4CH_Bus *bus, uint32_t timeout_ms);
void PWM4CH_Init(PWM4CH_Device *dev, uint8_t address);
uint32_t PWM4CH_BaudrateFromCode(uint8_t code);

PWM4CH_Status PWM4CH_WriteFrequency(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                    uint8_t channel, float frequency_hz);
PWM4CH_Status PWM4CH_ReadFrequency(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                   uint8_t channel);
PWM4CH_Status PWM4CH_WriteDuty(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                               uint8_t channel, float duty_percent);
PWM4CH_Status PWM4CH_ReadDuty(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                              uint8_t channel);
PWM4CH_Status PWM4CH_WriteChannel(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                  uint8_t channel,
                                  float frequency_hz,
                                  float duty_percent);
PWM4CH_Status PWM4CH_ReadChannel(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                 uint8_t channel);
PWM4CH_Status PWM4CH_WriteChannels(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                   uint8_t start_channel,
                                   uint8_t channel_count,
                                   const PWM4CH_Output *values);
PWM4CH_Status PWM4CH_ReadChannels(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                  uint8_t start_channel,
                                  uint8_t channel_count);

PWM4CH_Status PWM4CH_ReadSerialParam(PWM4CH_Device *dev, PWM4CH_Bus *bus);
PWM4CH_Status PWM4CH_WriteSerialParam(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                      uint8_t parity,
                                      uint8_t baudrate_code);
PWM4CH_Status PWM4CH_ReadAddress(PWM4CH_Device *dev, PWM4CH_Bus *bus);
PWM4CH_Status PWM4CH_WriteAddress(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                  uint8_t new_address);
PWM4CH_Status PWM4CH_ReadVersion(PWM4CH_Device *dev, PWM4CH_Bus *bus);

const char *PWM4CH_StrError(PWM4CH_Status status);

#ifdef __cplusplus
}
#endif

#endif
