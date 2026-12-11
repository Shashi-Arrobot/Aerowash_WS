#ifndef RELAY8CH_H
#define RELAY8CH_H

#include "pwm4ch.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RELAY8CH_CHANNELS       8u
#define RELAY8CH_FRAME_MAX      32u

#define RELAY8CH_COIL_ALL       0x00FFu
#define RELAY8CH_REG_MODE_BASE  0x1000u
#define RELAY8CH_REG_BAUDRATE   0x2000u
#define RELAY8CH_REG_ADDR       0x4000u
#define RELAY8CH_REG_VERSION    0x8000u

typedef enum {
    RELAY8CH_OK = 0,
    RELAY8CH_ERR_ARG = -1,
    RELAY8CH_ERR_RANGE = -2,
    RELAY8CH_ERR_IO = -3,
    RELAY8CH_ERR_CRC = -4,
    RELAY8CH_ERR_REPLY = -5,
    RELAY8CH_ERR_EXCEPTION = -6
} RELAY8CH_Status;

typedef enum {
    RELAY8CH_MODE_NORMAL = 0x0000u,
    RELAY8CH_MODE_LINKAGE = 0x0001u,
    RELAY8CH_MODE_TOGGLE = 0x0002u,
    RELAY8CH_MODE_EDGE = 0x0003u
} RELAY8CH_Mode;

typedef struct {
    uint8_t address;
    uint8_t relay_state;     /* Bitmask: bit 0 = CH1 .. bit 7 = CH8 */
    uint8_t input_state;     /* Bitmask: bit 0 = DI1 .. bit 7 = DI8 */
    uint16_t software_version;

    uint8_t tx[RELAY8CH_FRAME_MAX];
    uint16_t tx_len;
    uint8_t rx[RELAY8CH_FRAME_MAX];
    uint16_t rx_len;
    uint8_t modbus_exception;
} RELAY8CH_Device;

void RELAY8CH_Init(RELAY8CH_Device *dev, uint8_t address);

RELAY8CH_Status RELAY8CH_WriteChannel(RELAY8CH_Device *dev, PWM4CH_Bus *bus,
                                      uint8_t channel, uint8_t on);
RELAY8CH_Status RELAY8CH_WriteAll(RELAY8CH_Device *dev, PWM4CH_Bus *bus,
                                  uint8_t on);
RELAY8CH_Status RELAY8CH_ReadChannels(RELAY8CH_Device *dev, PWM4CH_Bus *bus,
                                      uint8_t *state_mask);
RELAY8CH_Status RELAY8CH_ReadInputs(RELAY8CH_Device *dev, PWM4CH_Bus *bus,
                                    uint8_t *input_mask);
RELAY8CH_Status RELAY8CH_SetMode(RELAY8CH_Device *dev, PWM4CH_Bus *bus,
                                 uint8_t channel, RELAY8CH_Mode mode);
RELAY8CH_Status RELAY8CH_WriteAddress(RELAY8CH_Device *dev, PWM4CH_Bus *bus,
                                      uint8_t tx_address, uint8_t new_address);
RELAY8CH_Status RELAY8CH_ReadVersion(RELAY8CH_Device *dev, PWM4CH_Bus *bus);

#ifdef __cplusplus
}
#endif

#endif /* RELAY8CH_H */
