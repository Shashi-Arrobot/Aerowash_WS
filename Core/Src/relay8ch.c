/*
 * relay8ch.c - Waveshare Modbus RTU 8-CH Relay (D) Driver
 *
 * Dependencies:
 *   - relay8ch.h, pwm4ch.h (for PWM4CH_Bus / PWM4CH_BusInit), modbus_crc.h (ModbusCRC_Calc)
 *   - Must call PWM4CH_BusInit(&pwm_bus, ...) and RELAY8CH_Init(&relay_dev, ...) first.
 *
 * Quick Usage Reference (each function with an example):
 *
 * 1. Initialize device (shares PWM4CH_Bus on RS485):
 *    RELAY8CH_Init(&relay_dev, 2);                               // Connect using Slave ID = 2
 *
 * 2. Control relays (ch = 1..8, state: 1=ON, 0=OFF):
 *    RELAY8CH_WriteChannel(&relay_dev, &pwm_bus, 1, 1);          // Turn Relay CH1 ON
 *    RELAY8CH_WriteChannel(&relay_dev, &pwm_bus, 1, 0);          // Turn Relay CH1 OFF
 *    RELAY8CH_WriteAll(&relay_dev, &pwm_bus, 1);                 // Turn all 8 relays ON (0=all OFF)
 *
 * 3. Read relay states & digital inputs (8-bit masks: bit 0 = CH1/DI1 .. bit 7 = CH8/DI8):
 *    uint8_t relay_mask = 0, di_mask = 0;
 *    RELAY8CH_ReadChannels(&relay_dev, &pwm_bus, &relay_mask);   // Read current relay states
 *    RELAY8CH_ReadInputs(&relay_dev, &pwm_bus, &di_mask);        // Read Digital Inputs DI1..DI8
 *
 * 4. Set channel control mode (Normal / Linkage / Toggle / Edge):
 *    RELAY8CH_SetMode(&relay_dev, &pwm_bus, 1, RELAY8CH_MODE_NORMAL);
 *
 * 5. Change Slave ID (one-time setup, saved in module EEPROM):
 *    // Step 1: Connect ONLY this module on RS485 (disconnect PWM module so IDs don't collide).
 *    // Step 2: Init with current ID (default 1), then write new ID (0x00=broadcast or pass 1):
 *    RELAY8CH_Init(&relay_dev, 1);                               // Current ID = 1
 *    RELAY8CH_WriteAddress(&relay_dev, &pwm_bus, 0x00, 2);       // Change to new ID = 2
 *    // Step 3: Remove WriteAddress call, set RELAY_SLAVE_ID = 2 in main.c, reconnect PWM.
 *
 * 6. Read firmware version:
 *    RELAY8CH_ReadVersion(&relay_dev, &pwm_bus);                 // Result in relay_dev.software_version
 */
#include "relay8ch.h"
#include "modbus_crc.h"

#include <string.h>

#define MB_READ_COILS           0x01u
#define MB_READ_DISCRETE_INPUTS 0x02u
#define MB_READ_HOLDING_REGS    0x03u
#define MB_WRITE_SINGLE_COIL    0x05u
#define MB_WRITE_SINGLE_REG     0x06u

static void put_u16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value >> 8);
    data[1] = (uint8_t)value;
}

static uint16_t get_u16(const uint8_t *data)
{
    return (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
}

static void add_crc(RELAY8CH_Device *dev)
{
    uint16_t crc = ModbusCRC_Calc(dev->tx, dev->tx_len);
    dev->tx[dev->tx_len] = (uint8_t)crc;
    dev->tx[dev->tx_len + 1u] = (uint8_t)(crc >> 8);
    dev->tx_len = (uint16_t)(dev->tx_len + 2u);
}

static void set_transmit_mode(PWM4CH_Bus *bus, uint8_t transmit)
{
    GPIO_PinState state;

    if (bus->de_port == NULL) {
        return;
    }

    state = bus->tx_enable_state;
    if (transmit == 0u) {
        state = (state == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET;
    }
    HAL_GPIO_WritePin(bus->de_port, bus->de_pin, state);
}

static void clear_uart_rx(PWM4CH_Bus *bus)
{
    volatile uint32_t dummy;

    __HAL_UART_CLEAR_OREFLAG(bus->uart);
    while (__HAL_UART_GET_FLAG(bus->uart, UART_FLAG_RXNE) != RESET) {
        dummy = bus->uart->Instance->DR;
        (void)dummy;
    }
}

static RELAY8CH_Status send_and_receive(RELAY8CH_Device *dev, PWM4CH_Bus *bus,
                                        uint8_t expected_addr, uint8_t expected_func,
                                        uint16_t min_reply_len)
{
    HAL_StatusTypeDef hal_status;
    uint32_t receive_timeout;
    uint16_t calc_crc;
    uint16_t rx_crc;

    if (dev == NULL || bus == NULL || bus->uart == NULL || dev->tx_len == 0u) {
        return RELAY8CH_ERR_ARG;
    }

    dev->rx_len = 0u;
    dev->modbus_exception = 0u;
    clear_uart_rx(bus);

    set_transmit_mode(bus, 1u);
    hal_status = HAL_UART_Transmit(bus->uart, dev->tx, dev->tx_len, bus->timeout_ms);
    set_transmit_mode(bus, 0u);
    if (hal_status != HAL_OK) {
        return RELAY8CH_ERR_IO;
    }

    while (dev->rx_len < RELAY8CH_FRAME_MAX) {
        receive_timeout = (dev->rx_len == 0u) ? bus->timeout_ms : bus->inter_byte_timeout_ms;
        hal_status = HAL_UART_Receive(bus->uart,
                                      &dev->rx[dev->rx_len],
                                      1u,
                                      receive_timeout);
        if (hal_status == HAL_OK) {
            dev->rx_len++;
        } else if (hal_status == HAL_TIMEOUT) {
            break;
        } else {
            return RELAY8CH_ERR_IO;
        }
    }

    if (dev->rx_len == 0u) {
        return RELAY8CH_ERR_IO;
    }

    if (dev->rx_len < 5u) {
        return RELAY8CH_ERR_REPLY;
    }

    calc_crc = ModbusCRC_Calc(dev->rx, (uint16_t)(dev->rx_len - 2u));
    rx_crc = (uint16_t)(((uint16_t)dev->rx[dev->rx_len - 1u] << 8) | dev->rx[dev->rx_len - 2u]);
    if (calc_crc != rx_crc) {
        return RELAY8CH_ERR_CRC;
    }

    if (expected_addr != 0u && dev->rx[0] != expected_addr) {
        return RELAY8CH_ERR_REPLY;
    }

    if (dev->rx[1] == (uint8_t)(expected_func | 0x80u)) {
        dev->modbus_exception = dev->rx[2];
        return RELAY8CH_ERR_EXCEPTION;
    }

    if (dev->rx[1] != expected_func || dev->rx_len < min_reply_len) {
        return RELAY8CH_ERR_REPLY;
    }

    return RELAY8CH_OK;
}

void RELAY8CH_Init(RELAY8CH_Device *dev, uint8_t address)
{
    if (dev == NULL) {
        return;
    }

    memset(dev, 0, sizeof(*dev));
    dev->address = address;
}

RELAY8CH_Status RELAY8CH_WriteChannel(RELAY8CH_Device *dev, PWM4CH_Bus *bus,
                                      uint8_t channel, uint8_t on)
{
    uint16_t coil_addr;
    uint16_t coil_val;
    RELAY8CH_Status status;

    if (dev == NULL || bus == NULL) {
        return RELAY8CH_ERR_ARG;
    }
    if (channel < 1u || channel > RELAY8CH_CHANNELS) {
        return RELAY8CH_ERR_RANGE;
    }

    coil_addr = (uint16_t)(channel - 1u);
    coil_val = on ? 0xFF00u : 0x0000u;

    dev->tx[0] = dev->address;
    dev->tx[1] = MB_WRITE_SINGLE_COIL;
    put_u16(&dev->tx[2], coil_addr);
    put_u16(&dev->tx[4], coil_val);
    dev->tx_len = 6u;
    add_crc(dev);

    status = send_and_receive(dev, bus, dev->address, MB_WRITE_SINGLE_COIL, 8u);
    if (status != RELAY8CH_OK) {
        return status;
    }

    if (get_u16(&dev->rx[2]) != coil_addr || get_u16(&dev->rx[4]) != coil_val) {
        return RELAY8CH_ERR_REPLY;
    }

    if (on) {
        dev->relay_state |= (uint8_t)(1u << (channel - 1u));
    } else {
        dev->relay_state &= (uint8_t)~(1u << (channel - 1u));
    }

    return RELAY8CH_OK;
}

RELAY8CH_Status RELAY8CH_WriteAll(RELAY8CH_Device *dev, PWM4CH_Bus *bus, uint8_t on)
{
    uint16_t coil_val = on ? 0xFF00u : 0x0000u;
    RELAY8CH_Status status;

    if (dev == NULL || bus == NULL) {
        return RELAY8CH_ERR_ARG;
    }

    dev->tx[0] = dev->address;
    dev->tx[1] = MB_WRITE_SINGLE_COIL;
    put_u16(&dev->tx[2], RELAY8CH_COIL_ALL);
    put_u16(&dev->tx[4], coil_val);
    dev->tx_len = 6u;
    add_crc(dev);

    status = send_and_receive(dev, bus, dev->address, MB_WRITE_SINGLE_COIL, 8u);
    if (status != RELAY8CH_OK) {
        return status;
    }

    dev->relay_state = on ? 0xFFu : 0x00u;
    return RELAY8CH_OK;
}

RELAY8CH_Status RELAY8CH_ReadChannels(RELAY8CH_Device *dev, PWM4CH_Bus *bus,
                                      uint8_t *state_mask)
{
    RELAY8CH_Status status;

    if (dev == NULL || bus == NULL) {
        return RELAY8CH_ERR_ARG;
    }

    dev->tx[0] = dev->address;
    dev->tx[1] = MB_READ_COILS;
    put_u16(&dev->tx[2], 0x0000u);
    put_u16(&dev->tx[4], RELAY8CH_CHANNELS);
    dev->tx_len = 6u;
    add_crc(dev);

    status = send_and_receive(dev, bus, dev->address, MB_READ_COILS, 6u);
    if (status != RELAY8CH_OK) {
        return status;
    }

    if (dev->rx[2] < 1u) {
        return RELAY8CH_ERR_REPLY;
    }

    dev->relay_state = dev->rx[3];
    if (state_mask != NULL) {
        *state_mask = dev->relay_state;
    }

    return RELAY8CH_OK;
}

RELAY8CH_Status RELAY8CH_ReadInputs(RELAY8CH_Device *dev, PWM4CH_Bus *bus,
                                    uint8_t *input_mask)
{
    RELAY8CH_Status status;

    if (dev == NULL || bus == NULL) {
        return RELAY8CH_ERR_ARG;
    }

    dev->tx[0] = dev->address;
    dev->tx[1] = MB_READ_DISCRETE_INPUTS;
    put_u16(&dev->tx[2], 0x0000u);
    put_u16(&dev->tx[4], RELAY8CH_CHANNELS);
    dev->tx_len = 6u;
    add_crc(dev);

    status = send_and_receive(dev, bus, dev->address, MB_READ_DISCRETE_INPUTS, 6u);
    if (status != RELAY8CH_OK) {
        return status;
    }

    if (dev->rx[2] < 1u) {
        return RELAY8CH_ERR_REPLY;
    }

    dev->input_state = dev->rx[3];
    if (input_mask != NULL) {
        *input_mask = dev->input_state;
    }

    return RELAY8CH_OK;
}

RELAY8CH_Status RELAY8CH_SetMode(RELAY8CH_Device *dev, PWM4CH_Bus *bus,
                                 uint8_t channel, RELAY8CH_Mode mode)
{
    uint16_t reg_addr;

    if (dev == NULL || bus == NULL) {
        return RELAY8CH_ERR_ARG;
    }
    if (channel < 1u || channel > RELAY8CH_CHANNELS) {
        return RELAY8CH_ERR_RANGE;
    }

    reg_addr = (uint16_t)(RELAY8CH_REG_MODE_BASE + (channel - 1u));
    dev->tx[0] = dev->address;
    dev->tx[1] = MB_WRITE_SINGLE_REG;
    put_u16(&dev->tx[2], reg_addr);
    put_u16(&dev->tx[4], (uint16_t)mode);
    dev->tx_len = 6u;
    add_crc(dev);

    return send_and_receive(dev, bus, dev->address, MB_WRITE_SINGLE_REG, 8u);
}

RELAY8CH_Status RELAY8CH_WriteAddress(RELAY8CH_Device *dev, PWM4CH_Bus *bus,
                                      uint8_t tx_address, uint8_t new_address)
{
    RELAY8CH_Status status;

    if (dev == NULL || bus == NULL) {
        return RELAY8CH_ERR_ARG;
    }
    if (new_address == 0u) {
        return RELAY8CH_ERR_RANGE;
    }

    dev->tx[0] = tx_address;
    dev->tx[1] = MB_WRITE_SINGLE_REG;
    put_u16(&dev->tx[2], RELAY8CH_REG_ADDR);
    put_u16(&dev->tx[4], (uint16_t)new_address);
    dev->tx_len = 6u;
    add_crc(dev);

    status = send_and_receive(dev, bus, 0u, MB_WRITE_SINGLE_REG, 8u);
    if (status == RELAY8CH_OK) {
        dev->address = new_address;
    }
    return status;
}

RELAY8CH_Status RELAY8CH_ReadVersion(RELAY8CH_Device *dev, PWM4CH_Bus *bus)
{
    RELAY8CH_Status status;

    if (dev == NULL || bus == NULL) {
        return RELAY8CH_ERR_ARG;
    }

    dev->tx[0] = dev->address;
    dev->tx[1] = MB_READ_HOLDING_REGS;
    put_u16(&dev->tx[2], RELAY8CH_REG_VERSION);
    put_u16(&dev->tx[4], 1u);
    dev->tx_len = 6u;
    add_crc(dev);

    status = send_and_receive(dev, bus, dev->address, MB_READ_HOLDING_REGS, 7u);
    if (status != RELAY8CH_OK) {
        return status;
    }

    dev->software_version = get_u16(&dev->rx[3]);
    return RELAY8CH_OK;
}
