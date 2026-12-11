/*
 * pwm4ch.c - Waveshare Modbus RTU PWM 4CH Driver
 *
 * Dependencies:
 *   - pwm4ch.h, modbus_crc.h (ModbusCRC_Calc), STM32 HAL UART/GPIO
 *
 * Quick Usage Reference (each function with an example):
 *
 * 1. Initialize RS485 bus & device (must be called before any read/write):
 *    PWM4CH_BusInit(&pwm_bus, &huart1, RS485_DE_RE_GPIO_Port, RS485_DE_RE_Pin, GPIO_PIN_SET, 300);
 *    PWM4CH_BusSetTimeout(&pwm_bus, 300);            // Optional: change bus timeout (ms)
 *    PWM4CH_Init(&pwm_dev, 1);                       // Connect using current Slave ID (default 1)
 *
 * 2. Write / Read single channel (ch = 1..4):
 *    PWM4CH_WriteFrequency(&pwm_dev, &pwm_bus, 1, 250.0f);       // Set CH1 freq = 250 Hz
 *    PWM4CH_ReadFrequency(&pwm_dev, &pwm_bus, 1);                // Result in pwm_dev.channel[0].frequency_hz
 *    PWM4CH_WriteDuty(&pwm_dev, &pwm_bus, 1, 50.0f);             // Set CH1 duty = 50%
 *    PWM4CH_ReadDuty(&pwm_dev, &pwm_bus, 1);                     // Result in pwm_dev.channel[0].duty_percent
 *    PWM4CH_WriteChannel(&pwm_dev, &pwm_bus, 1, 250.0f, 50.0f);  // Set CH1 freq & duty together
 *    PWM4CH_ReadChannel(&pwm_dev, &pwm_bus, 1);                  // Read CH1 freq & duty
 *
 * 3. Write / Read multiple channels:
 *    PWM4CH_Output vals[4] = {{250.0f, 10.0f}, {250.0f, 20.0f}, {250.0f, 0.0f}, {250.0f, 0.0f}};
 *    PWM4CH_WriteChannels(&pwm_dev, &pwm_bus, 1, 4, vals);       // Write CH1..CH4
 *    PWM4CH_ReadChannels(&pwm_dev, &pwm_bus, 1, 4);              // Read CH1..CH4
 *
 * 4. Change Slave ID (one-time setup, saved in module EEPROM):
 *    // Step 1: Connect ONLY this module on RS485 (disconnect other slaves with same ID).
 *    // Step 2: Init with its CURRENT Slave ID, then write the NEW Slave ID (1..255):
 *    PWM4CH_Init(&pwm_dev, 1);                                   // Current ID = 1
 *    PWM4CH_WriteAddress(&pwm_dev, &pwm_bus, 3);                 // Change to new ID = 3
 *    // Step 3: Remove WriteAddress call and update PWM_SLAVE_ID in main.c to 3.
 *
 * 5. Device config & version:
 *    PWM4CH_ReadSerialParam(&pwm_dev, &pwm_bus);                 // Reads parity & baudrate
 *    PWM4CH_WriteSerialParam(&pwm_dev, &pwm_bus, 0, 3);          // Set parity=None (0), baud=38400 (3)
 *      // Parity codes : 0=None, 1=Even, 2=Odd
 *      // Baud codes   : 0=4800, 1=9600, 2=19200, 3=38400, 4=57600, 5=115200
 *    PWM4CH_ReadAddress(&pwm_dev, &pwm_bus);                     // Result in pwm_dev.address
 *    PWM4CH_ReadVersion(&pwm_dev, &pwm_bus);                     // Result in pwm_dev.software_version
 *
 * 6. Utilities:
 *    uint32_t baud = PWM4CH_BaudrateFromCode(1);                 // Returns 9600
 *    const char *err = PWM4CH_StrError(status);                  // Human-readable status string
 */
#include "pwm4ch.h"

#include "modbus_crc.h"

#include <string.h>

#define MB_READ_HOLDING_REGS 0x03u
#define MB_WRITE_ONE_REG     0x06u
#define MB_WRITE_REGS        0x10u

static uint16_t channel_reg(uint8_t channel)
{
    return (uint16_t)((channel - 1u) * 3u);
}

static int channel_range_is_valid(uint8_t start_channel, uint8_t channel_count)
{
    return start_channel >= 1u &&
           channel_count >= 1u &&
           (uint16_t)start_channel + channel_count - 1u <= PWM4CH_CHANNELS;
}

static int frequency_is_valid(float frequency_hz)
{
    return frequency_hz >= 1.0f && frequency_hz <= 200000.0f;
}

static int duty_is_valid(float duty_percent)
{
    return duty_percent >= 0.0f && duty_percent <= 100.0f;
}

uint32_t PWM4CH_BaudrateFromCode(uint8_t code)
{
    switch (code) {
    case 0x00u:
        return 4800u;
    case 0x01u:
        return 9600u;
    case 0x02u:
        return 19200u;
    case 0x03u:
        return 38400u;
    case 0x04u:
        return 57600u;
    case 0x05u:
        return 115200u;
    case 0x06u:
        return 23400u;
    case 0x07u:
        return 25600u;
    default:
        return 0u;
    }
}

static void put_u16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value >> 8);
    data[1] = (uint8_t)value;
}

static uint16_t get_u16(const uint8_t *data)
{
    return (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
}

static uint32_t frequency_to_raw(float frequency_hz)
{
    return (uint32_t)(frequency_hz * 100.0f + 0.5f);
}

static uint16_t duty_to_raw(float duty_percent)
{
    return (uint16_t)(duty_percent * 100.0f + 0.5f);
}

static float raw_to_frequency(uint32_t raw)
{
    return (float)raw / 100.0f;
}

static float raw_to_duty(uint16_t raw)
{
    return (float)raw / 100.0f;
}

static void add_crc(PWM4CH_Device *dev)
{
    uint16_t crc;

    crc = ModbusCRC_Calc(dev->tx, dev->tx_len);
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
        state = state == GPIO_PIN_SET ? GPIO_PIN_RESET : GPIO_PIN_SET;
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

static PWM4CH_Status send_request(PWM4CH_Device *dev, PWM4CH_Bus *bus)
{
    HAL_StatusTypeDef hal_status;
    uint32_t receive_timeout;

    if (dev == NULL || bus == NULL || bus->uart == NULL || dev->tx_len == 0u) {
        return PWM4CH_ERR_ARG;
    }

    dev->rx_len = 0u;
    dev->modbus_exception = 0u;
    clear_uart_rx(bus);

    set_transmit_mode(bus, 1u);
    hal_status = HAL_UART_Transmit(bus->uart, dev->tx, dev->tx_len, bus->timeout_ms);
    set_transmit_mode(bus, 0u);
    if (hal_status != HAL_OK) {
        return PWM4CH_ERR_IO;
    }

    while (dev->rx_len < PWM4CH_FRAME_MAX) {
        receive_timeout = dev->rx_len == 0u ? bus->timeout_ms : bus->inter_byte_timeout_ms;
        hal_status = HAL_UART_Receive(bus->uart,
                                     &dev->rx[dev->rx_len],
                                     1u,
                                     receive_timeout);
        if (hal_status == HAL_OK) {
            dev->rx_len++;
        } else if (hal_status == HAL_TIMEOUT) {
            break;
        } else {
            return PWM4CH_ERR_IO;
        }
    }

    return dev->rx_len > 0u ? PWM4CH_OK : PWM4CH_ERR_IO;
}

static PWM4CH_Status check_reply(PWM4CH_Device *dev, uint8_t function)
{
    uint16_t received_crc;
    uint16_t calculated_crc;

    if (dev->rx_len < 5u) {
        return PWM4CH_ERR_REPLY;
    }

    received_crc = (uint16_t)(((uint16_t)dev->rx[dev->rx_len - 1u] << 8) |
                              dev->rx[dev->rx_len - 2u]);
    calculated_crc = ModbusCRC_Calc(dev->rx, (uint16_t)(dev->rx_len - 2u));
    if (received_crc != calculated_crc) {
        return PWM4CH_ERR_CRC;
    }
    if (dev->rx[0] != dev->address) {
        return PWM4CH_ERR_REPLY;
    }
    if (dev->rx[1] == (uint8_t)(function | 0x80u)) {
        dev->modbus_exception = dev->rx[2];
        return PWM4CH_ERR_EXCEPTION;
    }
    return dev->rx[1] == function ? PWM4CH_OK : PWM4CH_ERR_REPLY;
}

void PWM4CH_BusInit(PWM4CH_Bus *bus,
                    UART_HandleTypeDef *uart,
                    GPIO_TypeDef *de_port,
                    uint16_t de_pin,
                    GPIO_PinState tx_enable_state,
                    uint32_t timeout_ms)
{
    if (bus == NULL) {
        return;
    }

    memset(bus, 0, sizeof(*bus));
    bus->uart = uart;
    bus->de_port = de_port;
    bus->de_pin = de_pin;
    bus->tx_enable_state = tx_enable_state;
    bus->timeout_ms = timeout_ms == 0u ? 300u : timeout_ms;
    bus->inter_byte_timeout_ms = 20u;
    set_transmit_mode(bus, 0u);
}

void PWM4CH_BusSetTimeout(PWM4CH_Bus *bus, uint32_t timeout_ms)
{
    if (bus != NULL && timeout_ms != 0u) {
        bus->timeout_ms = timeout_ms;
    }
}

void PWM4CH_Init(PWM4CH_Device *dev, uint8_t address)
{
    if (dev == NULL) {
        return;
    }
    memset(dev, 0, sizeof(*dev));
    dev->address = address;

    dev->write_frequency = PWM4CH_WriteFrequency;
    dev->read_frequency = PWM4CH_ReadFrequency;
    dev->write_duty = PWM4CH_WriteDuty;
    dev->read_duty = PWM4CH_ReadDuty;
    dev->write_channel = PWM4CH_WriteChannel;
    dev->read_channel = PWM4CH_ReadChannel;
    dev->write_channels = PWM4CH_WriteChannels;
    dev->read_channels = PWM4CH_ReadChannels;
    dev->read_serial_param = PWM4CH_ReadSerialParam;
    dev->write_serial_param = PWM4CH_WriteSerialParam;
    dev->read_address = PWM4CH_ReadAddress;
    dev->write_address = PWM4CH_WriteAddress;
    dev->read_version = PWM4CH_ReadVersion;
}

PWM4CH_Status PWM4CH_WriteFrequency(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                    uint8_t channel, float frequency_hz)
{
    PWM4CH_Status status;
    uint16_t reg;
    uint32_t raw;

    if (dev == NULL || !channel_range_is_valid(channel, 1u)) {
        return PWM4CH_ERR_ARG;
    }
    if (!frequency_is_valid(frequency_hz)) {
        return PWM4CH_ERR_RANGE;
    }

    reg = channel_reg(channel);
    raw = frequency_to_raw(frequency_hz);

    /* Request: address, 0x10, frequency register, count 2, 4 data bytes, CRC16. */
    dev->tx[0] = dev->address;
    dev->tx[1] = MB_WRITE_REGS;
    put_u16(&dev->tx[2], reg);
    put_u16(&dev->tx[4], 2u);
    dev->tx[6] = 4u;
    put_u16(&dev->tx[7], (uint16_t)(raw >> 16));
    put_u16(&dev->tx[9], (uint16_t)raw);
    dev->tx_len = 11u;
    add_crc(dev);

    status = send_request(dev, bus);
    if (status != PWM4CH_OK) {
        return status;
    }
    status = check_reply(dev, MB_WRITE_REGS);
    if (status != PWM4CH_OK) {
        return status;
    }
    if (dev->rx_len != 8u ||
        get_u16(&dev->rx[2]) != reg ||
        get_u16(&dev->rx[4]) != 2u) {
        return PWM4CH_ERR_REPLY;
    }

    dev->channel[channel - 1u].frequency_hz = raw_to_frequency(raw);
    return PWM4CH_OK;
}

PWM4CH_Status PWM4CH_ReadFrequency(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                   uint8_t channel)
{
    PWM4CH_Status status;
    uint16_t reg;
    uint32_t raw;

    if (dev == NULL || !channel_range_is_valid(channel, 1u)) {
        return PWM4CH_ERR_ARG;
    }

    reg = channel_reg(channel);

    /* Request: address, 0x03, frequency register, register count 2, CRC16. */
    dev->tx[0] = dev->address;
    dev->tx[1] = MB_READ_HOLDING_REGS;
    put_u16(&dev->tx[2], reg);
    put_u16(&dev->tx[4], 2u);
    dev->tx_len = 6u;
    add_crc(dev);

    status = send_request(dev, bus);
    if (status != PWM4CH_OK) {
        return status;
    }
    status = check_reply(dev, MB_READ_HOLDING_REGS);
    if (status != PWM4CH_OK) {
        return status;
    }
    if (dev->rx_len != 9u || dev->rx[2] != 4u) {
        return PWM4CH_ERR_REPLY;
    }

    raw = ((uint32_t)get_u16(&dev->rx[3]) << 16) | get_u16(&dev->rx[5]);
    dev->channel[channel - 1u].frequency_hz = raw_to_frequency(raw);
    return PWM4CH_OK;
}

PWM4CH_Status PWM4CH_WriteDuty(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                               uint8_t channel, float duty_percent)
{
    PWM4CH_Status status;
    uint16_t reg;
    uint16_t raw;

    if (dev == NULL || !channel_range_is_valid(channel, 1u)) {
        return PWM4CH_ERR_ARG;
    }
    if (!duty_is_valid(duty_percent)) {
        return PWM4CH_ERR_RANGE;
    }

    reg = (uint16_t)(channel_reg(channel) + 2u);
    raw = duty_to_raw(duty_percent);

    /* Request: address, 0x06, duty register, duty value, CRC16. */
    dev->tx[0] = dev->address;
    dev->tx[1] = MB_WRITE_ONE_REG;
    put_u16(&dev->tx[2], reg);
    put_u16(&dev->tx[4], raw);
    dev->tx_len = 6u;
    add_crc(dev);

    status = send_request(dev, bus);
    if (status != PWM4CH_OK) {
        return status;
    }
    status = check_reply(dev, MB_WRITE_ONE_REG);
    if (status != PWM4CH_OK) {
        return status;
    }
    if (dev->rx_len != 8u ||
        get_u16(&dev->rx[2]) != reg ||
        get_u16(&dev->rx[4]) != raw) {
        return PWM4CH_ERR_REPLY;
    }

    dev->channel[channel - 1u].duty_percent = raw_to_duty(raw);
    return PWM4CH_OK;
}

PWM4CH_Status PWM4CH_ReadDuty(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                              uint8_t channel)
{
    PWM4CH_Status status;
    uint16_t reg;
    uint16_t raw;

    if (dev == NULL || !channel_range_is_valid(channel, 1u)) {
        return PWM4CH_ERR_ARG;
    }

    reg = (uint16_t)(channel_reg(channel) + 2u);

    /* Request: address, 0x03, duty register, register count 1, CRC16. */
    dev->tx[0] = dev->address;
    dev->tx[1] = MB_READ_HOLDING_REGS;
    put_u16(&dev->tx[2], reg);
    put_u16(&dev->tx[4], 1u);
    dev->tx_len = 6u;
    add_crc(dev);

    status = send_request(dev, bus);
    if (status != PWM4CH_OK) {
        return status;
    }
    status = check_reply(dev, MB_READ_HOLDING_REGS);
    if (status != PWM4CH_OK) {
        return status;
    }
    if (dev->rx_len != 7u || dev->rx[2] != 2u) {
        return PWM4CH_ERR_REPLY;
    }

    raw = get_u16(&dev->rx[3]);
    dev->channel[channel - 1u].duty_percent = raw_to_duty(raw);
    return PWM4CH_OK;
}

PWM4CH_Status PWM4CH_WriteChannel(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                  uint8_t channel,
                                  float frequency_hz,
                                  float duty_percent)
{
    PWM4CH_Status status;
    uint16_t reg;
    uint32_t frequency_raw;
    uint16_t duty_raw;

    if (dev == NULL || !channel_range_is_valid(channel, 1u)) {
        return PWM4CH_ERR_ARG;
    }
    if (!frequency_is_valid(frequency_hz) || !duty_is_valid(duty_percent)) {
        return PWM4CH_ERR_RANGE;
    }

    reg = channel_reg(channel);
    frequency_raw = frequency_to_raw(frequency_hz);
    duty_raw = duty_to_raw(duty_percent);

    /* Request: address, 0x10, channel register, count 3, 6 data bytes, CRC16. */
    dev->tx[0] = dev->address;
    dev->tx[1] = MB_WRITE_REGS;
    put_u16(&dev->tx[2], reg);
    put_u16(&dev->tx[4], 3u);
    dev->tx[6] = 6u;
    put_u16(&dev->tx[7], (uint16_t)(frequency_raw >> 16));
    put_u16(&dev->tx[9], (uint16_t)frequency_raw);
    put_u16(&dev->tx[11], duty_raw);
    dev->tx_len = 13u;
    add_crc(dev);

    status = send_request(dev, bus);
    if (status != PWM4CH_OK) {
        return status;
    }
    status = check_reply(dev, MB_WRITE_REGS);
    if (status != PWM4CH_OK) {
        return status;
    }
    if (dev->rx_len != 8u ||
        get_u16(&dev->rx[2]) != reg ||
        get_u16(&dev->rx[4]) != 3u) {
        return PWM4CH_ERR_REPLY;
    }

    dev->channel[channel - 1u].frequency_hz = raw_to_frequency(frequency_raw);
    dev->channel[channel - 1u].duty_percent = raw_to_duty(duty_raw);
    return PWM4CH_OK;
}

PWM4CH_Status PWM4CH_ReadChannel(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                 uint8_t channel)
{
    PWM4CH_Status status;
    uint16_t reg;
    uint32_t frequency_raw;
    uint16_t duty_raw;

    if (dev == NULL || !channel_range_is_valid(channel, 1u)) {
        return PWM4CH_ERR_ARG;
    }

    reg = channel_reg(channel);

    /* Request: address, 0x03, channel register, register count 3, CRC16. */
    dev->tx[0] = dev->address;
    dev->tx[1] = MB_READ_HOLDING_REGS;
    put_u16(&dev->tx[2], reg);
    put_u16(&dev->tx[4], 3u);
    dev->tx_len = 6u;
    add_crc(dev);

    status = send_request(dev, bus);
    if (status != PWM4CH_OK) {
        return status;
    }
    status = check_reply(dev, MB_READ_HOLDING_REGS);
    if (status != PWM4CH_OK) {
        return status;
    }
    if (dev->rx_len != 11u || dev->rx[2] != 6u) {
        return PWM4CH_ERR_REPLY;
    }

    frequency_raw = ((uint32_t)get_u16(&dev->rx[3]) << 16) | get_u16(&dev->rx[5]);
    duty_raw = get_u16(&dev->rx[7]);
    dev->channel[channel - 1u].frequency_hz = raw_to_frequency(frequency_raw);
    dev->channel[channel - 1u].duty_percent = raw_to_duty(duty_raw);
    return PWM4CH_OK;
}

PWM4CH_Status PWM4CH_WriteChannels(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                   uint8_t start_channel,
                                   uint8_t channel_count,
                                   const PWM4CH_Output *values)
{
    PWM4CH_Status status;
    uint16_t register_count;
    uint32_t frequency_raw;
    uint16_t duty_raw;
    uint8_t i;

    if (dev == NULL || values == NULL ||
        !channel_range_is_valid(start_channel, channel_count)) {
        return PWM4CH_ERR_ARG;
    }
    for (i = 0u; i < channel_count; ++i) {
        if (!frequency_is_valid(values[i].frequency_hz) ||
            !duty_is_valid(values[i].duty_percent)) {
            return PWM4CH_ERR_RANGE;
        }
    }

    register_count = (uint16_t)(channel_count * 3u);

    /* Request: address, 0x10, start register, 3 registers per channel, data, CRC16. */
    dev->tx[0] = dev->address;
    dev->tx[1] = MB_WRITE_REGS;
    put_u16(&dev->tx[2], channel_reg(start_channel));
    put_u16(&dev->tx[4], register_count);
    dev->tx[6] = (uint8_t)(register_count * 2u);
    dev->tx_len = 7u;

    for (i = 0u; i < channel_count; ++i) {
        frequency_raw = frequency_to_raw(values[i].frequency_hz);
        duty_raw = duty_to_raw(values[i].duty_percent);
        put_u16(&dev->tx[dev->tx_len], (uint16_t)(frequency_raw >> 16));
        put_u16(&dev->tx[dev->tx_len + 2u], (uint16_t)frequency_raw);
        put_u16(&dev->tx[dev->tx_len + 4u], duty_raw);
        dev->tx_len = (uint16_t)(dev->tx_len + 6u);
    }
    add_crc(dev);

    status = send_request(dev, bus);
    if (status != PWM4CH_OK) {
        return status;
    }
    status = check_reply(dev, MB_WRITE_REGS);
    if (status != PWM4CH_OK) {
        return status;
    }
    if (dev->rx_len != 8u ||
        get_u16(&dev->rx[2]) != channel_reg(start_channel) ||
        get_u16(&dev->rx[4]) != register_count) {
        return PWM4CH_ERR_REPLY;
    }

    for (i = 0u; i < channel_count; ++i) {
        dev->channel[start_channel - 1u + i] = values[i];
    }
    return PWM4CH_OK;
}

PWM4CH_Status PWM4CH_ReadChannels(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                  uint8_t start_channel,
                                  uint8_t channel_count)
{
    PWM4CH_Status status;
    uint8_t i;

    if (dev == NULL || !channel_range_is_valid(start_channel, channel_count)) {
        return PWM4CH_ERR_ARG;
    }
    /* Reuse the explicit 0x03 read-channel command for each requested channel. */
    for (i = 0u; i < channel_count; ++i) {
        status = PWM4CH_ReadChannel(dev, bus, (uint8_t)(start_channel + i));
        if (status != PWM4CH_OK) {
            return status;
        }
    }
    return PWM4CH_OK;
}

PWM4CH_Status PWM4CH_ReadSerialParam(PWM4CH_Device *dev, PWM4CH_Bus *bus)
{
    PWM4CH_Status status;
    uint16_t value;

    if (dev == NULL) {
        return PWM4CH_ERR_ARG;
    }

    /* Request: address, 0x03, 0x2000, register count 1, CRC16. */
    dev->tx[0] = dev->address;
    dev->tx[1] = MB_READ_HOLDING_REGS;
    put_u16(&dev->tx[2], PWM4CH_REG_SERIAL_PARAM);
    put_u16(&dev->tx[4], 1u);
    dev->tx_len = 6u;
    add_crc(dev);

    status = send_request(dev, bus);
    if (status != PWM4CH_OK) {
        return status;
    }
    status = check_reply(dev, MB_READ_HOLDING_REGS);
    if (status != PWM4CH_OK) {
        return status;
    }
    if (dev->rx_len != 7u || dev->rx[2] != 2u) {
        return PWM4CH_ERR_REPLY;
    }

    value = get_u16(&dev->rx[3]);
    dev->serial_param = value;
    dev->parity = (uint8_t)(value >> 8);
    dev->baudrate_code = (uint8_t)value;
    dev->baudrate = PWM4CH_BaudrateFromCode(dev->baudrate_code);
    return PWM4CH_OK;
}

PWM4CH_Status PWM4CH_WriteSerialParam(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                      uint8_t parity,
                                      uint8_t baudrate_code)
{
    PWM4CH_Status status;
    uint16_t value;

    if (dev == NULL) {
        return PWM4CH_ERR_ARG;
    }
    if (parity > 2u || baudrate_code > 7u) {
        return PWM4CH_ERR_RANGE;
    }

    value = (uint16_t)(((uint16_t)parity << 8) | baudrate_code);

    /* Request: address, 0x06, 0x2000, serial parameter value, CRC16. */
    dev->tx[0] = dev->address;
    dev->tx[1] = MB_WRITE_ONE_REG;
    put_u16(&dev->tx[2], PWM4CH_REG_SERIAL_PARAM);
    put_u16(&dev->tx[4], value);
    dev->tx_len = 6u;
    add_crc(dev);

    status = send_request(dev, bus);
    if (status != PWM4CH_OK) {
        return status;
    }
    status = check_reply(dev, MB_WRITE_ONE_REG);
    if (status != PWM4CH_OK) {
        return status;
    }
    if (dev->rx_len != 8u ||
        get_u16(&dev->rx[2]) != PWM4CH_REG_SERIAL_PARAM ||
        get_u16(&dev->rx[4]) != value) {
        return PWM4CH_ERR_REPLY;
    }

    dev->serial_param = value;
    dev->parity = parity;
    dev->baudrate_code = baudrate_code;
    dev->baudrate = PWM4CH_BaudrateFromCode(baudrate_code);
    return PWM4CH_OK;
}

PWM4CH_Status PWM4CH_ReadAddress(PWM4CH_Device *dev, PWM4CH_Bus *bus)
{
    PWM4CH_Status status;
    uint16_t value;

    if (dev == NULL) {
        return PWM4CH_ERR_ARG;
    }

    /* Request: address, 0x03, 0x4000, register count 1, CRC16. */
    dev->tx[0] = dev->address;
    dev->tx[1] = MB_READ_HOLDING_REGS;
    put_u16(&dev->tx[2], PWM4CH_REG_DEVICE_ADDR);
    put_u16(&dev->tx[4], 1u);
    dev->tx_len = 6u;
    add_crc(dev);

    status = send_request(dev, bus);
    if (status != PWM4CH_OK) {
        return status;
    }
    status = check_reply(dev, MB_READ_HOLDING_REGS);
    if (status != PWM4CH_OK) {
        return status;
    }
    if (dev->rx_len != 7u || dev->rx[2] != 2u) {
        return PWM4CH_ERR_REPLY;
    }

    value = get_u16(&dev->rx[3]);
    if (value == 0u || value > 255u) {
        return PWM4CH_ERR_REPLY;
    }
    dev->address = (uint8_t)value;
    return PWM4CH_OK;
}

PWM4CH_Status PWM4CH_WriteAddress(PWM4CH_Device *dev, PWM4CH_Bus *bus,
                                  uint8_t new_address)
{
    PWM4CH_Status status;

    if (dev == NULL) {
        return PWM4CH_ERR_ARG;
    }
    if (new_address == 0u) {
        return PWM4CH_ERR_RANGE;
    }

    /* Request: address, 0x06, 0x4000, new device address, CRC16. */
    dev->tx[0] = dev->address;
    dev->tx[1] = MB_WRITE_ONE_REG;
    put_u16(&dev->tx[2], PWM4CH_REG_DEVICE_ADDR);
    put_u16(&dev->tx[4], new_address);
    dev->tx_len = 6u;
    add_crc(dev);

    status = send_request(dev, bus);
    if (status != PWM4CH_OK) {
        return status;
    }
    status = check_reply(dev, MB_WRITE_ONE_REG);
    if (status != PWM4CH_OK) {
        return status;
    }
    if (dev->rx_len != 8u ||
        get_u16(&dev->rx[2]) != PWM4CH_REG_DEVICE_ADDR ||
        get_u16(&dev->rx[4]) != new_address) {
        return PWM4CH_ERR_REPLY;
    }

    dev->address = new_address;
    return PWM4CH_OK;
}

PWM4CH_Status PWM4CH_ReadVersion(PWM4CH_Device *dev, PWM4CH_Bus *bus)
{
    PWM4CH_Status status;
    uint16_t value;

    if (dev == NULL) {
        return PWM4CH_ERR_ARG;
    }

    /* Request: address, 0x03, 0x8000, register count 1, CRC16. */
    dev->tx[0] = dev->address;
    dev->tx[1] = MB_READ_HOLDING_REGS;
    put_u16(&dev->tx[2], PWM4CH_REG_VERSION);
    put_u16(&dev->tx[4], 1u);
    dev->tx_len = 6u;
    add_crc(dev);

    status = send_request(dev, bus);
    if (status != PWM4CH_OK) {
        return status;
    }
    status = check_reply(dev, MB_READ_HOLDING_REGS);
    if (status != PWM4CH_OK) {
        return status;
    }
    if (dev->rx_len != 7u || dev->rx[2] != 2u) {
        return PWM4CH_ERR_REPLY;
    }

    value = get_u16(&dev->rx[3]);
    dev->software_version = value;
    return PWM4CH_OK;
}

const char *PWM4CH_StrError(PWM4CH_Status status)
{
    switch (status) {
    case PWM4CH_OK:
        return "ok";
    case PWM4CH_ERR_ARG:
        return "invalid argument";
    case PWM4CH_ERR_RANGE:
        return "value out of range";
    case PWM4CH_ERR_IO:
        return "serial io failed";
    case PWM4CH_ERR_CRC:
        return "crc error";
    case PWM4CH_ERR_REPLY:
        return "bad reply";
    case PWM4CH_ERR_EXCEPTION:
        return "modbus exception";
    default:
        return "unknown error";
    }
}
