/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : STM32F446RE - AXL SBUS Remote control for Waveshare Modbus RTU PWM 4CH
  *
  * USART1: Modbus RS485, 9600 baud, 8N1
  *         PB6 = USART1_TX
  *         PB7 = USART1_RX
  *
  * USART2: Serial Monitor / GUI, 115200 baud, 8N1
  *         PA2 = USART2_TX
  *         PA3 = USART2_RX
  *
  * USART3: AXL SBUS Receiver, 100000 baud, 9E2 (inverted external hardware)
  *         PC11 = USART3_RX
  *         CH2 (index 1, right vertical):  1000..170  -> PWM CH1 0..100% duty
  *                                         1000..1811 -> PWM CH2 0..100% duty
  *         CH4 (index 3, left horizontal): 1000..1811 -> PWM CH3 0..100% duty
  *                                         1000..170  -> PWM CH4 0..100% duty
  *
  * PWM Module:
  *         Slave ID = 2
  *         Channels = CH1, CH2, CH3, CH4
  *         Frequency = 150 Hz
  *         Duty = SBUS CH2 (CH1/CH2) & SBUS CH4 (CH3/CH4) with smooth ramp-up and fast ramp-down
  *
  * Relay Module (Modbus RTU 8-CH Relay D):
  *         Slave ID = 1 (shares USART1 RS485 bus)
  *         CH1 = MOSFET board power supply (turned ON after 500 ms startup delay, always ON)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "pwm4ch.h"
#include "relay8ch.h"
#include "sbus.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  uint8_t  pwm_ch;    /* 1..4 */
  uint8_t  sbus_idx;  /* 0..15 */
  uint16_t zero_val;  /* SBUS value for 0% duty */
  uint16_t full_val;  /* SBUS value for 100% duty */
} PWM_ChannelMap_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ---- Modbus / RS485 Devices (USART1, 9600 8N1) ---- */
#define PWM_SLAVE_ID            2U     /* PWM 4CH = ID 2 */
#define RELAY_SLAVE_ID          1U     /* Relay 8CH = ID 1 */
#define RELAY_MOSFET_POWER_CH   1U     /* Relay CH1: MOSFET board power supply */
#define RELAY_LAMP_RED_CH       2U     /* Relay CH2: Tower lamp RED */
#define RELAY_LAMP_YELLOW_CH    3U     /* Relay CH3: Tower lamp YELLOW */
#define RELAY_LAMP_GREEN_CH     4U     /* Relay CH4: Tower lamp GREEN */
#define RELAY_BUZZER_CH         5U     /* Relay CH5: Buzzer (Emergency only) */
#define RELAY_CURTIS_SPD1_CH    7U     /* Relay CH7: Curtis Speed Select 1 (25%) */
#define RELAY_CURTIS_SPD2_CH    8U     /* Relay CH8: Curtis Speed Select 2 (+25% = 50%) */
#define CONTACTOR_GPIO_Port     GPIOC
#define CONTACTOR_Pin           GPIO_PIN_0
#define RS485_TIMEOUT_MS        300U
#define CONTACTOR_SETTLE_MS     200U   /* Delay after contactor ON before MOSFET relay ON */
#define HW_SELF_TEST_ENABLE     0U     /* 1 = test on boot, 0 = normal SBUS operation */

/* ---- PWM Defaults & Ramping ---- */
#define PWM_DEFAULT_FREQ_HZ     150.0f
#define CURTIS_DEFAULT_DUTY     0.0f   /* Keep PB9 at 0% (using CH7/CH8 speed select instead) */
#define PWM_CH1_MAX_DUTY        100.0f /* Max duty % for PWM CH1 at full stick */
#define PWM_CH2_MAX_DUTY        100.0f /* Max duty % for PWM CH2 at full stick */
#define PWM_CH3_MAX_DUTY        100.0f /* Max duty % for PWM CH3 at full stick */
#define PWM_CH4_MAX_DUTY        100.0f /* Max duty % for PWM CH4 at full stick */
#define PWM_RAMP_UP_STEP        5.0f   /* Smooth ramp up (% per interval) */
#define PWM_RAMP_DOWN_STEP      20.0f  /* Fast ramp down on release (% per interval) */
#define PWM_RAMP_INTERVAL       50U    /* Update interval (ms) */
// #define PWM_RAMP_UP_STEP        100.0f /* Instant jump up (no ramp) */
// #define PWM_RAMP_DOWN_STEP      100.0f /* Instant jump down (no ramp) */
// #define PWM_RAMP_INTERVAL       20U    /* Update every 20 ms (10-20 ms at 38400 baud, 30-50 ms at 9600 baud) */


/* ---- SBUS Receiver & Stick Mapping (USART3, 100000 9E2) ---- */
#define SBUS_CH_R_VERT_IDX      1U     /* SBUS CH2 (right vertical) -> PWM CH1/CH2 */
#define SBUS_CH_L_HORIZ_IDX     3U     /* SBUS CH4 (left horizontal) -> PWM CH3/CH4 */
#define SBUS_CH_C1_IDX          10U    /* SBUS CH11 (C1 button): toggles ~100 <-> ~1800 */
#define SBUS_C1_LOW_THRESH      500U
#define SBUS_C1_HIGH_THRESH     1400U
#define SBUS_CENTER_VAL         1000U
#define SBUS_HIGH_VAL           1811U
#define SBUS_LOW_VAL            170U
#define SBUS_MIN_VALID_VAL      100U   /* Reject uninitialized 0 frames during receiver boot */
#define SBUS_DEFAULT_DEADBAND   10U

/* ---- Serial GUI Ring Buffer & Debug (USART2, 115200 8N1) ---- */
#define RX_RING_SIZE            128U
#define DEBUG_SERIAL_VERBOSE    0U     /* 0 = fast (errors + startup only), 1 = verbose TX/RX + STAT */
#define SBUS_PRINT_AUX_CHANNELS 1U     /* 1 = print CH5..CH12 to find C1 button, 0 = off */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
PWM4CH_Bus pwm_bus;
PWM4CH_Device pwm_dev;
RELAY8CH_Device relay_dev;
static SBUS_Data_t rc;

static float pwm_frequency = PWM_DEFAULT_FREQ_HZ;
static float ramp_step = PWM_RAMP_UP_STEP;
static float ramp_down_step = PWM_RAMP_DOWN_STEP;
static uint32_t ramp_interval_ms = PWM_RAMP_INTERVAL;
static uint32_t sbus_deadband = SBUS_DEFAULT_DEADBAND;
static uint8_t manual_mode = 0U;
static float manual_ch_duty[PWM4CH_CHANNELS] = {0.0f, 0.0f, 0.0f, 0.0f};
static float min_duty = 0.0f;
static float max_duty = 100.0f;
static float ch_max_duty[PWM4CH_CHANNELS] = {
    PWM_CH1_MAX_DUTY,
    PWM_CH2_MAX_DUTY,
    PWM_CH3_MAX_DUTY,
    PWM_CH4_MAX_DUTY
};
static float current_duty[PWM4CH_CHANNELS] = {0.0f, 0.0f, 0.0f, 0.0f};
static float curtis_duty = 0.0f;
static volatile uint8_t emergency_stop = 0U;
static uint8_t system_armed = 0U;

static const PWM_ChannelMap_t pwm_map[PWM4CH_CHANNELS] = {
    { 1U, SBUS_CH_R_VERT_IDX,  SBUS_CENTER_VAL, SBUS_LOW_VAL  }, /* PWM CH1: SBUS CH2 1000 -> 170  */
    { 2U, SBUS_CH_R_VERT_IDX,  SBUS_CENTER_VAL, SBUS_HIGH_VAL }, /* PWM CH2: SBUS CH2 1000 -> 1811 */
    { 3U, SBUS_CH_L_HORIZ_IDX, SBUS_CENTER_VAL, SBUS_HIGH_VAL }, /* PWM CH3: SBUS CH4 1000 -> 1811 */
    { 4U, SBUS_CH_L_HORIZ_IDX, SBUS_CENTER_VAL, SBUS_LOW_VAL  }, /* PWM CH4: SBUS CH4 1000 -> 170  */
};

static uint8_t uart2_rx_byte = 0;
static volatile uint8_t rx_ring[RX_RING_SIZE];
static volatile uint16_t rx_head = 0;
static volatile uint16_t rx_tail = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */
static void Debug_Print(const char *msg);
static void Print_Startup_Banner(void);
static void Modbus_Scan_IDs(uint8_t max_id);
static void PWM_Print_Config(PWM4CH_Device *dev);
static void Hardware_Self_Test(void);
static void Print_Frame(const char *name, uint8_t *frame, uint16_t len);
static void PWM_Set_Duty(uint8_t ch, float freq, float duty);
static void PWM_Step_To_Duty(uint8_t ch, float freq, float *cur_duty, float target_duty);
static uint8_t Relay_Set_Channel(uint8_t ch, uint8_t state);
static uint8_t Relay_Reset_Channel(uint8_t ch);
static uint8_t Relay_Reset_All(void);
static void Curtis_PWM_SetDuty(float duty_percent);
static uint16_t SBUS_Filter_Channel(uint16_t raw, uint16_t min_val, uint16_t max_val,
                                    uint16_t *stable, uint8_t *initialized);
static void Serial_Process_Commands(void);
static void Serial_Handle_Line(char *line);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
  * @brief Send text to USART2 serial monitor.
  */
static void Debug_Print(const char *msg)
{
    HAL_UART_Transmit(&huart2,
                      (uint8_t *)msg,
                      (uint16_t)strlen(msg),
                      HAL_MAX_DELAY);
}

/**
  * @brief Print Modbus TX/RX frame in hexadecimal.
  */
static void Print_Frame(const char *name, uint8_t *frame, uint16_t len)
{
    char temp[8];

    Debug_Print(name);

    for (uint16_t i = 0; i < len; i++)
    {
        snprintf(temp, sizeof(temp), "%02X ", frame[i]);
        Debug_Print(temp);
    }

    Debug_Print("\r\n");
}

/**
  * @brief Write and read PWM settings for a given channel (1..4).
  *        This keeps the write/readback sequence from the working code.
  */
static void PWM_Set_Duty(uint8_t ch, float freq, float duty)
{
    PWM4CH_Status status;
    char msg[120];

    if (ch < 1U || ch > PWM4CH_CHANNELS)
    {
        Debug_Print("\r\nERROR: Invalid PWM channel.\r\n");
        return;
    }

    if (duty < 0.0f || duty > 100.0f)
    {
        Debug_Print("\r\nERROR: Duty must be between 0 and 100.\r\n");
        return;
    }

#if DEBUG_SERIAL_VERBOSE
    Debug_Print("\r\n--------------------------------\r\n");
    Debug_Print("PWM WRITE REQUEST\r\n");

    {
        uint32_t freq_x100 = (uint32_t)(freq * 100.0f + 0.5f);
        uint32_t duty_x100 = (uint32_t)(duty * 100.0f + 0.5f);

        snprintf(msg, sizeof(msg),
                 "Module ID: %u | Channel: CH%u\r\nFrequency argument: %lu.%02lu Hz\r\nDuty: %lu.%02lu %%\r\n",
                 (unsigned int)pwm_dev.address,
                 (unsigned int)ch,
                 (unsigned long)(freq_x100 / 100U),
                 (unsigned long)(freq_x100 % 100U),
                 (unsigned long)(duty_x100 / 100U),
                 (unsigned long)(duty_x100 % 100U));
        Debug_Print(msg);
    }
#endif

    /* Write channel with configured frequency and duty. */
    status = pwm_dev.write_channel(
        &pwm_dev,
        &pwm_bus,
        ch,
        freq,
        duty
    );

#if DEBUG_SERIAL_VERBOSE
    snprintf(msg, sizeof(msg), "PWM WRITE STATUS: %d\r\n", (int)status);
    Debug_Print(msg);
    Print_Frame("WRITE TX: ", pwm_dev.tx, pwm_dev.tx_len);
    Print_Frame("WRITE RX: ", pwm_dev.rx, pwm_dev.rx_len);
#endif

    if (status != PWM4CH_OK)
    {
        snprintf(msg, sizeof(msg), "ERR PWM CH%u WRITE STATUS=%d\r\n",
                 (unsigned int)ch, (int)status);
        Debug_Print(msg);
    }
#if DEBUG_SERIAL_VERBOSE
    else
    {
        Debug_Print("PWM WRITE SUCCESS\r\n");
    }

    Debug_Print("--------------------------------\r\n");
#endif
}

/**
  * @brief Advance PWM duty for a channel by one ramp step toward target_duty (non-blocking).
  */
static void PWM_Step_To_Duty(uint8_t ch, float freq, float *cur_duty, float target_duty)
{
    float next_duty = *cur_duty;

    if (target_duty < 0.0f || target_duty > 100.0f)
    {
        Debug_Print("\r\nInvalid duty value!\r\n");
        return;
    }

    if (*cur_duty < target_duty)
    {
        next_duty = *cur_duty + ramp_step;

        if (next_duty > target_duty)
        {
            next_duty = target_duty;
        }
    }
    else if (*cur_duty > target_duty)
    {
        next_duty = *cur_duty - ramp_down_step;

        if (next_duty < target_duty)
        {
            next_duty = target_duty;
        }
    }
    else
    {
        return;
    }

    PWM_Set_Duty(ch, freq, next_duty);
    *cur_duty = next_duty;
}

/**
  * @brief Print startup configuration summary to USART2.
  */
static void Print_Startup_Banner(void)
{
    char line[96];

    Debug_Print("\r\n\r\n");
    Debug_Print("========================================\r\n");
    Debug_Print(" WAVESHARE MODBUS RTU PWM 4CH + RELAY 8CH\r\n");
    Debug_Print(" STM32F446RE + AXL SBUS REMOTE\r\n");
    Debug_Print("========================================\r\n");
    snprintf(line, sizeof(line), "PWM Slave ID    : %u (CH1..CH4, 250 Hz)\r\n",
             (unsigned int)PWM_SLAVE_ID);
    Debug_Print(line);
    snprintf(line, sizeof(line), "Relay Slave ID  : %u (CH1 = MOSFET Power)\r\n",
             (unsigned int)RELAY_SLAVE_ID);
    Debug_Print(line);
    Debug_Print("Modbus UART     : USART1 (PB6/PB7, 9600 8N1)\r\n");
    Debug_Print("SBUS UART       : USART3 (PC11 RX, 100000 9E2)\r\n");
    Debug_Print("SBUS->PWM CH1   : CH2 (1000-170  -> 0-100%)\r\n");
    Debug_Print("SBUS->PWM CH2   : CH2 (1000-1811 -> 0-100%)\r\n");
    Debug_Print("SBUS->PWM CH3   : CH4 (1000-1811 -> 0-100%)\r\n");
    Debug_Print("SBUS->PWM CH4   : CH4 (1000-170  -> 0-100%)\r\n");
    Debug_Print("Ramp Up / Down  : 5.0% / 20.0% per 50 ms\r\n");
    Debug_Print("========================================\r\n");
}

/**
  * @brief Scan Modbus Slave IDs 1..max_id on RS485 and print responding devices.
  */
static void Modbus_Scan_IDs(uint8_t max_id)
{
    RELAY8CH_Device probe;
    char msg[80];
    uint8_t found = 0U;

    Debug_Print("Scanning RS485 Slave IDs...\r\n");
    PWM4CH_BusSetTimeout(&pwm_bus, 120U);

    for (uint8_t id = 1U; id <= max_id; id++)
    {
        RELAY8CH_Init(&probe, id);
        if (RELAY8CH_ReadVersion(&probe, &pwm_bus) == RELAY8CH_OK)
        {
            snprintf(msg, sizeof(msg), "  Found Slave ID: %u (FW V%u.%02u)\r\n",
                     (unsigned int)id,
                     (unsigned int)(probe.software_version / 100U),
                     (unsigned int)(probe.software_version % 100U));
            Debug_Print(msg);
            found++;
        }
    }

    PWM4CH_BusSetTimeout(&pwm_bus, RS485_TIMEOUT_MS);

    if (found == 0U)
    {
        Debug_Print("  No Modbus slaves replied.\r\n");
    }
}

/**
  * @brief Read and print Slave ID, baudrate, parity, FW version, and CH1..CH4 settings for a PWM module.
  */
static void PWM_Print_Config(PWM4CH_Device *dev)
{
    char msg[128];
    const char *parity_str = "Unknown";
    PWM4CH_Status st;

    Debug_Print("\r\n--- PWM MODULE CONFIG ---\r\n");
    snprintf(msg, sizeof(msg), "Target Slave ID : %u\r\n", (unsigned int)dev->address);
    Debug_Print(msg);

    st = PWM4CH_ReadSerialParam(dev, &pwm_bus);
    if (st == PWM4CH_OK)
    {
        if (dev->parity == 0U)      parity_str = "None";
        else if (dev->parity == 1U) parity_str = "Even";
        else if (dev->parity == 2U) parity_str = "Odd";

        snprintf(msg, sizeof(msg),
                 "Baudrate        : %lu (code %u)\r\nParity          : %s (%u)\r\n",
                 (unsigned long)dev->baudrate, (unsigned int)dev->baudrate_code,
                 parity_str, (unsigned int)dev->parity);
        Debug_Print(msg);
    }
    else
    {
        snprintf(msg, sizeof(msg), "Serial Param    : READ FAILED (%s)\r\n", PWM4CH_StrError(st));
        Debug_Print(msg);
    }

    st = PWM4CH_ReadVersion(dev, &pwm_bus);
    if (st == PWM4CH_OK)
    {
        snprintf(msg, sizeof(msg), "FW Version      : V%u.%02u\r\n",
                 (unsigned int)(dev->software_version / 100U),
                 (unsigned int)(dev->software_version % 100U));
        Debug_Print(msg);
    }
    else
    {
        snprintf(msg, sizeof(msg), "FW Version      : READ FAILED (%s)\r\n", PWM4CH_StrError(st));
        Debug_Print(msg);
    }

    st = PWM4CH_ReadChannels(dev, &pwm_bus, 1U, PWM4CH_CHANNELS);
    if (st == PWM4CH_OK)
    {
        for (uint8_t ch = 0U; ch < PWM4CH_CHANNELS; ch++)
        {
            uint32_t f_x100 = (uint32_t)(dev->channel[ch].frequency_hz * 100.0f + 0.5f);
            uint32_t d_x100 = (uint32_t)(dev->channel[ch].duty_percent * 100.0f + 0.5f);
            snprintf(msg, sizeof(msg), "CH%u             : %lu.%02lu Hz | %lu.%02lu %%\r\n",
                     (unsigned int)(ch + 1U),
                     (unsigned long)(f_x100 / 100U), (unsigned long)(f_x100 % 100U),
                     (unsigned long)(d_x100 / 100U), (unsigned long)(d_x100 % 100U));
            Debug_Print(msg);
        }
    }
    else
    {
        snprintf(msg, sizeof(msg), "Channels        : READ FAILED (%s)\r\n", PWM4CH_StrError(st));
        Debug_Print(msg);
    }

    Debug_Print("-------------------------\r\n");
}

/**
  * @brief Test Relay 8CH (all channels ON/OFF) then PWM 4CH (CH1..CH4 25% -> 0%) separately.
  */
static void Hardware_Self_Test(void)
{
    Debug_Print("\r\n=== PWM ONLY TEST (SLAVE ID 1) ===\r\n");
    PWM_Print_Config(&pwm_dev);
    for (uint8_t ch = 1U; ch <= PWM4CH_CHANNELS; ch++)
    {
        PWM_Set_Duty(ch, pwm_frequency, 25.0f);
    }
    HAL_Delay(2000);
    for (uint8_t ch = 1U; ch <= PWM4CH_CHANNELS; ch++)
    {
        PWM_Set_Duty(ch, pwm_frequency, 0.0f);
    }
    Debug_Print("=== PWM ONLY TEST DONE ===\r\n\r\n");
}

/**
  * @brief Set a relay channel (1..8) ON (1) or OFF (0) via Modbus RTU.
  */
static uint8_t Relay_Set_Channel(uint8_t ch, uint8_t state)
{
    RELAY8CH_Status status;
    char msg[96];

    if (ch < 1U || ch > RELAY8CH_CHANNELS)
    {
        Debug_Print("\r\nERROR: Invalid relay channel.\r\n");
        return 0U;
    }

    state = state ? 1U : 0U;
    status = RELAY8CH_WriteChannel(&relay_dev, &pwm_bus, ch, state);

#if DEBUG_SERIAL_VERBOSE
    snprintf(msg, sizeof(msg), "RELAY CH%u=%s STATUS=%d\r\n",
             (unsigned int)ch,
             state ? "ON" : "OFF",
             (int)status);
    Debug_Print(msg);
    Print_Frame("RELAY TX: ", relay_dev.tx, relay_dev.tx_len);
    Print_Frame("RELAY RX: ", relay_dev.rx, relay_dev.rx_len);
#else
    if (status != RELAY8CH_OK)
    {
        snprintf(msg, sizeof(msg), "ERR RELAY CH%u=%s STATUS=%d\r\n",
                 (unsigned int)ch, state ? "ON" : "OFF", (int)status);
        Debug_Print(msg);
    }
#endif

    return (status == RELAY8CH_OK) ? 1U : 0U;
}

/**
  * @brief Reset (turn OFF) a single relay channel (1..8) via Modbus RTU.
  */
static uint8_t Relay_Reset_Channel(uint8_t ch)
{
    return Relay_Set_Channel(ch, 0U);
}

/**
  * @brief Reset (turn OFF) all 8 relay channels at once via Modbus RTU.
  */
static uint8_t Relay_Reset_All(void)
{
    RELAY8CH_Status status;
    char msg[64];

    status = RELAY8CH_WriteAll(&relay_dev, &pwm_bus, 0U);

    snprintf(msg, sizeof(msg), "RELAY ALL=OFF STATUS=%d\r\n", (int)status);
    Debug_Print(msg);
    Print_Frame("RELAY TX: ", relay_dev.tx, relay_dev.tx_len);
    Print_Frame("RELAY RX: ", relay_dev.rx, relay_dev.rx_len);

    return (status == RELAY8CH_OK) ? 1U : 0U;
}

/**
  * @brief Set Curtis 1253 throttle PWM duty (0.0 .. 100.0 %) on PB9 (TIM4_CH4).
  */
static void Curtis_PWM_SetDuty(float duty_percent)
{
    if (duty_percent < 0.0f)
    {
        duty_percent = 0.0f;
    }
    else if (duty_percent > 100.0f)
    {
        duty_percent = 100.0f;
    }

    curtis_duty = duty_percent;
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, (uint32_t)(duty_percent * 10.0f + 0.5f));
}

/**
  * @brief Clamp an SBUS channel to [min_val, max_val] and apply deadband hysteresis.
  */
static uint16_t SBUS_Filter_Channel(uint16_t raw, uint16_t min_val, uint16_t max_val,
                                    uint16_t *stable, uint8_t *initialized)
{
    if (raw < min_val)
    {
        raw = min_val;
    }
    else if (raw > max_val)
    {
        raw = max_val;
    }

    if (!(*initialized))
    {
        *stable = raw;
        *initialized = 1U;
    }
    else if (raw <= (uint16_t)(min_val + sbus_deadband))
    {
        *stable = min_val;
    }
    else if (raw >= (uint16_t)(max_val - sbus_deadband))
    {
        *stable = max_val;
    }
    else
    {
        uint16_t diff = (raw > *stable) ? (raw - *stable) : (*stable - raw);
        if (diff >= sbus_deadband)
        {
            *stable = raw;
        }
    }

    return raw;
}

/**
  * @brief UART RX complete callback for USART2 (GUI) and USART3 (SBUS).
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        uint16_t next_head = (uint16_t)((rx_head + 1U) % RX_RING_SIZE);
        if (next_head != rx_tail)
        {
            rx_ring[rx_head] = uart2_rx_byte;
            rx_head = next_head;
        }
        HAL_UART_Receive_IT(&huart2, &uart2_rx_byte, 1);
    }

    SBUS_UART_RxCpltCallback(huart);
}

/**
  * @brief UART error callback to recover USART2 and USART3 RX after errors.
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        __HAL_UART_CLEAR_OREFLAG(&huart2);
        HAL_UART_Receive_IT(&huart2, &uart2_rx_byte, 1);
    }

    SBUS_UART_ErrorCallback(huart);
}

/**
  * @brief Parse and execute a single newline-terminated command from USART2.
  */
static void Serial_Handle_Line(char *line)
{
    char resp[256];

    if (strncmp(line, "FREQ=", 5) == 0)
    {
        float val = strtof(line + 5, NULL);
        if (val >= 1.0f && val <= 20000.0f)
        {
            pwm_frequency = val;
            for (uint8_t i = 0U; i < PWM4CH_CHANNELS; i++)
            {
                PWM_Set_Duty(pwm_map[i].pwm_ch, pwm_frequency, current_duty[i]);
            }
            uint32_t f_x100 = (uint32_t)(pwm_frequency * 100.0f + 0.5f);
            snprintf(resp, sizeof(resp), "OK FREQ=%lu.%02lu\r\n",
                     (unsigned long)(f_x100 / 100U), (unsigned long)(f_x100 % 100U));
            Debug_Print(resp);
        }
        else
        {
            Debug_Print("ERR FREQ range 1..20000\r\n");
        }
    }
    else if (strncmp(line, "DUTY=", 5) == 0)
    {
        float val = strtof(line + 5, NULL);
        if (val >= 0.0f && val <= 100.0f)
        {
            for (uint8_t i = 0U; i < PWM4CH_CHANNELS; i++)
            {
                manual_ch_duty[i] = val;
            }
            manual_mode = 1U;
            uint32_t d_x100 = (uint32_t)(val * 100.0f + 0.5f);
            snprintf(resp, sizeof(resp), "OK DUTY=%lu.%02lu MODE=MANUAL\r\n",
                     (unsigned long)(d_x100 / 100U), (unsigned long)(d_x100 % 100U));
            Debug_Print(resp);
        }
        else
        {
            Debug_Print("ERR DUTY range 0..100\r\n");
        }
    }
    else if (strncmp(line, "DUTY", 4) == 0 && line[4] >= '1' && line[4] <= '4' && line[5] == '=')
    {
        uint8_t idx = (uint8_t)(line[4] - '1');
        float val = strtof(line + 6, NULL);
        if (val >= 0.0f && val <= 100.0f)
        {
            manual_ch_duty[idx] = val;
            manual_mode = 1U;
            uint32_t d_x100 = (uint32_t)(val * 100.0f + 0.5f);
            snprintf(resp, sizeof(resp), "OK DUTY%u=%lu.%02lu MODE=MANUAL\r\n",
                     (unsigned int)(idx + 1U),
                     (unsigned long)(d_x100 / 100U), (unsigned long)(d_x100 % 100U));
            Debug_Print(resp);
        }
        else
        {
            Debug_Print("ERR DUTYn range 0..100\r\n");
        }
    }
    else if (strcmp(line, "MODE=SBUS") == 0)
    {
        manual_mode = 0U;
        Debug_Print("OK MODE=SBUS\r\n");
    }
    else if (strcmp(line, "MODE=MANUAL") == 0)
    {
        uint32_t d_x100 = (uint32_t)(manual_ch_duty[0] * 100.0f + 0.5f);
        manual_mode = 1U;
        snprintf(resp, sizeof(resp), "OK MODE=MANUAL DUTY=%lu.%02lu\r\n",
                 (unsigned long)(d_x100 / 100U), (unsigned long)(d_x100 % 100U));
        Debug_Print(resp);
    }
    else if (strncmp(line, "STEP=", 5) == 0)
    {
        float val = strtof(line + 5, NULL);
        if (val >= 0.1f && val <= 100.0f)
        {
            ramp_step = val;
            uint32_t s_x100 = (uint32_t)(ramp_step * 100.0f + 0.5f);
            snprintf(resp, sizeof(resp), "OK STEP=%lu.%02lu\r\n",
                     (unsigned long)(s_x100 / 100U), (unsigned long)(s_x100 % 100U));
            Debug_Print(resp);
        }
        else
        {
            Debug_Print("ERR STEP range 0.1..100\r\n");
        }
    }
    else if (strncmp(line, "INTERVAL=", 9) == 0)
    {
        uint32_t val = (uint32_t)strtoul(line + 9, NULL, 10);
        if (val >= 10U && val <= 5000U)
        {
            ramp_interval_ms = val;
            snprintf(resp, sizeof(resp), "OK INTERVAL=%lu\r\n", (unsigned long)ramp_interval_ms);
            Debug_Print(resp);
        }
        else
        {
            Debug_Print("ERR INTERVAL range 10..5000\r\n");
        }
    }
    else if (strncmp(line, "DEADBAND=", 9) == 0)
    {
        uint32_t val = (uint32_t)strtoul(line + 9, NULL, 10);
        if (val <= 500U)
        {
            sbus_deadband = val;
            snprintf(resp, sizeof(resp), "OK DEADBAND=%lu\r\n", (unsigned long)sbus_deadband);
            Debug_Print(resp);
        }
        else
        {
            Debug_Print("ERR DEADBAND range 0..500\r\n");
        }
    }
    else if (strncmp(line, "MIN_DUTY=", 9) == 0)
    {
        float val = strtof(line + 9, NULL);
        if (val >= 0.0f && val <= max_duty)
        {
            min_duty = val;
            uint32_t mn_x100 = (uint32_t)(min_duty * 100.0f + 0.5f);
            snprintf(resp, sizeof(resp), "OK MIN_DUTY=%lu.%02lu\r\n",
                     (unsigned long)(mn_x100 / 100U), (unsigned long)(mn_x100 % 100U));
            Debug_Print(resp);
        }
        else
        {
            Debug_Print("ERR MIN_DUTY range 0..MAX_DUTY\r\n");
        }
    }
    else if (strncmp(line, "MAX_DUTY=", 9) == 0)
    {
        float val = strtof(line + 9, NULL);
        if (val >= min_duty && val <= 100.0f)
        {
            max_duty = val;
            for (uint8_t i = 0U; i < PWM4CH_CHANNELS; i++)
            {
                ch_max_duty[i] = val;
            }
            uint32_t mx_x100 = (uint32_t)(max_duty * 100.0f + 0.5f);
            snprintf(resp, sizeof(resp), "OK MAX_DUTY=%lu.%02lu\r\n",
                     (unsigned long)(mx_x100 / 100U), (unsigned long)(mx_x100 % 100U));
            Debug_Print(resp);
        }
        else
        {
            Debug_Print("ERR MAX_DUTY range MIN_DUTY..100\r\n");
        }
    }
    else if (strncmp(line, "MAX_DUTY", 8) == 0 && line[8] >= '1' && line[8] <= '4' && line[9] == '=')
    {
        uint8_t idx = (uint8_t)(line[8] - '1');
        float val = strtof(line + 10, NULL);
        if (val >= min_duty && val <= 100.0f)
        {
            ch_max_duty[idx] = val;
            uint32_t mx_x100 = (uint32_t)(val * 100.0f + 0.5f);
            snprintf(resp, sizeof(resp), "OK MAX_DUTY%u=%lu.%02lu\r\n",
                     (unsigned int)(idx + 1U),
                     (unsigned long)(mx_x100 / 100U), (unsigned long)(mx_x100 % 100U));
            Debug_Print(resp);
        }
        else
        {
            Debug_Print("ERR MAX_DUTYn range MIN_DUTY..100\r\n");
        }
    }
    else if (strncmp(line, "CURTIS=", 7) == 0)
    {
        float val = strtof(line + 7, NULL);
        if (val >= 0.0f && val <= 100.0f)
        {
            uint32_t c_x100 = (uint32_t)(val * 100.0f + 0.5f);
            Curtis_PWM_SetDuty(val);
            snprintf(resp, sizeof(resp), "OK CURTIS=%lu.%02lu\r\n",
                     (unsigned long)(c_x100 / 100U), (unsigned long)(c_x100 % 100U));
            Debug_Print(resp);
        }
        else
        {
            Debug_Print("ERR CURTIS range 0..100\r\n");
        }
    }
    else if (strncmp(line, "RELAY", 5) == 0 && line[5] >= '1' && line[5] <= '8' && line[6] == '=')
    {
        uint8_t ch = (uint8_t)(line[5] - '0');
        if (strcmp(line + 7, "ON") == 0)
        {
            if (Relay_Set_Channel(ch, 1U))
            {
                snprintf(resp, sizeof(resp), "OK RELAY%u=ON RELAY=0x%02X\r\n",
                         (unsigned int)ch, (unsigned int)relay_dev.relay_state);
                Debug_Print(resp);
            }
            else
            {
                Debug_Print("ERR RELAY write failed\r\n");
            }
        }
        else if (strcmp(line + 7, "OFF") == 0)
        {
            if (Relay_Set_Channel(ch, 0U))
            {
                snprintf(resp, sizeof(resp), "OK RELAY%u=OFF RELAY=0x%02X\r\n",
                         (unsigned int)ch, (unsigned int)relay_dev.relay_state);
                Debug_Print(resp);
            }
            else
            {
                Debug_Print("ERR RELAY write failed\r\n");
            }
        }
        else
        {
            Debug_Print("ERR RELAY use ON or OFF\r\n");
        }
    }
    else if (strcmp(line, "RELAY_ALL=OFF") == 0)
    {
        if (Relay_Reset_All())
        {
            Debug_Print("OK RELAY_ALL=OFF RELAY=0x00\r\n");
        }
        else
        {
            Debug_Print("ERR RELAY_ALL write failed\r\n");
        }
    }
    else if (strcmp(line, "CONTACTOR=ON") == 0)
    {
        HAL_GPIO_WritePin(CONTACTOR_GPIO_Port, CONTACTOR_Pin, GPIO_PIN_SET);
        Debug_Print("OK CONTACTOR=ON\r\n");
    }
    else if (strcmp(line, "CONTACTOR=OFF") == 0)
    {
        HAL_GPIO_WritePin(CONTACTOR_GPIO_Port, CONTACTOR_Pin, GPIO_PIN_RESET);
        Debug_Print("OK CONTACTOR=OFF\r\n");
    }
    else if (strcmp(line, "STAT?") == 0)
    {
        uint32_t frq_x100 = (uint32_t)(pwm_frequency * 100.0f + 0.5f);
        uint32_t cur_x100 = (uint32_t)(curtis_duty * 100.0f + 0.5f);
        uint8_t cont = (HAL_GPIO_ReadPin(CONTACTOR_GPIO_Port, CONTACTOR_Pin) == GPIO_PIN_SET) ? 1U : 0U;
        snprintf(resp, sizeof(resp),
                 "STAT CH2=%u CH4=%u VALID=%u FAILSAFE=%u "
                 "CUR1=%lu.%02lu CUR2=%lu.%02lu CUR3=%lu.%02lu CUR4=%lu.%02lu FREQ=%lu.%02lu "
                 "RELAY=0x%02X CONTACTOR=%u ARMED=%u ESTOP=%u CURTIS=%lu.%02lu\r\n",
                 (unsigned int)rc.channel[SBUS_CH_R_VERT_IDX],
                 (unsigned int)rc.channel[SBUS_CH_L_HORIZ_IDX],
                 (unsigned int)rc.valid,
                 (unsigned int)rc.failsafe,
                 (unsigned long)((uint32_t)(current_duty[0] * 100.0f + 0.5f) / 100U),
                 (unsigned long)((uint32_t)(current_duty[0] * 100.0f + 0.5f) % 100U),
                 (unsigned long)((uint32_t)(current_duty[1] * 100.0f + 0.5f) / 100U),
                 (unsigned long)((uint32_t)(current_duty[1] * 100.0f + 0.5f) % 100U),
                 (unsigned long)((uint32_t)(current_duty[2] * 100.0f + 0.5f) / 100U),
                 (unsigned long)((uint32_t)(current_duty[2] * 100.0f + 0.5f) % 100U),
                 (unsigned long)((uint32_t)(current_duty[3] * 100.0f + 0.5f) / 100U),
                 (unsigned long)((uint32_t)(current_duty[3] * 100.0f + 0.5f) % 100U),
                 (unsigned long)(frq_x100 / 100U), (unsigned long)(frq_x100 % 100U),
                 (unsigned int)relay_dev.relay_state,
                 (unsigned int)cont,
                 (unsigned int)system_armed,
                 (unsigned int)emergency_stop,
                 (unsigned long)(cur_x100 / 100U), (unsigned long)(cur_x100 % 100U));
        Debug_Print(resp);
    }
    else if (strcmp(line, "GET") == 0)
    {
        uint32_t f_x100 = (uint32_t)(pwm_frequency * 100.0f + 0.5f);
        uint32_t s_x100 = (uint32_t)(ramp_step * 100.0f + 0.5f);
        uint32_t md_x100 = (uint32_t)(manual_ch_duty[0] * 100.0f + 0.5f);
        uint32_t mn_x100 = (uint32_t)(min_duty * 100.0f + 0.5f);
        uint32_t mx_x100 = (uint32_t)(max_duty * 100.0f + 0.5f);
        uint32_t m1_x100 = (uint32_t)(ch_max_duty[0] * 100.0f + 0.5f);
        uint32_t m2_x100 = (uint32_t)(ch_max_duty[1] * 100.0f + 0.5f);
        uint32_t m3_x100 = (uint32_t)(ch_max_duty[2] * 100.0f + 0.5f);
        uint32_t m4_x100 = (uint32_t)(ch_max_duty[3] * 100.0f + 0.5f);
        uint32_t cur_x100 = (uint32_t)(curtis_duty * 100.0f + 0.5f);
        uint8_t cont = (HAL_GPIO_ReadPin(CONTACTOR_GPIO_Port, CONTACTOR_Pin) == GPIO_PIN_SET) ? 1U : 0U;
        snprintf(resp, sizeof(resp),
                 "CFG FREQ=%lu.%02lu STEP=%lu.%02lu INTERVAL=%lu DEADBAND=%lu MODE=%s "
                 "MANUAL_DUTY=%lu.%02lu MIN_DUTY=%lu.%02lu MAX_DUTY=%lu.%02lu "
                 "MAX_DUTY1=%lu.%02lu MAX_DUTY2=%lu.%02lu MAX_DUTY3=%lu.%02lu MAX_DUTY4=%lu.%02lu "
                 "CURTIS=%lu.%02lu CONTACTOR=%u RELAY=0x%02X\r\n",
                 (unsigned long)(f_x100 / 100U), (unsigned long)(f_x100 % 100U),
                 (unsigned long)(s_x100 / 100U), (unsigned long)(s_x100 % 100U),
                 (unsigned long)ramp_interval_ms,
                 (unsigned long)sbus_deadband,
                 manual_mode ? "MANUAL" : "SBUS",
                 (unsigned long)(md_x100 / 100U), (unsigned long)(md_x100 % 100U),
                 (unsigned long)(mn_x100 / 100U), (unsigned long)(mn_x100 % 100U),
                 (unsigned long)(mx_x100 / 100U), (unsigned long)(mx_x100 % 100U),
                 (unsigned long)(m1_x100 / 100U), (unsigned long)(m1_x100 % 100U),
                 (unsigned long)(m2_x100 / 100U), (unsigned long)(m2_x100 % 100U),
                 (unsigned long)(m3_x100 / 100U), (unsigned long)(m3_x100 % 100U),
                 (unsigned long)(m4_x100 / 100U), (unsigned long)(m4_x100 % 100U),
                 (unsigned long)(cur_x100 / 100U), (unsigned long)(cur_x100 % 100U),
                 (unsigned int)cont,
                 (unsigned int)relay_dev.relay_state);
        Debug_Print(resp);
    }
    else if (line[0] != '\0')
    {
        Debug_Print("ERR UNKNOWN_CMD\r\n");
    }
}

/**
  * @brief Drain USART2 RX ring buffer and process complete command lines.
  */
static void Serial_Process_Commands(void)
{
    static char cmd_buf[64];
    static uint16_t cmd_len = 0;

    while (rx_tail != rx_head)
    {
        uint8_t ch = rx_ring[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1U) % RX_RING_SIZE);

        if (ch == '\r' || ch == '\n')
        {
            if (cmd_len > 0U)
            {
                cmd_buf[cmd_len] = '\0';
                Serial_Handle_Line(cmd_buf);
                cmd_len = 0U;
            }
        }
        else if (cmd_len < (sizeof(cmd_buf) - 1U))
        {
            cmd_buf[cmd_len++] = (char)ch;
        }
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  uint16_t stable_sbus[PWM4CH_CHANNELS] = {
      SBUS_CENTER_VAL, SBUS_CENTER_VAL, SBUS_CENTER_VAL, SBUS_CENTER_VAL
  };
  uint8_t sbus_init[PWM4CH_CHANNELS] = {0U, 0U, 0U, 0U};
  float target_duty[PWM4CH_CHANNELS] = {0.0f, 0.0f, 0.0f, 0.0f};
  uint32_t last_tick = 0;
  uint8_t emergency_latched = 0U;
#if DEBUG_SERIAL_VERBOSE
  char msg[224];
#endif
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */
    /* Start PB9 (TIM4_CH4) PWM at 0% duty before Curtis KSI turns on. */
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0U);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);

    /* Initialize RS485 Modbus bus shared by PWM 4CH and Relay 8CH. */
    PWM4CH_BusInit(
        &pwm_bus,
        &huart1,
        RS485_DE_RE_GPIO_Port,
        RS485_DE_RE_Pin,
        GPIO_PIN_SET,
        RS485_TIMEOUT_MS
    );

    /* Initialize PWM 4CH (Slave ID 2) and Relay 8CH (Slave ID 1). */
    PWM4CH_Init(&pwm_dev, PWM_SLAVE_ID);
    RELAY8CH_Init(&relay_dev, RELAY_SLAVE_ID);
    Relay_Reset_All();
    
    /* Start SBUS reception on USART3 (PC11). */
    SBUS_Init();

    Print_Startup_Banner();

    Debug_Print("Setting initial PWM CH1..CH4 duty to 0%.\r\n");
    for (uint8_t i = 0U; i < PWM4CH_CHANNELS; i++)
    {
      PWM_Set_Duty(pwm_map[i].pwm_ch, pwm_frequency, 0.0f);
      current_duty[i] = 0.0f;
    }

    Modbus_Scan_IDs(10U);
#if HW_SELF_TEST_ENABLE
    Hardware_Self_Test();
#else
    PWM_Print_Config(&pwm_dev);
#endif

    /* Enable USART2 RX interrupt for live GUI commands. */
    HAL_NVIC_SetPriority(USART2_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    HAL_UART_Receive_IT(&huart2, &uart2_rx_byte, 1);

    Debug_Print("Waiting for valid AXL SBUS remote signal...\r\n");
    HAL_GPIO_WritePin(CONTACTOR_GPIO_Port, CONTACTOR_Pin, GPIO_PIN_RESET);
    Relay_Set_Channel(RELAY_MOSFET_POWER_CH, 0U);
    Relay_Set_Channel(RELAY_LAMP_YELLOW_CH, 0U);
    Relay_Set_Channel(RELAY_LAMP_GREEN_CH, 0U);
    Relay_Set_Channel(RELAY_LAMP_RED_CH, 1U);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (emergency_stop)
    {
      if (!emergency_latched)
      {
        emergency_latched = 1U;
        Curtis_PWM_SetDuty(0.0f);
        HAL_GPIO_WritePin(CONTACTOR_GPIO_Port, CONTACTOR_Pin, GPIO_PIN_RESET);
        for (uint8_t i = 0U; i < PWM4CH_CHANNELS; i++)
        {
          PWM_Set_Duty(pwm_map[i].pwm_ch, pwm_frequency, 0.0f);
          current_duty[i] = 0.0f;
        }
        Relay_Set_Channel(RELAY_CURTIS_SPD1_CH, 0U);
        Relay_Set_Channel(RELAY_CURTIS_SPD2_CH, 0U);
        Relay_Set_Channel(RELAY_MOSFET_POWER_CH, 0U);
        Relay_Set_Channel(RELAY_LAMP_GREEN_CH, 0U);
        Relay_Set_Channel(RELAY_LAMP_YELLOW_CH, 0U);
        Relay_Set_Channel(RELAY_LAMP_RED_CH, 1U);
        Relay_Set_Channel(RELAY_BUZZER_CH, 1U);
        Debug_Print("\r\nEMERGENCY STOP! Contactor OFF, Relay CH1/CH7/CH8 OFF, RED+BUZZER ON, PWM 0%. Reset MCU to restart.\r\n");
      }
      HAL_Delay(50);
      continue;
    }

    /* Process any incoming GUI commands immediately. */
    Serial_Process_Commands();

    if ((HAL_GetTick() - last_tick) < ramp_interval_ms)
    {
      continue;
    }
    last_tick = HAL_GetTick();

    /* Read latest SBUS frame from AXL receiver. */
    SBUS_GetData(&rc);

    uint8_t sbus_ok = (rc.valid && !rc.failsafe &&
                       rc.channel[SBUS_CH_R_VERT_IDX] >= SBUS_MIN_VALID_VAL &&
                       rc.channel[SBUS_CH_L_HORIZ_IDX] >= SBUS_MIN_VALID_VAL) ? 1U : 0U;

    /* Before first valid remote signal: wait for SBUS unless GUI Manual Mode is active. */
    if (!system_armed)
    {
      if (sbus_ok)
      {
        /* Valid remote signal received: Contactor (PC0) ON -> MOSFET CH1 ON -> Curtis CH7+CH8 ON (50%) -> GREEN ON. */
        HAL_GPIO_WritePin(CONTACTOR_GPIO_Port, CONTACTOR_Pin, GPIO_PIN_SET);
        HAL_Delay(CONTACTOR_SETTLE_MS);
        Relay_Set_Channel(RELAY_MOSFET_POWER_CH, 1U);
        Curtis_PWM_SetDuty(0.0f);
        Relay_Set_Channel(RELAY_CURTIS_SPD1_CH, 1U);
        Relay_Set_Channel(RELAY_CURTIS_SPD2_CH, 1U);
        Relay_Set_Channel(RELAY_LAMP_RED_CH, 0U);
        Relay_Set_Channel(RELAY_LAMP_YELLOW_CH, 0U);
        Relay_Set_Channel(RELAY_LAMP_GREEN_CH, 1U);
        system_armed = 1U;
        Debug_Print("Valid SBUS link: Contactor ON -> MOSFET CH1 ON -> Curtis CH7/CH8 ON (50%) -> GREEN ON.\r\n");
      }
      else if (!manual_mode)
      {
        continue;
      }
    }

    /* Latch emergency stop when remote C1 button (SBUS CH11) toggles state. */
    if (rc.valid && !rc.failsafe)
    {
      static uint8_t c1_initialized = 0U;
      static uint8_t c1_initial_state = 0U;
      uint16_t c1_val = rc.channel[SBUS_CH_C1_IDX];

      if (c1_val > SBUS_C1_HIGH_THRESH || (c1_val >= 50U && c1_val < SBUS_C1_LOW_THRESH))
      {
        uint8_t c1_state = (c1_val > SBUS_C1_HIGH_THRESH) ? 1U : 0U;
        if (!c1_initialized)
        {
          c1_initial_state = c1_state;
          c1_initialized = 1U;
        }
        else if (c1_state != c1_initial_state)
        {
          emergency_stop = 1U;
        }
      }
    }

    if (emergency_stop)
    {
      continue;
    }

    for (uint8_t i = 0U; i < PWM4CH_CHANNELS; i++)
    {
      const PWM_ChannelMap_t *m = &pwm_map[i];
      uint16_t min_v = (m->zero_val < m->full_val) ? m->zero_val : m->full_val;
      uint16_t max_v = (m->zero_val > m->full_val) ? m->zero_val : m->full_val;

      uint16_t raw_ch = rc.channel[m->sbus_idx];
      uint8_t ch_ready = (rc.valid && !rc.failsafe && raw_ch >= SBUS_MIN_VALID_VAL) ? 1U : 0U;

      if (ch_ready)
      {
        SBUS_Filter_Channel(
            raw_ch,
            min_v, max_v,
            &stable_sbus[i], &sbus_init[i]);
      }

      if (manual_mode)
      {
        target_duty[i] = manual_ch_duty[i];
      }
      else if (!ch_ready)
      {
        /* Failsafe / signal lost / receiver boot (0 frame): command 0% duty for safety. */
        target_duty[i] = 0.0f;
      }
      else
      {
        uint16_t dist = (m->zero_val < m->full_val)
                            ? (stable_sbus[i] - m->zero_val)
                            : (m->zero_val - stable_sbus[i]);
        float span = (float)(max_v - min_v);
        float ch_max = (ch_max_duty[i] >= min_duty) ? ch_max_duty[i] : min_duty;
        float mapped = min_duty + (((float)dist * (ch_max - min_duty)) / span);
        target_duty[i] = (float)((uint32_t)(mapped * 10.0f + 0.5f)) / 10.0f;
      }
    }

#if DEBUG_SERIAL_VERBOSE
    /* Emit machine-readable status for the serial monitor. */
    {
      uint32_t frq_x100 = (uint32_t)(pwm_frequency * 100.0f + 0.5f);
      snprintf(msg, sizeof(msg),
               "STAT CH2=%u CH4=%u VALID=%u FAILSAFE=%u "
               "CUR1=%lu.%02lu CUR2=%lu.%02lu CUR3=%lu.%02lu CUR4=%lu.%02lu FREQ=%lu.%02lu MOSFET_PWR=%u\r\n",
               (unsigned int)rc.channel[SBUS_CH_R_VERT_IDX],
               (unsigned int)rc.channel[SBUS_CH_L_HORIZ_IDX],
               (unsigned int)rc.valid,
               (unsigned int)rc.failsafe,
               (unsigned long)((uint32_t)(current_duty[0] * 100.0f + 0.5f) / 100U),
               (unsigned long)((uint32_t)(current_duty[0] * 100.0f + 0.5f) % 100U),
               (unsigned long)((uint32_t)(current_duty[1] * 100.0f + 0.5f) / 100U),
               (unsigned long)((uint32_t)(current_duty[1] * 100.0f + 0.5f) % 100U),
               (unsigned long)((uint32_t)(current_duty[2] * 100.0f + 0.5f) / 100U),
               (unsigned long)((uint32_t)(current_duty[2] * 100.0f + 0.5f) % 100U),
               (unsigned long)((uint32_t)(current_duty[3] * 100.0f + 0.5f) / 100U),
               (unsigned long)((uint32_t)(current_duty[3] * 100.0f + 0.5f) % 100U),
               (unsigned long)(frq_x100 / 100U), (unsigned long)(frq_x100 % 100U),
               (unsigned int)((relay_dev.relay_state >> (RELAY_MOSFET_POWER_CH - 1U)) & 1U));
      Debug_Print(msg);
    }
#endif

#if SBUS_PRINT_AUX_CHANNELS
    {
      static uint32_t aux_tick = 0U;
      if ((HAL_GetTick() - aux_tick) >= 250U)
      {
        char aux_msg[128];
        aux_tick = HAL_GetTick();
        snprintf(aux_msg, sizeof(aux_msg),
                 "SBUS AUX CH5=%u CH6=%u CH7=%u CH8=%u CH9=%u CH10=%u CH11=%u CH12=%u\r\n",
                 (unsigned int)rc.channel[4], (unsigned int)rc.channel[5],
                 (unsigned int)rc.channel[6], (unsigned int)rc.channel[7],
                 (unsigned int)rc.channel[8], (unsigned int)rc.channel[9],
                 (unsigned int)rc.channel[10], (unsigned int)rc.channel[11]);
        Debug_Print(aux_msg);
      }
    }
#endif

    /* Step CH1..CH4 toward their latest target duties. */
    {
      uint8_t any_pwm_active = 0U;
      static uint8_t prev_in_op = 0U;

      for (uint8_t i = 0U; i < PWM4CH_CHANNELS; i++)
      {
        if (target_duty[i] != current_duty[i])
        {
          PWM_Step_To_Duty(pwm_map[i].pwm_ch, pwm_frequency, &current_duty[i], target_duty[i]);
        }
        if (current_duty[i] > 0.0f || target_duty[i] > 0.0f)
        {
          any_pwm_active = 1U;
        }
      }

      /* Tower lamp: YELLOW ON when in operation (PWM > 0%) or signal lost; GREEN ON when idle & ready. */
      uint8_t show_yellow = (!sbus_ok || any_pwm_active) ? 1U : 0U;
      if (show_yellow != prev_in_op)
      {
        prev_in_op = show_yellow;
        if (show_yellow)
        {
          Relay_Set_Channel(RELAY_LAMP_GREEN_CH, 0U);
          Relay_Set_Channel(RELAY_LAMP_YELLOW_CH, 1U);
        }
        else
        {
          Relay_Set_Channel(RELAY_LAMP_YELLOW_CH, 0U);
          Relay_Set_Channel(RELAY_LAMP_GREEN_CH, 1U);
        }
      }
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 15;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 100000;
  huart3.Init.WordLength = UART_WORDLENGTH_9B;
  huart3.Init.StopBits = UART_STOPBITS_2;
  huart3.Init.Parity = UART_PARITY_EVEN;
  huart3.Init.Mode = UART_MODE_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(RS485_DE_RE_GPIO_Port, RS485_DE_RE_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Contactor_GPIO_Port, Contactor_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : RS485_DE_RE_Pin */
  GPIO_InitStruct.Pin = RS485_DE_RE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(RS485_DE_RE_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : Contactor_Pin */
  GPIO_InitStruct.Pin = Contactor_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Contactor_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* Configure Contactor control pin PC0 (starts OFF) */
  HAL_GPIO_WritePin(CONTACTOR_GPIO_Port, CONTACTOR_Pin, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = CONTACTOR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(CONTACTOR_GPIO_Port, &GPIO_InitStruct);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
