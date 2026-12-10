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
  *         Slave ID = 1
  *         Channels = CH1, CH2, CH3, CH4
  *         Frequency = 250 Hz
  *         Duty = SBUS CH2 (CH1/CH2) & SBUS CH4 (CH3/CH4) with smooth ramp-up and fast ramp-down
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "pwm4ch.h"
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
#define PWM_DEFAULT_FREQ_HZ   250.0f
#define PWM_RAMP_UP_STEP      5.0f   /* Smooth ramp up (% per interval) */
#define PWM_RAMP_DOWN_STEP    20.0f  /* Fast ramp down on release (% per interval) */
#define PWM_RAMP_INTERVAL     50U
#define SBUS_CH_R_VERT_IDX    1U     /* SBUS CH2 (right vertical) -> PWM CH1/CH2 */
#define SBUS_CH_L_HORIZ_IDX   3U     /* SBUS CH4 (left horizontal) -> PWM CH3/CH4 */
#define SBUS_CENTER_VAL       1000U
#define SBUS_HIGH_VAL         1811U
#define SBUS_LOW_VAL          170U
#define SBUS_DEFAULT_DEADBAND 10U
#define BUZZER_FREQ_MIN_HZ    1.0f
#define BUZZER_FREQ_MAX_HZ    10.0f
#define BUZZER_ACTIVE_DUTY    50.0f
#define RX_RING_SIZE          128U
/* USER CODE END PD */
  
/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
PWM4CH_Bus pwm_bus;
PWM4CH_Device pwm_dev;
static SBUS_Data_t rc;

static float pwm_frequency = PWM_DEFAULT_FREQ_HZ;
static float ramp_step = PWM_RAMP_UP_STEP;
static float ramp_down_step = PWM_RAMP_DOWN_STEP;
static uint32_t ramp_interval_ms = PWM_RAMP_INTERVAL;
static uint32_t sbus_deadband = SBUS_DEFAULT_DEADBAND;
static uint8_t manual_mode = 0U;
static uint8_t power_enable = 1U;
static float manual_duty = 0.0f;
static float min_duty = 0.0f;
static float max_duty = 100.0f;
static float current_duty[PWM4CH_CHANNELS] = {0.0f, 0.0f, 0.0f, 0.0f};
static float current_freq_ch4 = BUZZER_FREQ_MIN_HZ;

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
/* USER CODE BEGIN PFP */
static void Debug_Print(const char *msg);
static void Print_Frame(const char *name, uint8_t *frame, uint16_t len);
static void PWM_Set_Duty(uint8_t ch, float freq, float duty);
static void PWM_Step_To_Duty(uint8_t ch, float freq, float *cur_duty, float target_duty);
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

    Debug_Print("\r\n--------------------------------\r\n");
    Debug_Print("PWM WRITE REQUEST\r\n");

    {
        uint32_t freq_x100 = (uint32_t)(freq * 100.0f + 0.5f);
        uint32_t duty_x100 = (uint32_t)(duty * 100.0f + 0.5f);

        snprintf(msg, sizeof(msg),
                 "Channel: CH%u\r\nFrequency argument: %lu.%02lu Hz\r\nDuty: %lu.%02lu %%\r\n",
                 (unsigned int)ch,
                 (unsigned long)(freq_x100 / 100U),
                 (unsigned long)(freq_x100 % 100U),
                 (unsigned long)(duty_x100 / 100U),
                 (unsigned long)(duty_x100 % 100U));
        Debug_Print(msg);
    }

    /* Write channel with configured frequency and duty. */
    status = pwm_dev.write_channel(
        &pwm_dev,
        &pwm_bus,
        ch,
        freq,
        duty
    );

    snprintf(msg, sizeof(msg), "PWM WRITE STATUS: %d\r\n", (int)status);
    Debug_Print(msg);

    Print_Frame("WRITE TX: ", pwm_dev.tx, pwm_dev.tx_len);
    Print_Frame("WRITE RX: ", pwm_dev.rx, pwm_dev.rx_len);

    if (status != PWM4CH_OK)
    {
        Debug_Print("PWM WRITE FAILED\r\n");
        Debug_Print("Check RS485 wiring, slave ID and baud rate.\r\n");
        Debug_Print("--------------------------------\r\n");
        return;
    }

    Debug_Print("PWM WRITE SUCCESS\r\n");

    /* Read back channel settings. */
    Debug_Print("\r\nPWM READ REQUEST\r\n");

    status = pwm_dev.read_channel(
        &pwm_dev,
        &pwm_bus,
        ch
    );

    snprintf(msg, sizeof(msg), "PWM READ STATUS: %d\r\n", (int)status);
    Debug_Print(msg);

    Print_Frame("READ TX: ", pwm_dev.tx, pwm_dev.tx_len);
    Print_Frame("READ RX: ", pwm_dev.rx, pwm_dev.rx_len);

    if (status == PWM4CH_OK)
    {
        uint32_t freq_x100 =
            (uint32_t)(pwm_dev.channel[ch - 1U].frequency_hz * 100.0f + 0.5f);
        int duty_x100 =
            (int)(pwm_dev.channel[ch - 1U].duty_percent * 100.0f + 0.5f);

        snprintf(msg, sizeof(msg),
                 "\r\nREADBACK SUCCESS\r\n"
                 "CH%u FREQUENCY: %lu.%02lu Hz\r\n"
                 "CH%u DUTY: %d.%02d %%\r\n",
                 (unsigned int)ch,
                 (unsigned long)(freq_x100 / 100U),
                 (unsigned long)(freq_x100 % 100U),
                 (unsigned int)ch,
                 duty_x100 / 100,
                 duty_x100 % 100);

        Debug_Print(msg);
    }
    else
    {
        Debug_Print("PWM READ FAILED\r\n");
    }

    Debug_Print("--------------------------------\r\n");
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
    char resp[180];

    if (strncmp(line, "FREQ=", 5) == 0)
    {
        float val = strtof(line + 5, NULL);
        if (val >= 1.0f && val <= 20000.0f)
        {
            pwm_frequency = val;
            for (uint8_t i = 0U; i < PWM4CH_CHANNELS; i++)
            {
                float ch_freq = (i == 3U) ? current_freq_ch4 : pwm_frequency;
                PWM_Set_Duty(pwm_map[i].pwm_ch, ch_freq, current_duty[i]);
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
            manual_duty = val;
            manual_mode = 1U;
            uint32_t d_x100 = (uint32_t)(manual_duty * 100.0f + 0.5f);
            snprintf(resp, sizeof(resp), "OK DUTY=%lu.%02lu MODE=MANUAL\r\n",
                     (unsigned long)(d_x100 / 100U), (unsigned long)(d_x100 % 100U));
            Debug_Print(resp);
        }
        else
        {
            Debug_Print("ERR DUTY range 0..100\r\n");
        }
    }
    else if (strcmp(line, "MODE=SBUS") == 0)
    {
        manual_mode = 0U;
        Debug_Print("OK MODE=SBUS\r\n");
    }
    else if (strcmp(line, "MODE=MANUAL") == 0)
    {
        uint32_t d_x100 = (uint32_t)(manual_duty * 100.0f + 0.5f);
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
    else if (strcmp(line, "POWER=ON") == 0)
    {
        HAL_GPIO_WritePin(POWER_EA_GPIO_Port, POWER_EA_Pin, GPIO_PIN_SET);
        power_enable = 1U;
        Debug_Print("OK POWER=ON\r\n");
    }
    else if (strcmp(line, "POWER=OFF") == 0)
    {
        HAL_GPIO_WritePin(POWER_EA_GPIO_Port, POWER_EA_Pin, GPIO_PIN_RESET);
        power_enable = 0U;
        Debug_Print("OK POWER=OFF\r\n");
    }
    else if (strcmp(line, "GET") == 0)
    {
        uint32_t f_x100 = (uint32_t)(pwm_frequency * 100.0f + 0.5f);
        uint32_t s_x100 = (uint32_t)(ramp_step * 100.0f + 0.5f);
        uint32_t md_x100 = (uint32_t)(manual_duty * 100.0f + 0.5f);
        uint32_t mn_x100 = (uint32_t)(min_duty * 100.0f + 0.5f);
        uint32_t mx_x100 = (uint32_t)(max_duty * 100.0f + 0.5f);
        snprintf(resp, sizeof(resp),
                 "CFG FREQ=%lu.%02lu STEP=%lu.%02lu INTERVAL=%lu DEADBAND=%lu MODE=%s MANUAL_DUTY=%lu.%02lu MIN_DUTY=%lu.%02lu MAX_DUTY=%lu.%02lu POWER=%s\r\n",
                 (unsigned long)(f_x100 / 100U), (unsigned long)(f_x100 % 100U),
                 (unsigned long)(s_x100 / 100U), (unsigned long)(s_x100 % 100U),
                 (unsigned long)ramp_interval_ms,
                 (unsigned long)sbus_deadband,
                 manual_mode ? "MANUAL" : "SBUS",
                 (unsigned long)(md_x100 / 100U), (unsigned long)(md_x100 % 100U),
                 (unsigned long)(mn_x100 / 100U), (unsigned long)(mn_x100 % 100U),
                 (unsigned long)(mx_x100 / 100U), (unsigned long)(mx_x100 % 100U),
                 power_enable ? "ON" : "OFF");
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
  uint16_t raw_sbus[PWM4CH_CHANNELS] = {
      SBUS_CENTER_VAL, SBUS_CENTER_VAL, SBUS_CENTER_VAL, SBUS_CENTER_VAL
  };
  uint16_t stable_sbus[PWM4CH_CHANNELS] = {
      SBUS_CENTER_VAL, SBUS_CENTER_VAL, SBUS_CENTER_VAL, SBUS_CENTER_VAL
  };
  uint8_t sbus_init[PWM4CH_CHANNELS] = {0U, 0U, 0U, 0U};
  float target_duty[PWM4CH_CHANNELS] = {0.0f, 0.0f, 0.0f, 0.0f};
  float target_freq_ch4 = BUZZER_FREQ_MIN_HZ;
  uint32_t last_tick = 0;
  char msg[224];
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
  /* USER CODE BEGIN 2 */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET);
    /* Initialize RS485 Modbus bus - same settings as working code. */
    PWM4CH_BusInit(
        &pwm_bus,
        &huart1,
        RS485_DE_RE_GPIO_Port,
        RS485_DE_RE_Pin,
        GPIO_PIN_SET,
        300
    );

    /* Initialize PWM device with Modbus slave address 1. */
    PWM4CH_Init(&pwm_dev, 1);

    /* Start SBUS reception on USART3 (PC11). */
    SBUS_Init();

    Debug_Print("\r\n\r\n");
    Debug_Print("========================================\r\n");
    Debug_Print(" WAVESHARE MODBUS RTU PWM 4CH CONTROL\r\n");
    Debug_Print(" STM32F446RE + AXL SBUS REMOTE\r\n");
    Debug_Print("========================================\r\n");
    Debug_Print("Modbus Slave ID : 1\r\n");
    Debug_Print("Modbus UART     : USART1 (PB6/PB7, 9600 8N1)\r\n");
    Debug_Print("SBUS UART       : USART3 (PC11 RX, 100000 9E2)\r\n");
    Debug_Print("SBUS->PWM CH1   : CH2 (1000-170  -> 0-100%)\r\n");
    Debug_Print("SBUS->PWM CH2   : CH2 (1000-1811 -> 0-100%)\r\n");
    Debug_Print("SBUS->PWM CH3   : CH4 (1000-1811 -> 0-100%)\r\n");
    Debug_Print("SBUS->PWM CH4   : CH4 (1000-170  -> 0-100%)\r\n");
    Debug_Print("PWM Channels    : CH1..CH4\r\n");
    Debug_Print("PWM Frequency   : 250 Hz\r\n");
    Debug_Print("PWM Duty Range  : 0-100 %\r\n");
    Debug_Print("Ramp Up / Down  : 5.0% / 20.0% per 50 ms\r\n");
    Debug_Print("========================================\r\n");

    Debug_Print("Setting initial PWM CH1..CH4 duty to 0%.\r\n");
    for (uint8_t i = 0U; i < PWM4CH_CHANNELS; i++)
    {
      float ch_freq = (i == 3U) ? current_freq_ch4 : pwm_frequency;
      PWM_Set_Duty(pwm_map[i].pwm_ch, ch_freq, 0.0f);
      current_duty[i] = 0.0f;
    }

    /* Enable USART2 RX interrupt for live GUI commands. */
    HAL_NVIC_SetPriority(USART2_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    HAL_UART_Receive_IT(&huart2, &uart2_rx_byte, 1);

    Debug_Print("AXL SBUS remote control is active.\r\n");
    HAL_Delay(500);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_SET);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* Process any incoming GUI commands immediately. */
    Serial_Process_Commands();

    if ((HAL_GetTick() - last_tick) < ramp_interval_ms)
    {
      continue;
    }
    last_tick = HAL_GetTick();

    /* Read latest SBUS frame from AXL receiver. */
    SBUS_GetData(&rc);

    for (uint8_t i = 0U; i < PWM4CH_CHANNELS; i++)
    {
      const PWM_ChannelMap_t *m = &pwm_map[i];
      uint16_t min_v = (m->zero_val < m->full_val) ? m->zero_val : m->full_val;
      uint16_t max_v = (m->zero_val > m->full_val) ? m->zero_val : m->full_val;

      if (rc.valid && !rc.failsafe)
      {
        raw_sbus[i] = SBUS_Filter_Channel(
            rc.channel[m->sbus_idx],
            min_v, max_v,
            &stable_sbus[i], &sbus_init[i]);
      }

      if (manual_mode)
      {
        target_duty[i] = manual_duty;
        if (i == 3U)
        {
          target_freq_ch4 = BUZZER_FREQ_MIN_HZ;
        }
      }
      else if (!rc.valid || rc.failsafe)
      {
        /* Failsafe / signal lost: command 0% duty on all channels for safety. */
        target_duty[i] = 0.0f;
        if (i == 3U)
        {
          target_freq_ch4 = BUZZER_FREQ_MIN_HZ;
        }
      }
      else if (i == 3U)
      {
        /* PWM CH4 (Buzzer): SBUS CH4 1000..170 sweeps tone 250..2000 Hz at 50% duty. */
        if (stable_sbus[3] >= SBUS_CENTER_VAL)
        {
          target_duty[3] = 0.0f;
          target_freq_ch4 = BUZZER_FREQ_MIN_HZ;
        }
        else
        {
          float span = (float)(SBUS_CENTER_VAL - SBUS_LOW_VAL);
          float frac = (float)(SBUS_CENTER_VAL - stable_sbus[3]) / span;
          float freq = BUZZER_FREQ_MIN_HZ + frac * (BUZZER_FREQ_MAX_HZ - BUZZER_FREQ_MIN_HZ);
          target_freq_ch4 = (float)((uint32_t)(freq + 0.5f));
          target_duty[3] = BUZZER_ACTIVE_DUTY;
        }
      }
      else
      {
        uint16_t dist = (m->zero_val < m->full_val)
                            ? (stable_sbus[i] - m->zero_val)
                            : (m->zero_val - stable_sbus[i]);
        float span = (float)(max_v - min_v);
        float mapped = min_duty + (((float)dist * (max_duty - min_duty)) / span);
        target_duty[i] = (float)((uint32_t)(mapped * 10.0f + 0.5f)) / 10.0f;
      }
    }

    /* Emit machine-readable status for the serial monitor. */
    {
      uint32_t frq_x100 = (uint32_t)(pwm_frequency * 100.0f + 0.5f);
      snprintf(msg, sizeof(msg),
               "STAT CH2=%u CH4=%u VALID=%u FAILSAFE=%u "
               "CUR1=%lu.%02lu CUR2=%lu.%02lu CUR3=%lu.%02lu CH4_FREQ=%lu CH4_DUTY=%lu.%02lu FREQ=%lu.%02lu\r\n",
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
               (unsigned long)((uint32_t)(current_freq_ch4 + 0.5f)),
               (unsigned long)((uint32_t)(current_duty[3] * 100.0f + 0.5f) / 100U),
               (unsigned long)((uint32_t)(current_duty[3] * 100.0f + 0.5f) % 100U),
               (unsigned long)(frq_x100 / 100U), (unsigned long)(frq_x100 % 100U));
      Debug_Print(msg);
    }

    /* Step CH1..CH3 toward their latest target duties. */
    for (uint8_t i = 0U; i < 3U; i++)
    {
      if (target_duty[i] != current_duty[i])
      {
        PWM_Step_To_Duty(pwm_map[i].pwm_ch, pwm_frequency, &current_duty[i], target_duty[i]);
      }
    }

    /* Update CH4 buzzer frequency/duty immediately when changed. */
    if (target_freq_ch4 != current_freq_ch4 || target_duty[3] != current_duty[3])
    {
      PWM_Set_Duty(4U, target_freq_ch4, target_duty[3]);
      current_freq_ch4 = target_freq_ch4;
      current_duty[3] = target_duty[3];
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
  * @brief USART3 Initialization Function (SBUS Receiver on PC11)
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
  HAL_GPIO_WritePin(POWER_EA_GPIO_Port, POWER_EA_Pin, GPIO_PIN_RESET);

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

  /*Configure GPIO pin : POWER_EA_Pin */
  GPIO_InitStruct.Pin = POWER_EA_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(POWER_EA_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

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
