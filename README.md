# Aerowash_WS

## What This Project Does

This project uses an **STM32F446RE** microcontroller as a bridge between an **AXL SBUS RC joystick receiver**, a **Waveshare Modbus RTU 4-Channel PWM** module (Slave ID `1`), and a **Waveshare Industrial Modbus RTU 8-ch Relay Module (D)** (Slave ID `2`, Relay CH1 controlling MOSFET board power), plus a Python desktop GUI over USB/UART.

It reads joystick stick positions from the RC receiver, applies deadband and smooth ramping, and sends Modbus RTU commands over RS485 to drive 4 independent PWM outputs (e.g., proportional valves/actuators on CH1–CH4).

---

## Channel Ranges & Joystick Mapping

The SBUS receiver outputs 11-bit channel values with a center (neutral) value of **`1000`**, minimum **`170`**, and maximum **`1811`** (default deadband: **`±10` counts**).

| Joystick Axis (SBUS) | Stick Movement / Range | Target PWM Output | Output Range | Default Frequency |
| :--- | :--- | :--- | :--- | :--- |
| **Right Stick Vertical** (`SBUS CH2`) | Center (`1000`) → Down (`170`) | **PWM CH1** | `0%` → `100%` duty *(scaled to `MIN_DUTY`–`MAX_DUTY`)* | `250 Hz` |
| **Right Stick Vertical** (`SBUS CH2`) | Center (`1000`) → Up (`1811`) | **PWM CH2** | `0%` → `100%` duty *(scaled to `MIN_DUTY`–`MAX_DUTY`)* | `250 Hz` |
| **Left Stick Horizontal** (`SBUS CH4`) | Center (`1000`) → Right (`1811`) | **PWM CH3** | `0%` → `100%` duty *(scaled to `MIN_DUTY`–`MAX_DUTY`)* | `250 Hz` |
| **Left Stick Horizontal** (`SBUS CH4`) | Center (`1000`) → Left (`170`) | **PWM CH4** | `0%` → `100%` duty *(scaled to `MIN_DUTY`–`MAX_DUTY`)* | `250 Hz` |

> **Note:** At neutral (`1000`, within deadband), all 4 PWM channels target `0%` duty. Moving a stick in one direction drives only that direction's channel while the opposite channel remains at `0%`.

---

## What Happens When You Move the Joystick

Every **`50 ms`** (`PWM_RAMP_INTERVAL`), the STM32 runs the following pipeline:

1. **SBUS Frame Reception (`USART3`, `100000` baud, `9E2`):**
   - `SBUS_Init()` / `SBUS_ProcessByte()` receives 25-byte SBUS frames from the AXL receiver and decodes all 16 channels plus `valid` and `failsafe` flags.
   - If no valid frame arrives within **`100 ms`** (`SBUS_TIMEOUT_MS`), the receiver is marked invalid.

2. **Failsafe & Mode Check:**
   - **Manual Mode (`MODE=MANUAL`):** Ignores the joystick and sets all channels to `manual_duty`.
   - **Signal Lost / Failsafe (`!valid` or `failsafe`):** Forces target duty to **`0%`** on all 4 channels for safety.
   - **SBUS Mode (`MODE=SBUS`, default):** Proceeds to filter and map the active stick values.

3. **Clamping & Deadband Filtering (`SBUS_Filter_Channel`):**
   - Clamps raw SBUS values to the channel's active `[min, max]` range (`170..1000` or `1000..1811`).
   - Applies deadband hysteresis (default **`10` counts**) so small stick jitter near center or full throw does not cause hunting.

4. **Duty Calculation:**
   - **PWM CH1–CH4:** Maps stick travel linearly from `0` to full throw into `[MIN_DUTY, MAX_DUTY]` (default `0.0%`–`100.0%`, rounded to `0.1%`) at `pwm_frequency` (`250 Hz` default).

5. **Smooth Ramp Up / Fast Ramp Down (`PWM_Step_To_Duty`):**
   - **Increasing duty (CH1–CH4):** Steps up gradually by **`+5.0%`** per `50 ms` (`STEP`) to avoid sudden pressure spikes or mechanical shock.
   - **Decreasing / releasing stick (CH1–CH4):** Steps down quickly by **`-20.0%`** per `50 ms` (`PWM_RAMP_DOWN_STEP`) for fast shutoff.

6. **Modbus RTU Transmission (`USART1`, `9600` baud, `8N1`, RS485):**
   - At startup, after initializing PWM CH1–CH4 to `0%` and waiting `500 ms`, the STM32 commands **Relay CH1 ON** (Slave ID `2`) and leaves it always ON to power the MOSFET board.
   - During operation, only when a channel's duty/frequency actually changes, the STM32 sends a Modbus RTU write frame to **Slave ID `1`** via `PWM4CH_WriteChannel` and logs TX/RX frames + `STAT` telemetry to `USART2` (`115200` baud).

---

## Hardware Connections

| Interface | Pins | Settings | Connected Device |
| :--- | :--- | :--- | :--- |
| **USART1 (RS485)** | `PB6` (TX), `PB7` (RX), `PH1` (`RS485_DE_RE`) | `9600` baud, `8N1` | Waveshare PWM 4CH (**ID `2`**) & Relay 8CH (**ID `1`**) |
| **USART2 (USB/GUI)** | `PA2` (TX), `PA3` (RX) | `115200` baud, `8N1` | PC Serial Monitor / Python Control GUI |
| **USART3 (SBUS)** | `PC11` (RX) | `100000` baud, `9E2` | AXL SBUS Receiver (externally inverted) |
| **GPIO** | `PC0` (`CONTACTOR_Pin`) | Digital Out (starts LOW) | Main Contactor control |
| **TIM4_CH4 PWM** | `PB9` (`CURTIS_PWM_Pin`) | `1 kHz` hardware PWM (`AF2`) | Curtis 1253 `J1-3` (`PWM_J3`, via 0–5 V RC filter) |

### Relay 8CH (Slave ID `1`) Channel Map
- **CH1:** MOSFET board power supply
- **CH2:** Tower lamp **RED** (waiting for valid SBUS / Emergency Stop)
- **CH3:** Tower lamp **YELLOW** (in operation / signal lost)
- **CH4:** Tower lamp **GREEN** (armed & idle)
- **CH5:** Emergency **Buzzer** (ON only on `C1` Emergency Stop)
- **CH6:** Curtis 1253 Keyswitch **`KS_DRIVE`** (`J1-1`)

---

## What You Need to Do (Setup & Usage)

1. **Flash & Power the System:**
   - Build and flash [`Aerowash.ioc`](Aerowash.ioc) in STM32CubeIDE to the **STM32F446RE**.
   - On boot, PWM CH1–CH4 are set to `0%`, `PB9` is set to `0%`, Contactor (`PC0`) and MOSFET (`CH1`) are OFF, and Tower Lamp **RED (`CH2`)** turns ON until a valid SBUS link is received.
   - Once valid SBUS arrives: **Contactor (`PC0`) ON** → `200 ms` → **MOSFET (`CH1`) ON** → **Curtis `KS_DRIVE` (`CH6`) ON** → `PB9` set to `CURTIS_DEFAULT_DUTY` → **GREEN (`CH4`) ON**.
   - Pressing **`C1` (`SBUS CH11`)** latches **Emergency Stop** (Contactor OFF, `PB9` `0%`, PWM `0%`, `CH1` & `CH6` OFF, `RED` + `Buzzer` ON) until MCU reset.

2. **STM32CubeMX (`Aerowash.ioc`) Note for Future Regenerations:**
   - `PC0` (`CONTACTOR_Pin`) and `PB9` (`TIM4_CH4` PWM) are currently initialized inside `USER CODE` blocks in [`Core/Src/main.c`](Core/Src/main.c), so no `.ioc` change is required to build right now.
   - To keep `Aerowash.ioc` in sync when updating CubeMX:
     - **`PC0`:** Set as `GPIO_Output` (Label: `CONTACTOR`).
     - **`PB9` (`TIM4`):** Under **Timers → TIM4**, set **Channel4** to `PWM Generation CH4`, `Prescaler = 15`, `Counter Period (ARR) = 999` (`1 kHz` at `16 MHz` APB1), `auto-reload preload = Enable`, `Pulse = 0`.

3. **Serial Commands (`USART2`, `115200` baud):**
   - `FREQ=<1..20000>`, `STEP=<0.1..100>`, `INTERVAL=<10..5000>`, `DEADBAND=<0..500>`
   - `MIN_DUTY=<0..100>`, `MAX_DUTY=<0..100>`, `MAX_DUTY1..4=<0..100>`
   - `CURTIS=<0..100>` — set `PB9` (`TIM4_CH4`) duty live
   - `MODE=MANUAL` + `DUTY=<0..100>`, or `MODE=SBUS`, `GET`
