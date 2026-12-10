# Aerowash_WS

## What This Project Does

This project uses an **STM32F446RE** microcontroller as a bridge between an **AXL SBUS RC joystick receiver** and a **Waveshare Modbus RTU 4-Channel PWM** module (plus a Python desktop GUI over USB/UART for live tuning and manual override).

It reads joystick stick positions from the RC receiver, applies deadband and smooth ramping, and sends Modbus RTU commands over RS485 to drive 4 independent PWM outputs (e.g., proportional valves/actuators on CH1–CH3 and a buzzer/alert on CH4).

---

## Channel Ranges & Joystick Mapping

The SBUS receiver outputs 11-bit channel values with a center (neutral) value of **`1000`**, minimum **`170`**, and maximum **`1811`** (default deadband: **`±10` counts**).

| Joystick Axis (SBUS) | Stick Movement / Range | Target PWM Output | Output Range | Default Frequency |
| :--- | :--- | :--- | :--- | :--- |
| **Right Stick Vertical** (`SBUS CH2`) | Center (`1000`) → Down (`170`) | **PWM CH1** | `0%` → `100%` duty *(scaled to `MIN_DUTY`–`MAX_DUTY`)* | `250 Hz` |
| **Right Stick Vertical** (`SBUS CH2`) | Center (`1000`) → Up (`1811`) | **PWM CH2** | `0%` → `100%` duty *(scaled to `MIN_DUTY`–`MAX_DUTY`)* | `250 Hz` |
| **Left Stick Horizontal** (`SBUS CH4`) | Center (`1000`) → Right (`1811`) | **PWM CH3** | `0%` → `100%` duty *(scaled to `MIN_DUTY`–`MAX_DUTY`)* | `250 Hz` |
| **Left Stick Horizontal** (`SBUS CH4`) | Center (`1000`) → Left (`170`) | **PWM CH4 (Buzzer)** | `50%` duty (on) / `0%` (at center/right) | `1 Hz` → `10 Hz` sweep |

> **Note:** At neutral (`1000`, within deadband), all 4 PWM channels target `0%` duty. Moving a stick in one direction drives only that direction's channel while the opposite channel remains at `0%`.

---

## What Happens When You Move the Joystick

Every **`50 ms`** (`PWM_RAMP_INTERVAL`), the STM32 runs the following pipeline:

1. **SBUS Frame Reception (`USART3`, `100000` baud, `9E2`):**
   - `SBUS_Init()` / `SBUS_ProcessByte()` receives 25-byte SBUS frames from the AXL receiver and decodes all 16 channels plus `valid` and `failsafe` flags.
   - If no valid frame arrives within **`100 ms`** (`SBUS_TIMEOUT_MS`), the receiver is marked invalid.

2. **Failsafe & Mode Check:**
   - **Manual Mode (`MODE=MANUAL`):** Ignores the joystick and sets all channels to `manual_duty` (CH4 frequency `1 Hz`).
   - **Signal Lost / Failsafe (`!valid` or `failsafe`):** Forces target duty to **`0%`** on all 4 channels for safety.
   - **SBUS Mode (`MODE=SBUS`, default):** Proceeds to filter and map the active stick values.

3. **Clamping & Deadband Filtering (`SBUS_Filter_Channel`):**
   - Clamps raw SBUS values to the channel's active `[min, max]` range (`170..1000` or `1000..1811`).
   - Applies deadband hysteresis (default **`10` counts**) so small stick jitter near center or full throw does not cause hunting.

4. **Duty / Frequency Calculation:**
   - **PWM CH1–CH3:** Maps stick travel linearly from `0` to full throw into `[MIN_DUTY, MAX_DUTY]` (default `0.0%`–`100.0%`, rounded to `0.1%`).
   - **PWM CH4 (Buzzer):** When `SBUS CH4 < 1000`, sets duty to **`50.0%`** and sweeps frequency linearly from **`1 Hz`** to **`10 Hz`**; when `>= 1000`, sets duty to `0%` and frequency to `1 Hz`.

5. **Smooth Ramp Up / Fast Ramp Down (`PWM_Step_To_Duty`):**
   - **Increasing duty (CH1–CH3):** Steps up gradually by **`+5.0%`** per `50 ms` (`STEP`) to avoid sudden pressure spikes or mechanical shock.
   - **Decreasing / releasing stick (CH1–CH3):** Steps down quickly by **`-20.0%`** per `50 ms` (`PWM_RAMP_DOWN_STEP`) for fast shutoff.
   - **PWM CH4:** Updates immediately whenever target frequency or duty changes.

6. **Modbus RTU Transmission (`USART1`, `9600` baud, `8N1`, RS485):**
   - Only when a channel's duty/frequency actually changes, the STM32 sends a Modbus RTU write frame to **Slave ID `1`** via `PWM4CH_WriteChannel`, reads back the channel state to verify, and logs the TX/RX frames + `STAT` telemetry to `USART2` (`115200` baud).

---

## Hardware Connections

| Interface | Pins | Settings | Connected Device |
| :--- | :--- | :--- | :--- |
| **USART1 (RS485)** | `PB6` (TX), `PB7` (RX), `RS485_DE_RE` | `9600` baud, `8N1` | Waveshare Modbus RTU PWM 4CH (Slave ID `1`) |
| **USART2 (USB/GUI)** | `PA2` (TX), `PA3` (RX) | `115200` baud, `8N1` | PC Serial Monitor / Python Control GUI |
| **USART3 (SBUS)** | `PC11` (RX) | `100000` baud, `9E2` | AXL SBUS Receiver (externally inverted) |
| **GPIO** | `POWER_EA`, `PC0` | Digital Out | Power enable (`POWER=ON/OFF`) & status pin |

---

## What You Need to Do (Setup & Usage)

1. **Flash & Power the System:**
   - Build and flash the STM32CubeIDE project (`STM32_adc.ioc`) to the **STM32F446RE**.
   - On boot, the STM32 sets all 4 PWM channels to `0%` duty and enters **SBUS mode**.
   - Make sure the RC transmitter is powered on and bound; otherwise, failsafe holds all outputs at `0%`.

2. **Tune Parameters for Your Valves / Actuators:**
   - Use the Python GUI (`python3 pwm_control_gui.py`) or a serial terminal at `115200` baud (`USART2`) to adjust:
     - `FREQ=<1..20000>` — e.g., `200–250 Hz` for proportional solenoid coils, or `1000–2000 Hz` for 0–10 V RC-filtered inputs (see [`prefered values.txt`](prefered%20values.txt)).
     - `MIN_DUTY` / `MAX_DUTY` — e.g., `0.0%` to `83.3%` to cap a 12 V supply at 10 V.
     - `STEP` / `INTERVAL` / `DEADBAND` — adjust ramp smoothness and stick deadband.
     - `MODE=MANUAL` + `DUTY=<0..100>` — test outputs without the joystick, or `MODE=SBUS` to return to RC control.
     - `POWER=ON` / `POWER=OFF` — toggle the `POWER_EA` output pin.

3. **Items to Check in the Code:**
   - **GUI Telemetry Sync:** [`pwm_control_gui.py`](pwm_control_gui.py) currently parses single-channel `STAT` lines, whereas [`Core/Src/main.c`](Core/Src/main.c) outputs multi-channel `STAT CH2=... CH4=... VALID=... FAILSAFE=... CUR1=... CUR2=... CUR3=... CH4_FREQ=... CH4_DUTY=... FREQ=...`. Update `STAT_RE` in `pwm_control_gui.py` if you want live multi-channel readouts in the GUI.
   - **CH4 Buzzer Frequency:** `BUZZER_FREQ_MIN_HZ` and `BUZZER_FREQ_MAX_HZ` in [`Core/Src/main.c`](Core/Src/main.c) are currently `1.0f–10.0f` Hz (while the comment mentions `250–2000` Hz). Adjust those constants if your buzzer expects an audible frequency range.
