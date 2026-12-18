# Servo Control

![Servo Control](..\img\servo_control.jpg)

A 3-channel SG90 servo controller for the InspireRV board.

![Servo Control2](..\img\servo_control2.jpg)

> The breadboard is only used to share the power and ground. The battery box is 4x AAA (6V). Servo are SG90. The data line are directly connected through male to male jumpers to (R0, R1, L0).

## Hardware Pinout

| Channel | Board Pin | MCU Pin | PWM Timer | Direction |
| :--- | :--- | :--- | :--- | :--- |
| **Servo 0** | `R0` | `PC6` | `TIM1_CH1` (Remap 1) | Normal (`slot_pos`) |
| **Servo 1** | `R1` | `PC7` | `TIM1_CH2` (Remap 1) | Reversed (`slot_pos_for_reverse`) |
| **Servo 2** | `L0` | `PC5` | `TIM2_CH1` (Remap 1) | Normal (`slot_pos`) |

## Controls

### Matrix Button Grid (Rows 1–3)
Each row of 8 buttons directly sets the corresponding servo to slots `0..7` (left-to-right, reversed indexing):
- **Row 1 (Buttons 8–15):** Servo 0 (`s0_slot = 15 - m_btn`)
- **Row 2 (Buttons 16–23):** Servo 1 (`s1_slot = 23 - m_btn`)
- **Row 3 (Buttons 24–31):** Servo 2 (`s2_slot = 31 - m_btn`)

### Joypad Panel
- **JOY 1 / JOY 3:** Servo 0 step down / up
- **JOY 6 / JOY 4:** Servo 1 step down / up
- **JOY 7 / JOY 9:** Servo 2 step down / up
- **JOY 5:** Reset all 3 servos to default slot `4`

## LED Display
- **Row 0 (LEDs 0–2):** Channel status indicators (Cyan = Servo 0, Green = Servo 1, Orange = Servo 2)
- **Rows 1–3:** 8-step visual light bars filling left-to-right for each servo's current slot (`0..7`)

## Slot Positions (`0..7`)

| Slot | Normal (`slot_pos`) | Reverse (`slot_pos_for_reverse`) |
| :---: | :---: | :---: |
| **0** | `36` | `244` |
| **1** | `67` | `213` |
| **2** | `99` | `183` |
| **3** | `130` | `152` |
| **4** (default) | `161` | `122` |
| **5** | `192` | `91` |
| **6** | `224` | `61` |
| **7** | `255` | `30` |

## Build & Flash
Run `make` inside `servo_control/` (or from the repository root).
