# InspireRV CH32V003 Servo Control

> Also called, Inspire AI parameters

This project runs on the **CH32V003** RISC-V microcontroller for the InspireRV computer servo control board, driving multiple SG90 servos via hardware PWM and controlling WS2812B LED matrices and ADC button pads.

> This repo basically add a servo control driver (i.e. [servo_driver.h](./ch32v003fun/servo_driver.h)) and a firmware to control the [3 servo motors hardware](./servo_control/README.md) 

---

## Hardware Pin Mappings & 100% Hardware PWM Architecture

All three servos are driven using **pure hardware PWM** timers by combining **TIM1 (Output Set 1)** and **TIM2 (Output Set 1)**:

| InspireRV Label | MCU Port / Pin | PWM Peripheral | Description |
| :--- | :--- | :--- | :--- |
| **R0** | **PC6** | `SERVO_PWM_TIM1_CH1` | Servo 0 (Hardware TIM1 Channel 1) |
| **R1** | **PC7** | `SERVO_PWM_TIM1_CH2` | Servo 1 (Hardware TIM1 Channel 2) |
| **L0** | **PA1** | GPIO / General | Auxiliary Pin / GPIO |
| **L1** | **PC5** | `SERVO_PWM_TIM2_CH1` | Servo 2 (Hardware TIM2 Channel 1) |
| **LEDs** | **PA2** | GPIO (Bit-bang) | WS2812B LED Matrix Data Line |
| **Pad ADC** | **PC4** (`GPIO_Ain2_C4`) | ADC Channel | Joypad / Button Matrix Input |
| **Upper ADC** | **PD2** (`GPIO_Ain3_D2`) | ADC Channel | Matrix Upper Half Buttons |
| **Lower ADC** | **PD3** (`GPIO_Ain4_D3`) | ADC Channel | Matrix Lower Half Buttons |

---

## User-Side Remap Configuration (`servo_init`)

Timer remap settings are not hardcoded in the driver. Instead, the remap set (`0..3`) is passed explicitly from the user side (`servo_control.c`) during servo initialization:

```c
// Example user-side initialization with explicit remap set parameter:
// servo_init(gpio_pin, pwm_mode, initial_pos, remap_set)
s0 = servo_init(R0, SERVO_PWM_TIM1_CH1, slot_pos[s0_slot], 1); // TIM1 Remap Set 1
s1 = servo_init(R1, SERVO_PWM_TIM1_CH2, slot_pos[s1_slot], 1); // TIM1 Remap Set 1
s2 = servo_init(L1, SERVO_PWM_TIM2_CH1, slot_pos[s2_slot], 2); // TIM2 Remap Set 2, this just shows that you can use different remap sets for different timers, but all channels on the same timer must use the same remap set.
```

> [!IMPORTANT]
> **CRITICAL HARDWARE WARNING:** 
> Each timer block on the CH32V003 (e.g., TIM1 or TIM2) has **only one global remap register field** (`TIM1_REMAP` / `TIM2_REMAP` in `AFIO->PCFR1`) that is shared across all channels of that timer. 
> 
> * **Trying to set different remaps for the same timer won't help.** If you configure Channel 1 with Remap Set 1 and later initialize Channel 2 with Remap Set 3 on the same timer, the second initialization will overwrite the global register, breaking Channel 1's pin routing. All channels on the same timer must use the exact same remap set.

---

## CH32V003 Timer Remap Tables (`AFIO->PCFR1`)

### 1. TIM1 Remap Table (Used for `R0` & `R1`)
* **Active Setting:** `GPIO_tim1_output_set_1` (`TIM1_REMAP = 0b01`)

| TIM1 Remap Set (`TIM1_REMAP[1:0]`) | CH1 | CH2 | CH3 | CH4 |
| :--- | :--- | :--- | :--- | :--- |
| **Set 0** (`00` - No Remap) | `PA6` | `PA7` | `PB0` | `PB1` |
| **Set 1** (`01` - **Partial Remap 1**) | **`PC6`** (`R0`) | **`PC7`** (`R1`) | `PC0` | `PD3` |
| **Set 2** (`10` - Partial Remap 2) | `PA6` | `PA7` | `PB0` | `PB1` |
| **Set 3** (`11` - Full Remap) | `PC4` | `PC7` | `PC5` | `PD4` |

### 2. TIM2 Remap Table (Used for `L0`)
* **Active Setting:** `GPIO_tim2_output_set_1` (`TIM2_REMAP = 0b01`)

| TIM2 Remap Set (`TIM2_REMAP[1:0]`) | CH1 | CH2 | CH3 | CH4 |
| :--- | :--- | :--- | :--- | :--- |
| **Set 0** (`00` - No Remap) | `PA0` | `PA1` | `PA2` | `PA3` |
| **Set 1** (`01` - **Partial Remap 1**) | **`PC5`** (`L1`) | `PC2` | `PD2` | `PC1` |
| **Set 2** (`10` - Partial Remap 2) | `PA1` | `PD3` | `PC0` | `PD7` |
| **Set 3** (`11` - Full Remap) | `PA15` | `PB3` | `PA2` | `PA3` |

---

## SG90 Servo Specifications
* **PWM Frequency:** 50 Hz (20 ms frame period)
* **Pulse Width Range:** 
  * `500 µs` = 0° (Position 0)
  * `1450 µs` = 90° (Center)
  * `2400 µs` = 180° (Position 255)


# Reference
1. [Old InspireRV firmware repo](https://github.com/alex-tong-aff/inspireRV)
2. [Related: New InspireRV repo with new emulator](https://github.com/aiden-llama/InspireLab.RV-Emulator)
