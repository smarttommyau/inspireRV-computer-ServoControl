# InspireRV Servo Control with OLED Insights

An embedded CH32V003 application that combines 3x SG90 Servo PWM motor control, 8x8 WS2812B matrix touch button controls, fixed-point AI Neuron calculations (from `neuron.h`), and real-time OLED metrics display insights on a SH1106 128x64 display.

---

## 1. Features

- **3 SG90 Servos Mapped to AI Neuron Parameters:**
  - **Servo 0 (PC6 / TIM1_CH1):** Weight $w_1$ (range $-1.000$ to $+1.000$)
  - **Servo 1 (PC7 / TIM1_CH2):** Weight $w_2$ (range $-1.000$ to $+1.000$)
  - **Servo 2 (PC5 / TIM2_CH1):** Bias $b$ (range $-1.000$ to $+1.000$)
- **Touch Screen Matrix Controls (8x8 Buttons & WS2812B Light Bars):**
  - **Row 1 (Buttons 8..15):** Set Servo 0 ($w_1$) slot position (0..7)
  - **Row 2 (Buttons 16..23):** Set Servo 1 ($w_2$) slot position (0..7)
  - **Row 3 (Buttons 24..31):** Set Servo 2 ($b$) slot position (0..7)
  - **Row 4 (Buttons 32..39): NEW OLED METRICS TABLE CONTROL ROW!**
    - **Col 0 (Button 32):** Select OLED Table Mode 0 (*Neuron Overview*)
    - **Col 1 (Button 33):** Select OLED Table Mode 1 (*Weight 1 Details*)
    - **Col 2 (Button 34):** Select OLED Table Mode 2 (*Weight 2 Details*)
    - **Col 3 (Button 35):** Select OLED Table Mode 3 (*Plane & Corners*)
    - **Col 4 (Button 36):** Select OLED Table Mode 4 (*All Metrics*)
    - **Col 5 (Button 37):** Toggle Input $x_1$ (ON / OFF)
    - **Col 6 (Button 38):** Toggle Input $x_2$ (ON / OFF)
    - **Col 7 (Button 39):** Reset All Servos, Inputs, and OLED View
- **OLED Display Insights (SH1106 128x64 I2C):**
  - Real-time display of calculated pre-activation $z = w_1 x_1 + w_2 x_2 + b$, classification status (`TRUE` / `FALSE`), line values, 2D slope angles, and 3D plane corner heights ($z_{00}, z_{10}, z_{01}, z_{11}$).

---

## 2. OLED Table Modes

| Mode | Table Name | Information Displayed |
| :---: | :--- | :--- |
| **0** | **Neuron Overview** | $w_1, w_2, b$, $x_1, x_2$ state, $z$ pre-activation, and result `[TRUE]`/`[FALSE]` |
| **1** | **Weight 1 ($w_1$)** | $w_1$ value, angle (deg), $x_1$ state, $w_1 \cdot 0 + b$, $w_1 \cdot 1 + b$ |
| **2** | **Weight 2 ($w_2$)** | $w_2$ value, angle (deg), $x_2$ state, $w_2 \cdot 0 + b$, $w_2 \cdot 1 + b$ |
| **3** | **Plane & Corners** | Corner heights $z(0,0), z(1,0), z(0,1), z(1,1)$, active point $z$, result |
| **4** | **All Metrics** | Complete parameter summary and plane split polygon counts |

---

## 3. How to Build (WSL)

To build the project under WSL using the RISC-V xPack toolchain:

```bash
wsl bash -c "export PATH=/opt/xpack/xpack-riscv-none-elf-gcc-15.2.0-1/bin:\$PATH && make -C servo_control_with_oled_insights"
```

Outputs created in `servo_control_with_oled_insights/`:
- `servo_control_with_oled_insights.bin`
- `servo_control_with_oled_insights.hex`
- `servo_control_with_oled_insights.elf`
