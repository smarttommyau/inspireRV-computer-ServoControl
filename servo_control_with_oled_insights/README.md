# InspireRV Servo Control with Graphical OLED Insights

An embedded CH32V003 application that combines 3x SG90 Servo PWM motor control, 8x8 WS2812B matrix touch button controls, fixed-point AI Neuron calculations (from `neuron.h`), and real-time graphical plots on a SH1106 128x64 OLED display.

---

## 1. Features

- **3 SG90 Servos Mapped to AI Neuron Parameters:**
  - **Servo 0 (PC6 / TIM1_CH1):** Weight $w_1$ (range $-1.000$ to $+1.000$)
  - **Servo 1 (PC7 / TIM1_CH2):** Weight $w_2$ (range $-1.000$ to $+1.000$)
  - **Servo 2 (PC5 / TIM2_CH1):** Bias $b$ (range $-1.000$ to $+1.000$)
- **Touch Screen Matrix Controls (8x8 Buttons & WS2812B Light Bars):**
  - **Row 1 (Buttons 8..15):** Set Servo 0 ($w_1$) position slot (0..7)
  - **Row 2 (Buttons 16..23):** Set Servo 1 ($w_2$) position slot (0..7)
  - **Row 3 (Buttons 24..31):** Set Servo 2 ($b$) position slot (0..7)
  - **Row 4 (Buttons 32..39): OLED METRICS GRAPH PLOT SELECTOR ROW!**
    - **Col 0 (Button 32):** Mode 0 — **Neuron Schematic Diagram & Dashboard Plot**
    - **Col 1 (Button 33):** Mode 1 — **Weight 1 ($w_1$) Line Graph Plot** ($y = w_1 \cdot x + b$)
    - **Col 2 (Button 34):** Mode 2 — **Weight 2 ($w_2$) Line Graph Plot** ($y = w_2 \cdot x + b$)
    - **Col 3 (Button 35):** Mode 3 — **2D Plane Decision Boundary Map**
    - **Col 4 (Button 36):** Mode 4 — **Corner Heights ($z_{00}, z_{10}, z_{01}, z_{11}$) Bar Chart**
    - **Col 5 (Button 37):** Toggle Input $x_1$ (ON / OFF)
    - **Col 6 (Button 38):** Toggle Input $x_2$ (ON / OFF)
    - **Col 7 (Button 39):** Reset All Servos, Inputs, and OLED View

---

## 2. OLED Graphical Views

> This is just breifly created, to 

| Mode | Plot Name | Visual Elements Drawn on SH1106 OLED |
| :---: | :--- | :--- |
| **0** | **Neuron Dashboard Diagram** | Drawn 2-input neuron schematic (input nodes $x_1, x_2$, weights $w_1, w_2$ lines, bias line, summation node $\Sigma$, output box) + parameter readout |
| **1** | **Weight 1 ($w_1$) Line Graph** | 2D plotted slope line $y = w_1 \cdot x + b$, $y=0$ reference axis, active input dot $x_1$, $w_1$ angle (deg) |
| **2** | **Weight 2 ($w_2$) Line Graph** | 2D plotted slope line $y = w_2 \cdot x + b$, $y=0$ reference axis, active input dot $x_2$, $w_2$ angle (deg) |
| **3** | **2D Plane Decision Map** | Top-down square map, plotted decision boundary line ($w_1 x_1 + w_2 x_2 + b = 0$), $z \ge 0$ hatched region, 4 corner dots, active corner highlight |
| **4** | **Corner Heights Bar Chart** | Graphical vertical bar chart showing $z(0,0), z(1,0), z(0,1), z(1,1)$ relative to $z=0$ baseline, active corner outline highlight |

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
