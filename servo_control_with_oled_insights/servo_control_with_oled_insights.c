#define CH32V003_I2C_IMPLEMENTATION
#define WS2812BSIMPLE_IMPLEMENTATION

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "funconfig.h"
#include "../ch32v003fun/ch32v003fun.h"
#include "../ch32v003fun/driver.h"
#include "../ch32v003fun/servo_driver.h"
#include "../ch32v003fun/ws2812b_simple.h"
#include "../ch32v003fun/SH1106_oled_i2c.h"
#include "../data/colors.h"
#include "neuron.h"

#define LED_PINS GPIOA, 2

// Send current led_array buffer to WS2812B LEDs on PA2
static inline void sendLedArray(void) {
    WS2812BSimpleSend(LED_PINS, (uint8_t *)led_array, NUM_LEDS * 3);
}

// ===========================================================================
// Application Hardcoded Slot Arrays for SG90 Servos (Slots 0..7)
// ===========================================================================
static const uint8_t slot_pos[8] = {
    36,  // Slot 0
    67,  // Slot 1
    99,  // Slot 2
    130, // Slot 3
    161, // Slot 4
    192, // Slot 5
    224, // Slot 6
    255  // Slot 7
};

// Tuned offset for reverse direction
static const uint8_t slot_pos_for_reverse[8] = {
    244, // Slot 0
    213, // Slot 1
    183, // Slot 2
    152, // Slot 3
    122, // Slot 4
    91,  // Slot 5
    61,  // Slot 6
    30   // Slot 7
};

// Map servo slot 0..7 to neuron parameter in milli units (-1000..+1000)
static inline int16_t slot_to_milli(uint8_t slot) {
    if (slot > 7) slot = 7;
    return (int16_t)(-1000 + ((int32_t)slot * 2000) / 7);
}

// Global servo object pointers and slot tracking
static servo_t* s0 = (void*)0;
static servo_t* s1 = (void*)0;
static servo_t* s2 = (void*)0;

static uint8_t s0_slot = 4; // Default to Slot 4
static uint8_t s1_slot = 4;
static uint8_t s2_slot = 4;

static uint8_t input_x1 = 0; // x1 input switch (0=OFF, 1=ON)
static uint8_t input_x2 = 0; // x2 input switch (0=OFF, 1=ON)

// OLED display instance
static OLED_Display oled;

// OLED table mode:
// 0 = Overview Table (w1, w2, b, x1, x2, z, Result)
// 1 = w1 Details Table (w1 val, angle, line@0, line@1, dot)
// 2 = w2 Details Table (w2 val, angle, line@0, line@1, dot)
// 3 = Plane & Corners Table (z00, z10, z01, z11 corner heights & z)
// 4 = All Metrics Table (compact parameter breakdown)
static uint8_t oled_table_mode = 0;

// Format milli units (+0.43 / -0.71)
static const char *fmt_milli(int16_t v) {
    static char buf[4][12];
    static uint8_t n = 0;
    char *b = buf[n++ & 3];
    int16_t h = (abs(v) + 5) / 10;
    snprintf(b, 12, "%c%d.%02d", v < 0 ? '-' : '+', h / 100, h % 100);
    return b;
}

// Format centi-degrees (+23.27 / -35.53)
static const char *fmt_cdeg(int16_t v) {
    static char buf[4][12];
    static uint8_t n = 0;
    char *b = buf[n++ & 3];
    snprintf(b, 12, "%c%d.%02d", v < 0 ? '-' : '+', abs(v) / 100, abs(v) % 100);
    return b;
}

// Sync neuron calculations from current servo slots and input switches
static void sync_neuron_data(void) {
    neuron_in_w1 = slot_to_milli(s0_slot);
    neuron_in_w2 = slot_to_milli(s1_slot);
    neuron_in_b  = slot_to_milli(s2_slot);
    neuron_in_x1 = input_x1;
    neuron_in_x2 = input_x2;
    neuron_update();
}

// Update OLED screen with selected table of metrics
static void update_oled_insights(void) {
    sync_neuron_data();
    OLED_Display_Reset(&oled);

    char buf[128];

    switch (oled_table_mode) {
    case 0: // OVERVIEW TABLE
        OLED_Display_DrawString(&oled, 0, 0, "=== NEURON OVERVIEW ===", OLED_WHITE);
        snprintf(buf, sizeof(buf), "w1: %s   x1: %s", fmt_milli(neuron_out_w1), neuron_out_x1 ? "ON " : "OFF");
        OLED_Display_DrawString(&oled, 0, 12, buf, OLED_WHITE);
        snprintf(buf, sizeof(buf), "w2: %s   x2: %s", fmt_milli(neuron_out_w2), neuron_out_x2 ? "ON " : "OFF");
        OLED_Display_DrawString(&oled, 0, 22, buf, OLED_WHITE);
        snprintf(buf, sizeof(buf), "b : %s", fmt_milli(neuron_out_b));
        OLED_Display_DrawString(&oled, 0, 32, buf, OLED_WHITE);
        OLED_Display_DrawString(&oled, 0, 42, "-----------------------", OLED_WHITE);
        snprintf(buf, sizeof(buf), "z = %s -> [%s]", fmt_milli(neuron_out_z),
                 neuron_out_z_color == NEURON_GREEN ? "TRUE " : "FALSE");
        OLED_Display_DrawString(&oled, 0, 52, buf, OLED_WHITE);
        break;

    case 1: // WEIGHT 1 DETAILS TABLE
        OLED_Display_DrawString(&oled, 0, 0, "=== WEIGHT 1 (w1) ===", OLED_WHITE);
        snprintf(buf, sizeof(buf), "Val  w1: %s", fmt_milli(neuron_out_w1));
        OLED_Display_DrawString(&oled, 0, 12, buf, OLED_WHITE);
        snprintf(buf, sizeof(buf), "Angle  : %s deg", fmt_cdeg(neuron_out_angle_w1));
        OLED_Display_DrawString(&oled, 0, 22, buf, OLED_WHITE);
        snprintf(buf, sizeof(buf), "Input x1: %s", neuron_out_x1 ? "ON (1)" : "OFF (0)");
        OLED_Display_DrawString(&oled, 0, 32, buf, OLED_WHITE);
        snprintf(buf, sizeof(buf), "Line@0 : %s", fmt_milli(neuron_out_line_w1_at0));
        OLED_Display_DrawString(&oled, 0, 42, buf, OLED_WHITE);
        snprintf(buf, sizeof(buf), "Line@1 : %s", fmt_milli(neuron_out_line_w1_at1));
        OLED_Display_DrawString(&oled, 0, 52, buf, OLED_WHITE);
        break;

    case 2: // WEIGHT 2 DETAILS TABLE
        OLED_Display_DrawString(&oled, 0, 0, "=== WEIGHT 2 (w2) ===", OLED_WHITE);
        snprintf(buf, sizeof(buf), "Val  w2: %s", fmt_milli(neuron_out_w2));
        OLED_Display_DrawString(&oled, 0, 12, buf, OLED_WHITE);
        snprintf(buf, sizeof(buf), "Angle  : %s deg", fmt_cdeg(neuron_out_angle_w2));
        OLED_Display_DrawString(&oled, 0, 22, buf, OLED_WHITE);
        snprintf(buf, sizeof(buf), "Input x2: %s", neuron_out_x2 ? "ON (1)" : "OFF (0)");
        OLED_Display_DrawString(&oled, 0, 32, buf, OLED_WHITE);
        snprintf(buf, sizeof(buf), "Line@0 : %s", fmt_milli(neuron_out_line_w2_at0));
        OLED_Display_DrawString(&oled, 0, 42, buf, OLED_WHITE);
        snprintf(buf, sizeof(buf), "Line@1 : %s", fmt_milli(neuron_out_line_w2_at1));
        OLED_Display_DrawString(&oled, 0, 52, buf, OLED_WHITE);
        break;

    case 3: // PLANE & CORNERS TABLE
        OLED_Display_DrawString(&oled, 0, 0, "=== PLANE CORNERS z ===", OLED_WHITE);
        snprintf(buf, sizeof(buf), "z(0,0): %s", fmt_milli(neuron_out_z00));
        OLED_Display_DrawString(&oled, 0, 12, buf, OLED_WHITE);
        snprintf(buf, sizeof(buf), "z(1,0): %s", fmt_milli(neuron_out_z10));
        OLED_Display_DrawString(&oled, 0, 22, buf, OLED_WHITE);
        snprintf(buf, sizeof(buf), "z(0,1): %s", fmt_milli(neuron_out_z01));
        OLED_Display_DrawString(&oled, 0, 32, buf, OLED_WHITE);
        snprintf(buf, sizeof(buf), "z(1,1): %s", fmt_milli(neuron_out_z11));
        OLED_Display_DrawString(&oled, 0, 42, buf, OLED_WHITE);
        snprintf(buf, sizeof(buf), "Pt(%d,%d): %s [%s]", neuron_out_x1, neuron_out_x2,
                 fmt_milli(neuron_out_z), neuron_out_z_color == NEURON_GREEN ? "TRUE" : "FALSE");
        OLED_Display_DrawString(&oled, 0, 52, buf, OLED_WHITE);
        break;

    case 4: // ALL METRICS TABLE
        OLED_Display_DrawString(&oled, 0, 0, "=== ALL METRICS ===", OLED_WHITE);
        snprintf(buf, sizeof(buf), "w1=%s w2=%s", fmt_milli(neuron_out_w1), fmt_milli(neuron_out_w2));
        OLED_Display_DrawString(&oled, 0, 12, buf, OLED_WHITE);
        snprintf(buf, sizeof(buf), "b =%s z =%s", fmt_milli(neuron_out_b), fmt_milli(neuron_out_z));
        OLED_Display_DrawString(&oled, 0, 22, buf, OLED_WHITE);
        snprintf(buf, sizeof(buf), "a1=%s a2=%s", fmt_cdeg(neuron_out_angle_w1), fmt_cdeg(neuron_out_angle_w2));
        OLED_Display_DrawString(&oled, 0, 32, buf, OLED_WHITE);
        snprintf(buf, sizeof(buf), "x1=%d x2=%d -> %s", neuron_out_x1, neuron_out_x2,
                 neuron_out_z_color == NEURON_GREEN ? "TRUE" : "FALSE");
        OLED_Display_DrawString(&oled, 0, 42, buf, OLED_WHITE);
        snprintf(buf, sizeof(buf), "Poly: +%d / -%d pts", neuron_out_plane_above.count, neuron_out_plane_below.count);
        OLED_Display_DrawString(&oled, 0, 52, buf, OLED_WHITE);
        break;
    }

    OLED_Display_Update(&oled);
}

// Draw visual LED light bars for 3 servos and new OLED table control row:
// Row 0: Status Indicators (S0, S1, S2, x1, x2, Result)
// Row 1 (LEDs 8..15):  Servo 0 (w1) Light Bar (Cyan)
// Row 2 (LEDs 16..23): Servo 1 (w2) Light Bar (Green)
// Row 3 (LEDs 24..31): Servo 2 (b) Light Bar (Orange)
// Row 4 (LEDs 32..39): NEW ROW OF BUTTONS FOR OLED METRICS TABLE CONTROL!
//                      Cols 0..4: Table Mode 0..4 select buttons
//                      Col 5: Toggle Input x1
//                      Col 6: Toggle Input x2
//                      Col 7: Reset Servos & Inputs
static void update_light_bars(void) {
    clear();

    sync_neuron_data();

    // Row 0 Status Indicators
    set_color(0, (color_t){.r = 0,   .g = 150, .b = 255}); // S0 Cyan indicator
    set_color(1, (color_t){.r = 0,   .g = 220, .b = 50});  // S1 Green indicator
    set_color(2, (color_t){.r = 255, .g = 100, .b = 0});   // S2 Orange indicator
    set_color(3, input_x1 ? (color_t){.r = 255, .g = 150, .b = 15} : (color_t){.r = 50, .g = 30, .b = 0});  // x1
    set_color(4, input_x2 ? (color_t){.r = 178, .g = 102, .b = 255} : (color_t){.r = 35, .g = 20, .b = 50}); // x2
    set_color(5, neuron_out_z_color == NEURON_GREEN ?
                 (color_t){.r = 0, .g = 255, .b = 0} : (color_t){.r = 255, .g = 0, .b = 0}); // z Result

    // Row 1 (LEDs 8..15) -> Servo 0 Light Bar (Cyan)
    for (uint8_t col = 0; col < 8; col++) {
        uint8_t led_idx = 8 + (7 - col);
        if (col <= s0_slot) {
            set_color(led_idx, (color_t){.r = 0, .g = 150, .b = 255}); // Active Cyan
        } else {
            set_color(led_idx, (color_t){.r = 0, .g = 12,  .b = 20});  // Dim background
        }
    }

    // Row 2 (LEDs 16..23) -> Servo 1 Light Bar (Green)
    for (uint8_t col = 0; col < 8; col++) {
        uint8_t led_idx = 16 + (7 - col);
        if (col <= s1_slot) {
            set_color(led_idx, (color_t){.r = 0, .g = 220, .b = 50});  // Active Green
        } else {
            set_color(led_idx, (color_t){.r = 0, .g = 20,  .b = 4});   // Dim background
        }
    }

    // Row 3 (LEDs 24..31) -> Servo 2 Light Bar (Orange)
    for (uint8_t col = 0; col < 8; col++) {
        uint8_t led_idx = 24 + (7 - col);
        if (col <= s2_slot) {
            set_color(led_idx, (color_t){.r = 255, .g = 100, .b = 0}); // Active Orange
        } else {
            set_color(led_idx, (color_t){.r = 25,  .g = 8,   .b = 0});  // Dim background
        }
    }

    // Row 4 (LEDs 32..39) -> OLED METRICS TABLE CONTROL BUTTON ROW!
    for (uint8_t col = 0; col < 5; col++) {
        uint8_t led_idx = 32 + col;
        if (col == oled_table_mode) {
            set_color(led_idx, (color_t){.r = 255, .g = 255, .b = 255}); // Active Table Mode = White
        } else {
            set_color(led_idx, (color_t){.r = 0, .g = 40, .b = 90});    // Inactive Table Mode = Dim Blue
        }
    }
    // Col 5 (LED 37): Toggle x1 button
    set_color(37, input_x1 ? (color_t){.r = 255, .g = 150, .b = 15} : (color_t){.r = 50, .g = 30, .b = 0});
    // Col 6 (LED 38): Toggle x2 button
    set_color(38, input_x2 ? (color_t){.r = 178, .g = 102, .b = 255} : (color_t){.r = 35, .g = 20, .b = 50});
    // Col 7 (LED 39): Reset button
    set_color(39, (color_t){.r = 180, .g = 40, .b = 40});

    sendLedArray();
}

// Continuous PWM refresh loop during button debounce
static inline void debounce_refresh_servos(servo_t** servos, uint8_t count, uint8_t frames) {
    for (uint8_t i = 0; i < frames; i++) {
        servo_pulse_multiple(servos, count);
    }
}

int main(void) {
    // 1. System and Hardware Initialization
    SystemInit();

    // Set screen LED brightness
    ledDivider = 12;

    // Initialize ADC for button reading
    ADC_init();

    // Initialize I2C and SH1106 OLED Display
    i2c_init();
    i2c_result_e oled_res = OLED_Display_Init(&oled, OLED_I2C_ADDR);

    // Instantiate Servos:
    // Servo 0 on R0 (PC6) -> SERVO_PWM_TIM1_CH1
    // Servo 1 on R1 (PC7) -> SERVO_PWM_TIM1_CH2
    // Servo 2 on L0 (PC5) -> SERVO_PWM_TIM2_CH1
    s0 = servo_init(R0, SERVO_PWM_TIM1_CH1, slot_pos[s0_slot], 1);
    s1 = servo_init(R1, SERVO_PWM_TIM1_CH2, slot_pos_for_reverse[s1_slot], 1);
    s2 = servo_init(L0, SERVO_PWM_TIM2_CH1, slot_pos[s2_slot], 1);

    servo_t* active_servos[3] = {s0, s1, s2};

    printf("\r\n===================================================\r\n");
    printf("  InspireRV Servo Control with OLED Insights\r\n");
    printf("  OLED Init: %s (addr=0x%02X)\r\n",
           oled_res == I2C_RESULT_OK ? "SUCCESS" : "FAILED", OLED_I2C_ADDR);
    printf("  Servo 0 (R0 / PC6): TIM1_CH1 (ptr=%p)\r\n", (void*)s0);
    printf("  Servo 1 (R1 / PC7): TIM1_CH2 (ptr=%p)\r\n", (void*)s1);
    printf("  Servo 2 (L0 / PC5): TIM2_CH1 (ptr=%p)\r\n", (void*)s2);
    printf("===================================================\r\n");

    update_light_bars();
    update_oled_insights();

    // 2. Main Control Loop
    while (1) {
        bool updated_servo = false;
        bool updated_oled = false;

        // Check Matrix Touch Screen Button Grid
        int8_t m_btn = matrix_pressed_two();
        if (m_btn != no_button_pressed) {
            // Row 1 (Buttons 8..15) -> Servo 0 (w1) position
            if (m_btn >= 8 && m_btn <= 15) {
                s0_slot = 15 - m_btn;
                updated_servo = true;
            }
            // Row 2 (Buttons 16..23) -> Servo 1 (w2) position
            else if (m_btn >= 16 && m_btn <= 23) {
                s1_slot = 23 - m_btn;
                updated_servo = true;
            }
            // Row 3 (Buttons 24..31) -> Servo 2 (b) position
            else if (m_btn >= 24 && m_btn <= 31) {
                s2_slot = 31 - m_btn;
                updated_servo = true;
            }
            // Row 4 (Buttons 32..39): NEW OLED METRICS TABLE & CONTROL ROW!
            else if (m_btn >= 32 && m_btn <= 39) {
                uint8_t col = m_btn - 32;
                if (col <= 4) { // Cols 0..4: Select OLED Table Mode 0..4
                    oled_table_mode = col;
                    updated_oled = true;
                } else if (col == 5) { // Col 5: Toggle x1
                    input_x1 ^= 1;
                    updated_oled = true;
                } else if (col == 6) { // Col 6: Toggle x2
                    input_x2 ^= 1;
                    updated_oled = true;
                } else if (col == 7) { // Col 7: Reset Servos & Inputs
                    s0_slot = 4;
                    s1_slot = 4;
                    s2_slot = 4;
                    input_x1 = 0;
                    input_x2 = 0;
                    oled_table_mode = 0;
                    updated_servo = true;
                    updated_oled = true;
                }
            }
        }

        // Check Panel / Joypad Buttons
        int8_t p_btn = matrix_pressed_panel();
        if (p_btn != no_button_pressed) {
            // JOY 1: Servo 0 step down
            if (JOY_1_pressed()) {
                if (s0_slot > 0) s0_slot--;
                updated_servo = true;
            }
            // JOY 3: Servo 0 step up
            else if (JOY_3_pressed()) {
                if (s0_slot < 7) s0_slot++;
                updated_servo = true;
            }
            // JOY 4: Servo 1 step up
            else if (JOY_4_pressed()) {
                if (s1_slot < 7) s1_slot++;
                updated_servo = true;
            }
            // JOY 6: Servo 1 step down
            else if (JOY_6_pressed()) {
                if (s1_slot > 0) s1_slot--;
                updated_servo = true;
            }
            // JOY 7: Servo 2 step down
            else if (JOY_7_pressed()) {
                if (s2_slot > 0) s2_slot--;
                updated_servo = true;
            }
            // JOY 9: Servo 2 step up
            else if (JOY_9_pressed()) {
                if (s2_slot < 7) s2_slot++;
                updated_servo = true;
            }
            // JOY 2: Previous OLED Table Mode
            else if (JOY_2_pressed()) {
                oled_table_mode = (oled_table_mode + 4) % 5;
                updated_oled = true;
            }
            // JOY 8: Next OLED Table Mode
            else if (JOY_8_pressed()) {
                oled_table_mode = (oled_table_mode + 1) % 5;
                updated_oled = true;
            }
            // JOY 5: Reset all servos & OLED mode
            else if (JOY_5_pressed()) {
                s0_slot = 4;
                s1_slot = 4;
                s2_slot = 4;
                input_x1 = 0;
                input_x2 = 0;
                oled_table_mode = 0;
                updated_servo = true;
                updated_oled = true;
            }
        }

        // Refresh Servos and LED Light Bars if servo position updated
        if (updated_servo) {
            servo_set_pos(s0, slot_pos[s0_slot]);
            servo_set_pos(s1, slot_pos_for_reverse[s1_slot]);
            servo_set_pos(s2, slot_pos[s2_slot]);
            updated_oled = true;
        }

        // Refresh OLED screen & LED light bars if anything updated
        if (updated_servo || updated_oled) {
            update_light_bars();
            update_oled_insights();
            debounce_refresh_servos(active_servos, 3, 5); // ~100ms PWM refresh during debounce
        }

        // Refresh PWM output for all 3 servos continuously
        servo_pulse_multiple(active_servos, 3);
    }

    return 0;
}
