#define CH32V003_I2C_IMPLEMENTATION
#define WS2812BSIMPLE_IMPLEMENTATION

#include <stdbool.h>
#include <stdio.h>
#include "funconfig.h"
#include "../ch32v003fun/ch32v003fun.h"
#include "../ch32v003fun/driver.h"
#include "../ch32v003fun/servo_driver.h"
#include "../ch32v003fun/ws2812b_simple.h"
#include "../data/colors.h"

#define LED_PINS GPIOA, 2

// Send current led_array buffer to WS2812B LEDs on PA2
static inline void sendLedArray(void) {
    WS2812BSimpleSend(LED_PINS, (uint8_t *)led_array, NUM_LEDS * 3);
}

// Draw visual LED light bars for 3 servos:
// Row 1 (LEDs 8..15):  Servo 0 (Cyan bar)
// Row 2 (LEDs 16..23): Servo 1 (Green bar)
// Row 3 (LEDs 24..31): Servo 2 (Orange bar)
static void update_light_bars(void) {
    clear();

    // Row 0 Status Indicators
    set_color_no_div(0, (color_t){.r = 0,   .g = 150, .b = 255}); // Servo 0 Cyan indicator
    set_color_no_div(1, (color_t){.r = 0,   .g = 220, .b = 50});  // Servo 1 Green indicator
    set_color_no_div(2, (color_t){.r = 255, .g = 100, .b = 0});   // Servo 2 Orange indicator

    uint8_t s0_slot = servo_get_slot(0);
    uint8_t s1_slot = servo_get_slot(1);
    uint8_t s2_slot = servo_get_slot(2);

    // Row 1 (LEDs 8..15) -> Servo 0 Light Bar
    for (uint8_t col = 0; col < 8; col++) {
        uint8_t led_idx = 8 + col;
        if (col <= s0_slot) {
            set_color_no_div(led_idx, (color_t){.r = 0, .g = 150, .b = 255}); // Active Cyan
        } else {
            set_color_no_div(led_idx, (color_t){.r = 2, .g = 5, .b = 10});    // Dim background
        }
    }

    // Row 2 (LEDs 16..23) -> Servo 1 Light Bar
    for (uint8_t col = 0; col < 8; col++) {
        uint8_t led_idx = 16 + col;
        if (col <= s1_slot) {
            set_color_no_div(led_idx, (color_t){.r = 0, .g = 220, .b = 50});  // Active Green
        } else {
            set_color_no_div(led_idx, (color_t){.r = 2, .g = 10, .b = 2});    // Dim background
        }
    }

    // Row 3 (LEDs 24..31) -> Servo 2 Light Bar
    for (uint8_t col = 0; col < 8; col++) {
        uint8_t led_idx = 24 + col;
        if (col <= s2_slot) {
            set_color_no_div(led_idx, (color_t){.r = 255, .g = 100, .b = 0}); // Active Orange
        } else {
            set_color_no_div(led_idx, (color_t){.r = 10, .g = 4, .b = 0});    // Dim background
        }
    }

    sendLedArray();
}

int main(void) {
    // 1. System and Hardware Initialization
    SystemInit();

    // Initialize ADC for button input reading
    ADC_init();

    // Initialize Servo GPIOs (R0: PC6, R1: PC7, L0: PC5, L1: PA1)
    servo_init();

    printf("\r\n===================================================\r\n");
    printf("  InspireRV Visual Light Bar & 3-Servo Control\r\n");
    printf("  Using Hardcoded Angle & Pulse Lookup Arrays\r\n");
    printf("  Row 1 (LED 8-15):  Servo 0 (PC6 / R0)\r\n");
    printf("  Row 2 (LED 16-23): Servo 1 (PC7 / R1)\r\n");
    printf("  Row 3 (LED 24-31): Servo 2 (PC5 / L0)\r\n");
    printf("===================================================\r\n");

    // Set initial positions: all 3 servos at 57% (Slot 4 -> 103 deg, 1643 us)
    servo_set_slot(0, 4);
    servo_set_slot(1, 4);
    servo_set_slot(2, 4);

    update_light_bars();

    printf("Initial Servo Positions:\r\n");
    printf("  Servo 0: %d%% (%d deg)\r\n", servo_get_percent(0), servo_get_angle(0));
    printf("  Servo 1: %d%% (%d deg)\r\n", servo_get_percent(1), servo_get_angle(1));
    printf("  Servo 2: %d%% (%d deg)\r\n", servo_get_percent(2), servo_get_angle(2));

    // 2. Main Control Loop
    while (1) {
        bool updated = false;

        // Check Matrix Button Grid (Row 1: Servo 0, Row 2: Servo 1, Row 3: Servo 2)
        int8_t m_btn = matrix_pressed_two();
        if (m_btn != no_button_pressed) {
            // Row 1 (Buttons 8..15) -> Set Servo 0 slot
            if (m_btn >= 8 && m_btn <= 15) {
                uint8_t slot = m_btn - 8;
                servo_set_slot(0, slot);
                printf("Matrix Row 1 -> Servo 0 set to %d%% (%d deg)\r\n", servo_get_percent(0), servo_get_angle(0));
                updated = true;
            }
            // Row 2 (Buttons 16..23) -> Set Servo 1 slot
            else if (m_btn >= 16 && m_btn <= 23) {
                uint8_t slot = m_btn - 16;
                servo_set_slot(1, slot);
                printf("Matrix Row 2 -> Servo 1 set to %d%% (%d deg)\r\n", servo_get_percent(1), servo_get_angle(1));
                updated = true;
            }
            // Row 3 (Buttons 24..31) -> Set Servo 2 slot
            else if (m_btn >= 24 && m_btn <= 31) {
                uint8_t slot = m_btn - 24;
                servo_set_slot(2, slot);
                printf("Matrix Row 3 -> Servo 2 set to %d%% (%d deg)\r\n", servo_get_percent(2), servo_get_angle(2));
                updated = true;
            }
        }

        // Check Panel / Joypad Buttons
        int8_t p_btn = matrix_pressed_panel();
        if (p_btn != no_button_pressed) {
            uint8_t s0_slot = servo_get_slot(0);
            uint8_t s1_slot = servo_get_slot(1);
            uint8_t s2_slot = servo_get_slot(2);

            // JOY 1 / Left / Button 1: Servo 0 step down
            if (p_btn == 0 || JOY_1_pressed() || JOY_4_pressed() || JOY_left_pressed()) {
                if (s0_slot > 0) s0_slot--;
                servo_set_slot(0, s0_slot);
                printf("Panel Left -> Servo 0 set to %d%% (%d deg)\r\n", servo_get_percent(0), servo_get_angle(0));
                updated = true;
            }
            // JOY 3 / Right / Button 3: Servo 0 step up
            else if (p_btn == 2 || JOY_3_pressed() || JOY_6_pressed() || JOY_right_pressed()) {
                if (s0_slot < 7) s0_slot++;
                servo_set_slot(0, s0_slot);
                printf("Panel Right -> Servo 0 set to %d%% (%d deg)\r\n", servo_get_percent(0), servo_get_angle(0));
                updated = true;
            }
            // JOY 2 / Up / Button 2: Servo 1 step up
            else if (p_btn == 1 || JOY_2_pressed() || JOY_up_pressed()) {
                if (s1_slot < 7) s1_slot++;
                servo_set_slot(1, s1_slot);
                printf("Panel Up -> Servo 1 set to %d%% (%d deg)\r\n", servo_get_percent(1), servo_get_angle(1));
                updated = true;
            }
            // JOY 8 / Down / Button 8: Servo 1 step down
            else if (p_btn == 7 || JOY_8_pressed() || JOY_down_pressed()) {
                if (s1_slot > 0) s1_slot--;
                servo_set_slot(1, s1_slot);
                printf("Panel Down -> Servo 1 set to %d%% (%d deg)\r\n", servo_get_percent(1), servo_get_angle(1));
                updated = true;
            }
            // JOY 7 / X / Button 7: Servo 2 step down
            else if (p_btn == 6 || JOY_7_pressed() || JOY_X_pressed()) {
                if (s2_slot > 0) s2_slot--;
                servo_set_slot(2, s2_slot);
                printf("Panel X -> Servo 2 set to %d%% (%d deg)\r\n", servo_get_percent(2), servo_get_angle(2));
                updated = true;
            }
            // JOY 9 / Y / Button 9: Servo 2 step up
            else if (p_btn == 8 || JOY_9_pressed() || JOY_Y_pressed()) {
                if (s2_slot < 7) s2_slot++;
                servo_set_slot(2, s2_slot);
                printf("Panel Y -> Servo 2 set to %d%% (%d deg)\r\n", servo_get_percent(2), servo_get_angle(2));
                updated = true;
            }
            // JOY 5 / Middle / Button 5: Reset all servos to 57% (Slot 4 / 103 deg)
            else if (p_btn == 4 || JOY_5_pressed() || JOY_middle_pressed()) {
                servo_set_slot(0, 4);
                servo_set_slot(1, 4);
                servo_set_slot(2, 4);
                printf("Panel Middle -> Reset all servos to 57%% (103 deg)\r\n");
                updated = true;
            }
        }

        // Refresh LED Light Bars if percentage updated
        if (updated) {
            update_light_bars();
            Delay_Ms(150); // Debounce
        }

        // Refresh PWM output for all 3 servos continuously
        servo_update();
    }

    return 0;
}
