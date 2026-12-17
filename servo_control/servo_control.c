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

// ===========================================================================
// Application Hardcoded Slot Arrays for SG90 Servos (Slots 0..7)
// SG90 Range: 500 us (0 deg) to 2400 us (180 deg)
// Pos 0..255 scale: pos = (slot * 255) / 7
// ===========================================================================
static const uint8_t slot_pos[8] = {
    0,   // Slot 0 (0%   / 0 deg)   -> Pos 0   (500 us)
    36,  // Slot 1 (14%  / 26 deg)  -> Pos 36  (768 us)
    73,  // Slot 2 (29%  / 51 deg)  -> Pos 73  (1044 us)
    109, // Slot 3 (43%  / 77 deg)  -> Pos 109 (1312 us)
    146, // Slot 4 (57%  / 103 deg) -> Pos 146 (1588 us)
    182, // Slot 5 (71%  / 129 deg) -> Pos 182 (1856 us)
    219, // Slot 6 (86%  / 154 deg) -> Pos 219 (2132 us)
    255  // Slot 7 (100% / 180 deg) -> Pos 255 (2400 us)
};

static const uint8_t slot_angles[8] = {
    0, 26, 51, 77, 103, 129, 154, 180
};

static const uint8_t slot_percentages[8] = {
    0, 14, 29, 43, 57, 71, 86, 100
};

// Global servo object pointers and slot tracking
static servo_t* s0 = (void*)0;
static servo_t* s1 = (void*)0;
static servo_t* s2 = (void*)0;

static uint8_t s0_slot = 4; // Default to Slot 4 (57% / 103 deg / Pos 146)
static uint8_t s1_slot = 3; // NOTE: it is reversed, as servo reverse direction
static uint8_t s2_slot = 4;

// Draw visual LED light bars for 3 servos with ledDivider brightness control (half brightness):
// Row 1 (LEDs 8..15):  Servo 0 (Cyan bar)
// Row 2 (LEDs 16..23): Servo 1 (Green bar)
// Row 3 (LEDs 24..31): Servo 2 (Orange bar)
static void update_light_bars(void) {
    clear();

    // Row 0 Status Indicators (using set_color with ledDivider = 12 for half brightness)
    set_color(0, (color_t){.r = 0,   .g = 150, .b = 255}); // Servo 0 Cyan indicator
    set_color(1, (color_t){.r = 0,   .g = 220, .b = 50});  // Servo 1 Green indicator
    set_color(2, (color_t){.r = 255, .g = 100, .b = 0});   // Servo 2 Orange indicator

    // Row 1 (LEDs 8..15) -> Servo 0 Light Bar
    for (uint8_t col = 0; col < 8; col++) {
        uint8_t led_idx = 8 + col;
        if (col <= s0_slot) {
            set_color(led_idx, (color_t){.r = 0, .g = 150, .b = 255}); // Active Cyan
        } else {
            set_color(led_idx, (color_t){.r = 0, .g = 12,  .b = 20});  // Dim background
        }
    }

    // Row 2 (LEDs 16..23) -> Servo 1 Light Bar
    for (uint8_t col = 0; col < 8; col++) {
        uint8_t led_idx = 16 + col;
        if (col <= s1_slot) {
            set_color(led_idx, (color_t){.r = 0, .g = 220, .b = 50});  // Active Green
        } else {
            set_color(led_idx, (color_t){.r = 0, .g = 20,  .b = 4});   // Dim background
        }
    }

    // Row 3 (LEDs 24..31) -> Servo 2 Light Bar
    for (uint8_t col = 0; col < 8; col++) {
        uint8_t led_idx = 24 + col;
        if (col <= s2_slot) {
            set_color(led_idx, (color_t){.r = 255, .g = 100, .b = 0}); // Active Orange
        } else {
            set_color(led_idx, (color_t){.r = 25,  .g = 8,   .b = 0});  // Dim background
        }
    }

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

    // Set screen LED brightness to half (ledDivider = 12)
    ledDivider = 12;

    // Initialize ADC for button input reading
    ADC_init();

    // Instantiate Servos by explicitly passing pin, PWM mode, initial position, and remap set:
    // Servo 0 on R0 (PC6) -> SERVO_PWM_TIM1_CH1 (Remap Set 1)
    // Servo 1 on R1 (PC7) -> SERVO_PWM_TIM1_CH2 (Remap Set 1)
    // Servo 2 on L0 (PC5) -> SERVO_PWM_TIM2_CH1 (Remap Set 1)
    s0 = servo_init(R0, SERVO_PWM_TIM1_CH1, slot_pos[s0_slot], 1);
    s1 = servo_init(R1, SERVO_PWM_TIM1_CH2, slot_pos[s1_slot], 1);
    s2 = servo_init(L0, SERVO_PWM_TIM2_CH1, slot_pos[s2_slot], 1);

    servo_t* active_servos[3] = {s0, s1, s2};

    printf("\r\n===================================================\r\n");
    printf("  InspireRV Flexible PWM Mode Servo Control\r\n");
    printf("  Half Brightness LED Screen (ledDivider = 12)\r\n");
    printf("  Servo 0 (R0 / PC6): TIM1_CH1 (ptr=%p)\r\n", (void*)s0);
    printf("  Servo 1 (R1 / PC7): TIM1_CH2 (ptr=%p)\r\n", (void*)s1);
    printf("  Servo 2 (L0 / PC5): TIM2_CH1 (ptr=%p)\r\n", (void*)s2);
    printf("===================================================\r\n");

    update_light_bars();

    printf("Initial SG90 Servo Positions:\r\n");
    printf("  Servo 0: %d%% (%d deg, pos=%d, %d us)\r\n", slot_percentages[s0_slot], slot_angles[s0_slot], s0->target_pos, s0->pulse_us);
    printf("  Servo 1: %d%% (%d deg, pos=%d, %d us)\r\n", slot_percentages[s1_slot], slot_angles[s1_slot], s1->target_pos, s1->pulse_us);
    printf("  Servo 2: %d%% (%d deg, pos=%d, %d us)\r\n", slot_percentages[s2_slot], slot_angles[s2_slot], s2->target_pos, s2->pulse_us);

    // 2. Main Control Loop
    while (1) {
        bool updated_0 = false;
        bool updated_1 = false;
        bool updated_2 = false;

        // Check Matrix Button Grid (Row 1: Servo 0, Row 2: Servo 1, Row 3: Servo 2)
        int8_t m_btn = matrix_pressed_two();
        if (m_btn != no_button_pressed) {
            // Row 1 (Buttons 8..15) -> Set Servo 0 position
            if (m_btn >= 8 && m_btn <= 15) {
                s0_slot = m_btn - 8;
                updated_0 = true;
            }
            // Row 2 (Buttons 16..23) -> Set Servo 1 position
            else if (m_btn >= 16 && m_btn <= 23) {
                s1_slot = m_btn - 16;
                updated_1 = true;
            }
            // Row 3 (Buttons 24..31) -> Set Servo 2 position
            else if (m_btn >= 24 && m_btn <= 31) {
                s2_slot = m_btn - 24;
                updated_2 = true;
            }
        }

        // Check Panel / Joypad Buttons
        int8_t p_btn = matrix_pressed_panel();
        if (p_btn != no_button_pressed) {
            // JOY 1 : Servo 0 step down
            if (JOY_1_pressed() ) {
                if (s0_slot > 0) s0_slot--;
                updated_0 = true;
            }
            // JOY 3 : Servo 0 step up
            else if (JOY_3_pressed() ) {
                if (s0_slot < 7) s0_slot++;
                updated_0 = true;
            }
            // JOY 4: Servo 1 step up
            else if (JOY_4_pressed() ) {
                if (s1_slot < 7) s1_slot++;
                updated_1 = true;
            }
            // JOY 6: Servo 1 step down
            else if (JOY_6_pressed()) {
                if (s1_slot > 0) s1_slot--;
                updated_1 = true;
            }
            // JOY 7 : Servo 2 step down
            else if (JOY_7_pressed()) {
                if (s2_slot > 0) s2_slot--;
                updated_2 = true;
            }
            // JOY 9 : Servo 2 step up
            else if (JOY_9_pressed()) {
                if (s2_slot < 7) s2_slot++;
                updated_2 = true;
            }
            // JOY 5: Reset all servos to 57% (Slot 4 / Pos 146)
            else if (JOY_5_pressed()) {
                s0_slot = 4;
                s1_slot = 3;
                s2_slot = 4;
                updated_0 = true;
                updated_1 = true;
                updated_2 = true;
            }
        }

        // Refresh LED Light Bars if percentage updated
        if (updated_0 || updated_1 || updated_2) {
            if (updated_0) {
                servo_set_pos(s0, slot_pos[s0_slot]);
                printf("Servo 0 set to %d%% (%d deg, pos=%d, %d us)\r\n",
                       slot_percentages[s0_slot], slot_angles[s0_slot], s0->target_pos, s0->pulse_us);
            } 
            if (updated_1) {
                servo_set_pos(s1, slot_pos[7 - s1_slot]); // Servo 1 reversed direction mapping
                printf("Servo 1 set to %d%% (%d deg, pos=%d, %d us)\r\n",
                       slot_percentages[s1_slot], slot_angles[s1_slot], s1->target_pos, s1->pulse_us);
            } 
            if (updated_2) {
                servo_set_pos(s2, slot_pos[s2_slot]);
                printf("Servo 2 set to %d%% (%d deg, pos=%d, %d us)\r\n",
                       slot_percentages[s2_slot], slot_angles[s2_slot], s2->target_pos, s2->pulse_us);
            }
            update_light_bars();
            debounce_refresh_servos(active_servos, 3, 5); // ~100ms continuous 50Hz PWM refresh during debounce
        }

        // Refresh PWM output for all 3 servos continuously
        servo_pulse_multiple(active_servos, 3);
    }

    return 0;
}
