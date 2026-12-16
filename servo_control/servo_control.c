#define CH32V003_I2C_IMPLEMENTATION
#define WS2812BSIMPLE_IMPLEMENTATION

#include <stdbool.h>
#include <stdio.h>
#include "funconfig.h"
#include "../ch32v003fun/ch32v003fun.h"
#include "../ch32v003fun/driver.h"
#include "../ch32v003fun/servo_driver.h"

int main(void) {
    // 1. System and Hardware Initialization
    SystemInit();

    // Initialize ADC for button input reading
    ADC_init();

    // Initialize Servo GPIOs (R0: PC6, R1: PC7, L0: PC5, L1: PA1)
    servo_init();

    printf("\r\n=========================================\r\n");
    printf("  InspireRV 3-Servo Control Firmware\r\n");
    printf("  Servo 0 (PC6): R0 | Servo 1 (PC7): R1 | Servo 2 (PC5): L0\r\n");
    printf("=========================================\r\n");

    // Set initial positions: all 3 servos at 90 degrees (center)
    servo_set_angle(0, 90);
    servo_set_angle(1, 90);
    servo_set_angle(2, 90);

    printf("Initial Servo Angles -> S0: %d deg, S1: %d deg, S2: %d deg\r\n",
           servo_get_angle(0), servo_get_angle(1), servo_get_angle(2));

    // 2. Main Control Loop
    while (1) {
        // Read InspireRV panel button input
        int8_t btn = matrix_pressed_panel();

        if (btn != no_button_pressed) {
            uint8_t a0 = servo_get_angle(0);
            uint8_t a1 = servo_get_angle(1);
            uint8_t a2 = servo_get_angle(2);
            bool updated = false;

            // Button 1 / Left / JOY_1: Servo 0 decrease angle
            if (btn == 0 || JOY_1_pressed() || JOY_4_pressed() || JOY_left_pressed()) {
                if (a0 >= 10) a0 -= 10; else a0 = 0;
                servo_set_angle(0, a0);
                updated = true;
            }
            // Button 3 / Right / JOY_3: Servo 0 increase angle
            else if (btn == 2 || JOY_3_pressed() || JOY_6_pressed() || JOY_right_pressed()) {
                if (a0 <= 170) a0 += 10; else a0 = 180;
                servo_set_angle(0, a0);
                updated = true;
            }
            // Button 2 / Up / JOY_2: Servo 1 increase angle
            else if (btn == 1 || JOY_2_pressed() || JOY_up_pressed()) {
                if (a1 <= 170) a1 += 10; else a1 = 180;
                servo_set_angle(1, a1);
                updated = true;
            }
            // Button 8 / Down / JOY_8: Servo 1 decrease angle
            else if (btn == 7 || JOY_8_pressed() || JOY_down_pressed()) {
                if (a1 >= 10) a1 -= 10; else a1 = 0;
                servo_set_angle(1, a1);
                updated = true;
            }
            // Button 7 / X / JOY_7: Servo 2 decrease angle
            else if (btn == 6 || JOY_7_pressed() || JOY_X_pressed()) {
                if (a2 >= 10) a2 -= 10; else a2 = 0;
                servo_set_angle(2, a2);
                updated = true;
            }
            // Button 9 / Y / JOY_9: Servo 2 increase angle
            else if (btn == 8 || JOY_9_pressed() || JOY_Y_pressed()) {
                if (a2 <= 170) a2 += 10; else a2 = 180;
                servo_set_angle(2, a2);
                updated = true;
            }
            // Button 5 / Middle / JOY_5: Reset all 3 servos to 90 degrees
            else if (btn == 4 || JOY_5_pressed() || JOY_middle_pressed()) {
                servo_set_angle(0, 90);
                servo_set_angle(1, 90);
                servo_set_angle(2, 90);
                updated = true;
            }

            if (updated) {
                printf("Servo Angles Updated -> S0: %d deg, S1: %d deg, S2: %d deg\r\n",
                       servo_get_angle(0), servo_get_angle(1), servo_get_angle(2));
            }
        }

        // Continuously generate 50Hz PWM signal frame for all 3 servos
        servo_update();
    }

    return 0;
}
