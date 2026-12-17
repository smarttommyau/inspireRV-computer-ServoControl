#pragma once

#include "funconfig.h"
#include "ch32v003fun.h"
#include "ch32v003_GPIO_branchless.h"
#include <stdint.h>

/**
 * Port Definitions for Servo Control:
 * R0 = PC6
 * R1 = PC7
 * L0 = PC5
 * L1 = PA1
 */
#ifndef R0
#define R0  GPIOv_from_PORT_PIN(GPIO_port_C, 6)
#endif
#ifndef R1
#define R1  GPIOv_from_PORT_PIN(GPIO_port_C, 7)
#endif
#ifndef L0
#define L0  GPIOv_from_PORT_PIN(GPIO_port_C, 5)
#endif
#ifndef L1
#define L1  GPIOv_from_PORT_PIN(GPIO_port_A, 1)
#endif

// Mapping 3 servos (servo0, servo1, servo2) to 3 hardware ports
#define SERVO0_PIN R0  // PC6
#define SERVO1_PIN R1  // PC7
#define SERVO2_PIN L0  // PC5
#define SERVO3_PIN L1  // PA1

// Servo Pulse Parameters (in microseconds)
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2500
#define SERVO_CENTER_US 1500
#define SERVO_FRAME_PERIOD_US 20000

// Hardcoded lookup arrays for 8 slots (0..7) corresponding to 0%..100%
static const uint8_t g_slot_angles[8] = {
    0,   // Slot 0: 0%   -> 0 deg
    26,  // Slot 1: 14%  -> 26 deg
    51,  // Slot 2: 29%  -> 51 deg
    77,  // Slot 3: 43%  -> 77 deg
    103, // Slot 4: 57%  -> 103 deg
    129, // Slot 5: 71%  -> 129 deg
    154, // Slot 6: 86%  -> 154 deg
    180  // Slot 7: 100% -> 180 deg
};

static const uint16_t g_slot_pulses[8] = {
    500,  // Slot 0 (0%   / 0 deg)
    786,  // Slot 1 (14%  / 26 deg)
    1071, // Slot 2 (29%  / 51 deg)
    1357, // Slot 3 (43%  / 77 deg)
    1643, // Slot 4 (57%  / 103 deg)
    1929, // Slot 5 (71%  / 129 deg)
    2214, // Slot 6 (86%  / 154 deg)
    2500  // Slot 7 (100% / 180 deg)
};

static const uint8_t g_slot_percentages[8] = {
    0, 14, 29, 43, 57, 71, 86, 100
};

// Current stored slot (0..7) and pulse for each servo
static uint8_t g_servo_slots[3] = {4, 4, 4}; // Initialized to Slot 4 (57% / 103 deg)
static uint16_t g_servo_pulses[3] = {1643, 1643, 1643};

/**
 * @brief Initialize hardware GPIO pins for servo output (R0, R1, L0, L1).
 */
static inline void servo_init(void) {
    // Enable GPIO Port C and Port A clocks
    GPIO_port_enable(GPIO_port_C);
    GPIO_port_enable(GPIO_port_A);

    // Configure R0 (PC6), R1 (PC7), L0 (PC5), L1 (PA1) as Push-Pull Outputs
    GPIO_pinMode(R0, GPIO_pinMode_O_pushPull, GPIO_Speed_50MHz);
    GPIO_pinMode(R1, GPIO_pinMode_O_pushPull, GPIO_Speed_50MHz);
    GPIO_pinMode(L0, GPIO_pinMode_O_pushPull, GPIO_Speed_50MHz);
    GPIO_pinMode(L1, GPIO_pinMode_O_pushPull, GPIO_Speed_50MHz);

    // Initial output states set to LOW
    GPIO_digitalWrite_lo(R0);
    GPIO_digitalWrite_lo(R1);
    GPIO_digitalWrite_lo(L0);
    GPIO_digitalWrite_lo(L1);
}

/**
 * @brief Send a single pulse of pulse_us microseconds to a specific GPIO pin.
 */
static inline void servo_pulse_pin(uint8_t gpio_pin, uint16_t pulse_us) {
    GPIO_digitalWrite_hi(gpio_pin);
    Delay_Us(pulse_us);
    GPIO_digitalWrite_lo(gpio_pin);
}

/**
 * @brief Send PWM pulses to Servo 0, Servo 1, and Servo 2 sequentially in a 20ms frame.
 */
static inline void servo_pulse_all(uint16_t us0, uint16_t us1, uint16_t us2) {
    // Servo 0
    GPIO_digitalWrite_hi(SERVO0_PIN);
    Delay_Us(us0);
    GPIO_digitalWrite_lo(SERVO0_PIN);

    // Servo 1
    GPIO_digitalWrite_hi(SERVO1_PIN);
    Delay_Us(us1);
    GPIO_digitalWrite_lo(SERVO1_PIN);

    // Servo 2
    GPIO_digitalWrite_hi(SERVO2_PIN);
    Delay_Us(us2);
    GPIO_digitalWrite_lo(SERVO2_PIN);

    // Maintain 20ms frame period (50Hz refresh rate)
    uint32_t active_us = (uint32_t)us0 + us1 + us2;
    if (active_us < SERVO_FRAME_PERIOD_US) {
        uint32_t rest_us = SERVO_FRAME_PERIOD_US - active_us;
        Delay_Us(rest_us);
    }
}

/**
 * @brief Set position for a servo (servo_idx: 0, 1, or 2) using hardcoded slot index (0..7).
 */
static inline void servo_set_slot(uint8_t servo_idx, uint8_t slot) {
    if (servo_idx > 2) return;
    if (slot > 7) slot = 7;
    g_servo_slots[servo_idx] = slot;
    g_servo_pulses[servo_idx] = g_slot_pulses[slot];
}

/**
 * @brief Get stored slot (0..7) for a servo (servo_idx: 0, 1, or 2).
 */
static inline uint8_t servo_get_slot(uint8_t servo_idx) {
    if (servo_idx > 2) return 0;
    return g_servo_slots[servo_idx];
}

/**
 * @brief Get stored angle (deg) for a servo (servo_idx: 0, 1, or 2) from hardcoded array.
 */
static inline uint8_t servo_get_angle(uint8_t servo_idx) {
    if (servo_idx > 2) return 0;
    return g_slot_angles[g_servo_slots[servo_idx]];
}

/**
 * @brief Get stored percentage (0..100%) for a servo from hardcoded array.
 */
static inline uint8_t servo_get_percent(uint8_t servo_idx) {
    if (servo_idx > 2) return 0;
    return g_slot_percentages[g_servo_slots[servo_idx]];
}

/**
 * @brief Output one 50Hz PWM cycle for all 3 servos based on their current stored positions.
 */
static inline void servo_update(void) {
    servo_pulse_all(g_servo_pulses[0], g_servo_pulses[1], g_servo_pulses[2]);
}
