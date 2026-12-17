#pragma once

#include "funconfig.h"
#include "ch32v003fun.h"
#include "ch32v003_GPIO_branchless.h"
#include <stdint.h>
#include <stdbool.h>

/**
 * Board Servo Pin Definitions:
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

// Generic Servo Pulse Parameters (in microseconds)
#define SERVO_MIN_US           500
#define SERVO_MAX_US           2500
#define SERVO_CENTER_US        1500
#define SERVO_FRAME_PERIOD_US  20000

#define MAX_SERVOS 8

/**
 * Generic Servo Instance Struct
 * Position (pos): 0 to 255 (0 = 500 us, 255 = 2500 us)
 */
typedef struct servo {
    uint8_t gpio_pin;   // GPIOv pin identifier (R0, R1, L0, L1, etc.)
    uint8_t pos;        // Position 0..255
    uint16_t pulse_us;  // Pulse width in microseconds (500..2500 us)
} servo_t;

// Static allocation pool for generic servo instances
static servo_t g_servo_pool[MAX_SERVOS];
static uint8_t g_servo_count = 0;

/**
 * @brief Initialize a generic servo instance on a GPIO pin with initial position 0..255.
 *        Configures hardware pin as push-pull output and returns pointer to servo_t.
 */
static inline servo_t* servo_init(uint8_t gpio_pin, uint8_t initial_pos) {
    if (g_servo_count >= MAX_SERVOS) return (void*)0;

    // Enable GPIO port clock for Port C or Port A
    uint8_t port = GPIOv_to_PORT(gpio_pin);
    if (port == GPIO_port_C) {
        GPIO_port_enable(GPIO_port_C);
    } else if (port == GPIO_port_A) {
        GPIO_port_enable(GPIO_port_A);
    }

    // Configure pin as Push-Pull Output
    GPIO_pinMode(gpio_pin, GPIO_pinMode_O_pushPull, GPIO_Speed_50MHz);
    GPIO_digitalWrite_lo(gpio_pin);

    servo_t* s = &g_servo_pool[g_servo_count++];
    s->gpio_pin = gpio_pin;

    // Map 0..255 position to 500..2500 microseconds
    s->pos = initial_pos;
    s->pulse_us = SERVO_MIN_US + ((uint32_t)initial_pos * (SERVO_MAX_US - SERVO_MIN_US)) / 255;

    return s;
}

/**
 * @brief Set servo position using 0..255 scale (0 = 500us, 255 = 2500us).
 */
static inline void servo_set_pos(servo_t* s, uint8_t pos) {
    if (!s) return;
    s->pos = pos;
    s->pulse_us = SERVO_MIN_US + ((uint32_t)pos * (SERVO_MAX_US - SERVO_MIN_US)) / 255;
}

/**
 * @brief Set servo pulse width directly in microseconds (500..2500 us).
 */
static inline void servo_set_us(servo_t* s, uint16_t pulse_us) {
    if (!s) return;
    if (pulse_us < SERVO_MIN_US) pulse_us = SERVO_MIN_US;
    if (pulse_us > SERVO_MAX_US) pulse_us = SERVO_MAX_US;
    s->pulse_us = pulse_us;
    s->pos = ((uint32_t)(pulse_us - SERVO_MIN_US) * 255) / (SERVO_MAX_US - SERVO_MIN_US);
}

/**
 * @brief Output a single PWM pulse for a single servo instance.
 */
static inline void servo_pulse(const servo_t* s) {
    if (!s) return;
    GPIO_digitalWrite_hi(s->gpio_pin);
    Delay_Us(s->pulse_us);
    GPIO_digitalWrite_lo(s->gpio_pin);
}

/**
 * @brief Output 50Hz PWM pulses sequentially for an array of servo pointers.
 */
static inline void servo_pulse_multiple(servo_t** servos, uint8_t count) {
    if (!servos || count == 0) return;

    uint32_t active_us = 0;
    for (uint8_t i = 0; i < count; i++) {
        servo_t* s = servos[i];
        if (s) {
            GPIO_digitalWrite_hi(s->gpio_pin);
            Delay_Us(s->pulse_us);
            GPIO_digitalWrite_lo(s->gpio_pin);
            active_us += s->pulse_us;
        }
    }

    // Maintain 20ms frame period (50Hz refresh rate)
    if (active_us < SERVO_FRAME_PERIOD_US) {
        uint32_t rest_us = SERVO_FRAME_PERIOD_US - active_us;
        Delay_Us(rest_us);
    }
}
