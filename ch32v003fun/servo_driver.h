#pragma once

#include "funconfig.h"
#include "ch32v003fun.h"
#include "ch32v003_GPIO_branchless.h"
#include <stdint.h>
#include <stdbool.h>

/**
 * Board Servo Pin Definitions:
 * R0 = PC6 (TIM1_CH1)
 * R1 = PC7 (TIM1_CH2)
 * L0 = PC5 (TIM2_CH1)
 * L1 = PA1 (TIM1_CH2 / TIM2_CH2)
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

// ===========================================================================
// SG90 Hardware Timer PWM Parameters (50Hz / 20ms period)
// Min Pulse: 500 us (0 degrees)
// Max Pulse: 2400 us (180 degrees)
// Center Pulse: 1450 us (90 degrees)
// Frame Period: 20000 us (50Hz)
// ===========================================================================
#define SERVO_MIN_US           500
#define SERVO_MAX_US           2400
#define SERVO_CENTER_US        1450
#define SERVO_FRAME_PERIOD_US  20000

#define MAX_SERVOS 8

typedef enum {
    SERVO_HW_TIM1_CH1,
    SERVO_HW_TIM1_CH2,
    SERVO_HW_TIM2_CH1,
    SERVO_HW_GPIO_SW
} servo_hw_type_e;

typedef struct servo {
    uint8_t gpio_pin;         // GPIOv pin identifier (R0, R1, L0, L1, etc.)
    servo_hw_type_e hw_type;  // Hardware timer PWM channel type
    uint8_t target_pos;       // Target position 0..255
    uint8_t current_pos;      // Current position 0..255
    uint16_t pulse_us;        // Pulse width in microseconds (500..2400 us)
    uint8_t step_speed;       // Speed ramping step per frame (0 = instant)
} servo_t;

// Static allocation pool for generic servo instances
static servo_t g_servo_pool[MAX_SERVOS];
static uint8_t g_servo_count = 0;
static bool g_tim1_inited = false;
static bool g_tim2_inited = false;

/**
 * @brief Initialize Hardware TIM1 timer (20ms / 50Hz period, 1us tick resolution).
 */
static inline void servo_hw_tim1_init(void) {
    if (g_tim1_inited) return;
    g_tim1_inited = true;

    RCC->APB2PCENR |= RCC_APB2Periph_AFIO | RCC_APB2Periph_TIM1 | RCC_APB2Periph_GPIOC;
    // Remap TIM1 CH1 & CH2 to PC6 & PC7
    AFIO->PCFR1 |= (1 << 6);

    // Reset TIM1
    RCC->APB2PRSTR |= RCC_APB2Periph_TIM1;
    RCC->APB2PRSTR &= ~RCC_APB2Periph_TIM1;

    // Set prescaler for 1us resolution (24MHz / 24 = 1MHz)
    TIM1->PSC = (FUNCONF_SYSTEM_CORE_CLOCK / 1000000) - 1;
    // Set 20,000us period (50Hz)
    TIM1->ATRLR = SERVO_FRAME_PERIOD_US - 1;

    TIM1->CTLR1 |= TIM_ARPE;
    TIM1->SWEVGR |= TIM_UG;
    TIM1->BDTR |= TIM_MOE;
    TIM1->CTLR1 |= TIM_CEN;
}

/**
 * @brief Initialize Hardware TIM2 timer (20ms / 50Hz period, 1us tick resolution).
 */
static inline void servo_hw_tim2_init(void) {
    if (g_tim2_inited) return;
    g_tim2_inited = true;

    RCC->APB2PCENR |= RCC_APB2Periph_AFIO | RCC_APB2Periph_GPIOC;
    RCC->APB1PCENR |= RCC_APB1Periph_TIM2;

    // Remap TIM2 CH1 to PC5
    AFIO->PCFR1 |= (1 << 8);

    // Reset TIM2
    RCC->APB1PRSTR |= RCC_APB1Periph_TIM2;
    RCC->APB1PRSTR &= ~RCC_APB1Periph_TIM2;

    // Set prescaler for 1us resolution (24MHz / 24 = 1MHz)
    TIM2->PSC = (FUNCONF_SYSTEM_CORE_CLOCK / 1000000) - 1;
    // Set 20,000us period (50Hz)
    TIM2->ATRLR = SERVO_FRAME_PERIOD_US - 1;

    TIM2->CTLR1 |= TIM_ARPE;
    TIM2->SWEVGR |= TIM_UG;
    TIM2->CTLR1 |= TIM_CEN;
}

/**
 * @brief Update hardware compare register with the current pulse width.
 */
static inline void servo_write_hw_pulse(servo_t* s) {
    if (!s) return;
    switch (s->hw_type) {
        case SERVO_HW_TIM1_CH1:
            TIM1->CH1CVR = s->pulse_us;
            break;
        case SERVO_HW_TIM1_CH2:
            TIM1->CH2CVR = s->pulse_us;
            break;
        case SERVO_HW_TIM2_CH1:
            TIM2->CH1CVR = s->pulse_us;
            break;
        default:
            break;
    }
}

/**
 * @brief Initialize a servo on a specified GPIO pin using Hardware PWM if available.
 */
static inline servo_t* servo_init(uint8_t gpio_pin, uint8_t initial_pos) {
    if (g_servo_count >= MAX_SERVOS) return (void*)0;

    servo_t* s = &g_servo_pool[g_servo_count++];
    s->gpio_pin = gpio_pin;
    s->target_pos = initial_pos;
    s->current_pos = initial_pos;
    s->step_speed = 0;
    s->pulse_us = SERVO_MIN_US + ((uint32_t)initial_pos * (SERVO_MAX_US - SERVO_MIN_US)) / 255;

    // Check hardware PWM timer mapping
    if (gpio_pin == R0) { // PC6 -> TIM1_CH1
        servo_hw_tim1_init();
        GPIO_pinMode(R0, GPIO_pinMode_O_pushPullMux, GPIO_Speed_50MHz);
        GPIO_tim1_enableCH(1);
        s->hw_type = SERVO_HW_TIM1_CH1;
    } else if (gpio_pin == R1) { // PC7 -> TIM1_CH2
        servo_hw_tim1_init();
        GPIO_pinMode(R1, GPIO_pinMode_O_pushPullMux, GPIO_Speed_50MHz);
        GPIO_tim1_enableCH(2);
        s->hw_type = SERVO_HW_TIM1_CH2;
    } else if (gpio_pin == L0) { // PC5 -> TIM2_CH1
        servo_hw_tim2_init();
        GPIO_pinMode(L0, GPIO_pinMode_O_pushPullMux, GPIO_Speed_50MHz);
        GPIO_tim2_enableCH(1);
        s->hw_type = SERVO_HW_TIM2_CH1;
    } else { // Fallback to software GPIO
        uint8_t port = GPIOv_to_PORT(gpio_pin);
        if (port == GPIO_port_C) {
            GPIO_port_enable(GPIO_port_C);
        } else if (port == GPIO_port_A) {
            GPIO_port_enable(GPIO_port_A);
        }
        GPIO_pinMode(gpio_pin, GPIO_pinMode_O_pushPull, GPIO_Speed_50MHz);
        GPIO_digitalWrite_lo(gpio_pin);
        s->hw_type = SERVO_HW_GPIO_SW;
    }

    servo_write_hw_pulse(s);
    return s;
}

/**
 * @brief Set SG90 target servo position using 0..255 scale (0 = 500us, 255 = 2400us).
 */
static inline void servo_set_pos(servo_t* s, uint8_t pos) {
    if (!s) return;
    s->target_pos = pos;
    if (s->step_speed == 0) {
        s->current_pos = pos;
        s->pulse_us = SERVO_MIN_US + ((uint32_t)pos * (SERVO_MAX_US - SERVO_MIN_US)) / 255;
        servo_write_hw_pulse(s);
    }
}

/**
 * @brief Set speed ramping step for smooth motion (0 = instant, >0 = max position change per frame).
 */
static inline void servo_set_speed(servo_t* s, uint8_t speed) {
    if (!s) return;
    s->step_speed = speed;
}

/**
 * @brief Step internal position toward target position if smoothing is enabled.
 */
static inline void servo_update_instance(servo_t* s) {
    if (!s) return;

    if (s->step_speed > 0 && s->current_pos != s->target_pos) {
        if (s->current_pos < s->target_pos) {
            if ((uint16_t)s->current_pos + s->step_speed >= s->target_pos) {
                s->current_pos = s->target_pos;
            } else {
                s->current_pos += s->step_speed;
            }
        } else {
            if (s->current_pos <= s->target_pos + s->step_speed) {
                s->current_pos = s->target_pos;
            } else {
                s->current_pos -= s->step_speed;
            }
        }
        s->pulse_us = SERVO_MIN_US + ((uint32_t)s->current_pos * (SERVO_MAX_US - SERVO_MIN_US)) / 255;
        servo_write_hw_pulse(s);
    }
}

/**
 * @brief Update hardware PWM registers or software pulse for a single servo.
 */
static inline void servo_pulse(servo_t* s) {
    if (!s) return;
    servo_update_instance(s);
    if (s->hw_type == SERVO_HW_GPIO_SW) {
        GPIO_digitalWrite_hi(s->gpio_pin);
        Delay_Us(s->pulse_us);
        GPIO_digitalWrite_lo(s->gpio_pin);
    }
}

/**
 * @brief Update hardware PWM registers or software pulse for multiple servos.
 */
static inline void servo_pulse_multiple(servo_t** servos, uint8_t count) {
    if (!servos || count == 0) return;

    uint32_t active_us = 0;
    bool has_sw = false;

    for (uint8_t i = 0; i < count; i++) {
        servo_t* s = servos[i];
        if (s) {
            servo_update_instance(s);
            if (s->hw_type == SERVO_HW_GPIO_SW) {
                has_sw = true;
                GPIO_digitalWrite_hi(s->gpio_pin);
                Delay_Us(s->pulse_us);
                GPIO_digitalWrite_lo(s->gpio_pin);
                active_us += s->pulse_us;
            }
        }
    }

    if (has_sw && active_us < SERVO_FRAME_PERIOD_US) {
        uint32_t rest_us = SERVO_FRAME_PERIOD_US - active_us;
        Delay_Us(rest_us);
    } else if (!has_sw) {
        Delay_Us(1000); // 1ms delay for main loop pacing when all servos use hardware PWM
    }
}
