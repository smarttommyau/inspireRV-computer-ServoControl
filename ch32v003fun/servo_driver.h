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

// ===========================================================================
// SG90 Hardware Timer PWM Parameters (50Hz / 20ms period)
// ===========================================================================
#define SERVO_MIN_US           500
#define SERVO_MAX_US           2400
#define SERVO_CENTER_US        1450
#define SERVO_FRAME_PERIOD_US  20000

#define MAX_SERVOS 8

/**
 * PWM Mode Selection Enum for User Initialization
 */
typedef enum {
    SERVO_PWM_SOFTWARE_GPIO,  // Software GPIO bit-banging
    SERVO_PWM_TIM1_CH1,       // Hardware TIM1 Channel 1 (e.g. PC6)
    SERVO_PWM_TIM1_CH2,       // Hardware TIM1 Channel 2 (e.g. PC7)
    SERVO_PWM_TIM1_CH3,       // Hardware TIM1 Channel 3 (e.g. PC0)
    SERVO_PWM_TIM1_CH4,       // Hardware TIM1 Channel 4 (e.g. PD3)
    SERVO_PWM_TIM2_CH1,       // Hardware TIM2 Channel 1 (e.g. PC5)
    SERVO_PWM_TIM2_CH2,       // Hardware TIM2 Channel 2
    SERVO_PWM_TIM2_CH3,       // Hardware TIM2 Channel 3
    SERVO_PWM_TIM2_CH4        // Hardware TIM2 Channel 4
} servo_pwm_mode_e;

typedef enum {
    SERVO_HW_TIM1,
    SERVO_HW_TIM2,
    SERVO_HW_GPIO_SW
} servo_hw_type_e;

typedef struct servo {
    uint8_t gpio_pin;         // GPIOv pin identifier
    servo_pwm_mode_e pwm_mode;// Selected PWM mode
    servo_hw_type_e hw_type;  // Underlying timer or software type
    uint8_t channel;          // Timer channel (1..4)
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
 * @brief Initialize Hardware TIM1 timer with user-specified remap set.
 * @warning CRITICAL NOTE: A timer on CH32V003 only has ONE global remap register
 * per timer block (shared across all its channels). Attempting to configure
 * conflicting remap sets for the same timer won't help because all channels on that timer share the same
 * global remap register.
 */
static inline void servo_hw_tim1_init(uint8_t remap_set) {
    if (g_tim1_inited) return;
    g_tim1_inited = true;

    RCC->APB2PCENR |= RCC_APB2Periph_AFIO | RCC_APB2Periph_TIM1;
    RCC->APB2PRSTR |= RCC_APB2Periph_TIM1;
    RCC->APB2PRSTR &= ~RCC_APB2Periph_TIM1;

    GPIO_tim1_map(remap_set);

    TIM1->PSC = (FUNCONF_SYSTEM_CORE_CLOCK / 1000000) - 1;
    TIM1->ATRLR = SERVO_FRAME_PERIOD_US - 1;
    TIM1->CTLR1 |= TIM_ARPE;
    TIM1->SWEVGR |= TIM_UG;
    TIM1->BDTR |= TIM_MOE;
    TIM1->CTLR1 |= TIM_CEN;
}

/**
 * @brief Initialize Hardware TIM2 timer with user-specified remap set.
 */
static inline void servo_hw_tim2_init(uint8_t remap_set) {
    if (g_tim2_inited) return;
    g_tim2_inited = true;

    RCC->APB2PCENR |= RCC_APB2Periph_AFIO;
    RCC->APB1PCENR |= RCC_APB1Periph_TIM2;
    RCC->APB1PRSTR |= RCC_APB1Periph_TIM2;
    RCC->APB1PRSTR &= ~RCC_APB1Periph_TIM2;

    GPIO_tim2_map(remap_set);

    TIM2->PSC = (FUNCONF_SYSTEM_CORE_CLOCK / 1000000) - 1;
    TIM2->ATRLR = SERVO_FRAME_PERIOD_US - 1;
    TIM2->CTLR1 |= TIM_ARPE;
    TIM2->SWEVGR |= TIM_UG;
    TIM2->CTLR1 |= TIM_CEN;
}

/**
 * @brief Update hardware compare register with current pulse width.
 */
static inline void servo_write_hw_pulse(servo_t* s) {
    if (!s) return;
    switch (s->pwm_mode) {
        case SERVO_PWM_TIM1_CH1:
            TIM1->CH1CVR = s->pulse_us;
            break;
        case SERVO_PWM_TIM1_CH2:
            TIM1->CH2CVR = s->pulse_us;
            break;
        case SERVO_PWM_TIM1_CH3:
            TIM1->CH3CVR = s->pulse_us;
            break;
        case SERVO_PWM_TIM1_CH4:
            TIM1->CH4CVR = s->pulse_us;
            break;
        case SERVO_PWM_TIM2_CH1:
            TIM2->CH1CVR = s->pulse_us;
            break;
        case SERVO_PWM_TIM2_CH2:
            TIM2->CH2CVR = s->pulse_us;
            break;
        case SERVO_PWM_TIM2_CH3:
            TIM2->CH3CVR = s->pulse_us;
            break;
        case SERVO_PWM_TIM2_CH4:
            TIM2->CH4CVR = s->pulse_us;
            break;
        default:
            break;
    }
}

/**
 * @brief Initialize a servo instance by passing GPIO pin, PWM mode, initial position, and timer remap set.
 * @param gpio_pin GPIO pin identifier
 * @param pwm_mode PWM mode
 * @param initial_pos Initial position 0..255
 * @param remap_set Timer remap set (0..3) passed directly from the user side
 * @warning NOTE: Each timer block shares a single global remap register. Trying to set
 * different remaps for the same timer won't help because all channels on that timer share
 * the same global remap register.
 */
static inline servo_t* servo_init(uint8_t gpio_pin, servo_pwm_mode_e pwm_mode, uint8_t initial_pos, uint8_t remap_set) {
    if (g_servo_count >= MAX_SERVOS) return (void*)0;

    servo_t* s = &g_servo_pool[g_servo_count++];
    s->gpio_pin = gpio_pin;
    s->pwm_mode = pwm_mode;
    s->target_pos = initial_pos;
    s->current_pos = initial_pos;
    s->step_speed = 0;
    s->pulse_us = SERVO_MIN_US + ((uint32_t)initial_pos * (SERVO_MAX_US - SERVO_MIN_US)) / 255;

    // Enable port clock
    uint8_t port = GPIOv_to_PORT(gpio_pin);
    if (port == GPIO_port_C) {
        GPIO_port_enable(GPIO_port_C);
    } else if (port == GPIO_port_A) {
        GPIO_port_enable(GPIO_port_A);
    } else if (port == GPIO_port_D) {
        GPIO_port_enable(GPIO_port_D);
    }

    // Configure PWM mode based on user's explicit parameter choice
    switch (pwm_mode) {
        case SERVO_PWM_TIM1_CH1:
        case SERVO_PWM_TIM1_CH2:
        case SERVO_PWM_TIM1_CH3:
        case SERVO_PWM_TIM1_CH4:
            servo_hw_tim1_init(remap_set);
            GPIO_pinMode(gpio_pin, GPIO_pinMode_O_pushPullMux, GPIO_Speed_50MHz);
            s->hw_type = SERVO_HW_TIM1;
            s->channel = (pwm_mode - SERVO_PWM_TIM1_CH1) + 1;
            if (s->channel == 1) GPIO_tim1_enableCH(1);
            else if (s->channel == 2) GPIO_tim1_enableCH(2);
            else if (s->channel == 3) GPIO_tim1_enableCH(3);
            else if (s->channel == 4) GPIO_tim1_enableCH(4);
            break;

        case SERVO_PWM_TIM2_CH1:
        case SERVO_PWM_TIM2_CH2:
        case SERVO_PWM_TIM2_CH3:
        case SERVO_PWM_TIM2_CH4:
            servo_hw_tim2_init(remap_set);
            GPIO_pinMode(gpio_pin, GPIO_pinMode_O_pushPullMux, GPIO_Speed_50MHz);
            s->hw_type = SERVO_HW_TIM2;
            s->channel = (pwm_mode - SERVO_PWM_TIM2_CH1) + 1;
            if (s->channel == 1) GPIO_tim2_enableCH(1);
            else if (s->channel == 2) GPIO_tim2_enableCH(2);
            else if (s->channel == 3) GPIO_tim2_enableCH(3);
            else if (s->channel == 4) GPIO_tim2_enableCH(4);
            break;

        case SERVO_PWM_SOFTWARE_GPIO:
        default:
            GPIO_pinMode(gpio_pin, GPIO_pinMode_O_pushPull, GPIO_Speed_50MHz);
            GPIO_digitalWrite_lo(gpio_pin);
            s->hw_type = SERVO_HW_GPIO_SW;
            s->channel = 0;
            break;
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
