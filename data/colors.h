/// @brief Colors and LED matrix helper functions for WS2812B
#pragma once
#include "buttons.h"
#include <stdint.h>

typedef struct color_256 {
    uint8_t g;
    uint8_t r;
    uint8_t b;
} color_t;

/// @brief buffer
color_t led_array[NUM_LEDS] = {0};

const uint16_t num_colors = NUM_LEDS;

static inline color_t color_divide(color_t color, uint8_t divider) {
    return (color_t){color.r / divider, color.g / divider, color.b / divider};
}

static uint8_t ledDivider = 10;
#define smaller(x, y) ((x) < (y) ? (x) : (y))

static inline uint8_t color_value_divide(uint8_t color){
    return smaller(color, color / ledDivider);
}

static inline void set_color(uint8_t led, color_t color) {
    led_array[led].r = color_value_divide(color.r);
    led_array[led].g = color_value_divide(color.g);
    led_array[led].b = color_value_divide(color.b);
}

static inline void set_color_no_div(uint8_t led, color_t color) {
    led_array[led].r = color.r;
    led_array[led].g = color.g;
    led_array[led].b = color.b;
}

static inline void fill_color(color_t color) {
    for (int i = 0; i < NUM_LEDS; i++) {
        set_color(i, color);
    }
}

static inline void clear(void) {
    fill_color((color_t){0, 0, 0});
}
