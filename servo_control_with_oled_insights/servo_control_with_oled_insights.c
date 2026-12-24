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

// OLED visual plot mode:
// 0 = Neuron Schematic Diagram & Dashboard
// 1 = w1 Graph Plot (y = w1*x + b)
// 2 = w2 Graph Plot (y = w2*x + b)
// 3 = 2D Plane Decision Boundary Map (top-down view)
// 4 = Corner Heights Bar Chart Plot (z00, z10, z01, z11)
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

// ===========================================================================
// OLED Graphics Primitives
// ===========================================================================
static inline void OLED_Display_DrawFastHLine(OLED_Display *display, int16_t x, int16_t y, int16_t w, OLED_Color color) {
    if (y < 0 || y >= OLED_HEIGHT || w <= 0) return;
        for (int16_t i = 0; i < w; i++) {
        int16_t px = x + i;
        if (px >= 0 && px < OLED_WIDTH) {
            OLED_Display_SetPixel(display, (uint8_t)px, (uint8_t)y, color);
        }
    }
}

static inline void OLED_Display_DrawFastVLine(OLED_Display *display, int16_t x, int16_t y, int16_t h, OLED_Color color) {
    if (x < 0 || x >= OLED_WIDTH || h <= 0) return;
    for (int16_t i = 0; i < h; i++) {
        int16_t py = y + i;
        if (py >= 0 && py < OLED_HEIGHT) {
            OLED_Display_SetPixel(display, (uint8_t)x, (uint8_t)py, color);
        }
    }
}

static inline void OLED_Display_DrawLine(OLED_Display *display, int16_t x0, int16_t y0, int16_t x1, int16_t y1, OLED_Color color) {
    int16_t dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int16_t dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int16_t err = dx + dy, e2;
    for (;;) {
        if (x0 >= 0 && x0 < OLED_WIDTH && y0 >= 0 && y0 < OLED_HEIGHT) {
            OLED_Display_SetPixel(display, (uint8_t)x0, (uint8_t)y0, color);
        }
        if (x0 == x1 && y0 == y1) break;
        e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

static inline void OLED_Display_DrawRect(OLED_Display *display, int16_t x, int16_t y, int16_t w, int16_t h, OLED_Color color) {
    OLED_Display_DrawFastHLine(display, x, y, w, color);
    OLED_Display_DrawFastHLine(display, x, y + h - 1, w, color);
    OLED_Display_DrawFastVLine(display, x, y, h, color);
    OLED_Display_DrawFastVLine(display, x + w - 1, y, h, color);
}

static inline void OLED_Display_FillRect(OLED_Display *display, int16_t x, int16_t y, int16_t w, int16_t h, OLED_Color color) {
    for (int16_t i = 0; i < h; i++) {
        OLED_Display_DrawFastHLine(display, x, y + i, w, color);
    }
}

static inline void OLED_Display_DrawCircle(OLED_Display *display, int16_t x0, int16_t y0, int16_t r, OLED_Color color) {
    int16_t f = 1 - r;
    int16_t ddF_x = 1;
    int16_t ddF_y = -2 * r;
    int16_t x = 0;
    int16_t y = r;

    if (x0 >= 0 && x0 < OLED_WIDTH && y0 + r >= 0 && y0 + r < OLED_HEIGHT) OLED_Display_SetPixel(display, (uint8_t)x0, (uint8_t)(y0 + r), color);
    if (x0 >= 0 && x0 < OLED_WIDTH && y0 - r >= 0 && y0 - r < OLED_HEIGHT) OLED_Display_SetPixel(display, (uint8_t)x0, (uint8_t)(y0 - r), color);
    if (x0 + r >= 0 && x0 + r < OLED_WIDTH && y0 >= 0 && y0 < OLED_HEIGHT) OLED_Display_SetPixel(display, (uint8_t)(x0 + r), (uint8_t)y0, color);
    if (x0 - r >= 0 && x0 - r < OLED_WIDTH && y0 >= 0 && y0 < OLED_HEIGHT) OLED_Display_SetPixel(display, (uint8_t)(x0 - r), (uint8_t)y0, color);

    while (x < y) {
        if (f >= 0) {
            y--;
            ddF_y += 2;
            f += ddF_y;
        }
        x++;
        ddF_x += 2;
        f += ddF_x;

        if (x0 + x >= 0 && x0 + x < OLED_WIDTH && y0 + y >= 0 && y0 + y < OLED_HEIGHT) OLED_Display_SetPixel(display, (uint8_t)(x0 + x), (uint8_t)(y0 + y), color);
        if (x0 - x >= 0 && x0 - x < OLED_WIDTH && y0 + y >= 0 && y0 + y < OLED_HEIGHT) OLED_Display_SetPixel(display, (uint8_t)(x0 - x), (uint8_t)(y0 + y), color);
        if (x0 + x >= 0 && x0 + x < OLED_WIDTH && y0 - y >= 0 && y0 - y < OLED_HEIGHT) OLED_Display_SetPixel(display, (uint8_t)(x0 + x), (uint8_t)(y0 - y), color);
        if (x0 - x >= 0 && x0 - x < OLED_WIDTH && y0 - y >= 0 && y0 - y < OLED_HEIGHT) OLED_Display_SetPixel(display, (uint8_t)(x0 - x), (uint8_t)(y0 - y), color);
        if (x0 + y >= 0 && x0 + y < OLED_WIDTH && y0 + x >= 0 && y0 + x < OLED_HEIGHT) OLED_Display_SetPixel(display, (uint8_t)(x0 + y), (uint8_t)(y0 + x), color);
        if (x0 - y >= 0 && x0 - y < OLED_WIDTH && y0 + x >= 0 && y0 + x < OLED_HEIGHT) OLED_Display_SetPixel(display, (uint8_t)(x0 - y), (uint8_t)(y0 + x), color);
        if (x0 + y >= 0 && x0 + y < OLED_WIDTH && y0 - x >= 0 && y0 - x < OLED_HEIGHT) OLED_Display_SetPixel(display, (uint8_t)(x0 + y), (uint8_t)(y0 - x), color);
        if (x0 - y >= 0 && x0 - y < OLED_WIDTH && y0 - x >= 0 && y0 - x < OLED_HEIGHT) OLED_Display_SetPixel(display, (uint8_t)(x0 - y), (uint8_t)(y0 - x), color);
    }
}

static inline void OLED_Display_FillCircle(OLED_Display *display, int16_t x0, int16_t y0, int16_t r, OLED_Color color) {
    for (int16_t y = -r; y <= r; y++) {
        for (int16_t x = -r; x <= r; x++) {
            if (x * x + y * y <= r * r) {
                int16_t px = x0 + x;
                int16_t py = y0 + y;
                if (px >= 0 && px < OLED_WIDTH && py >= 0 && py < OLED_HEIGHT) {
                    OLED_Display_SetPixel(display, (uint8_t)px, (uint8_t)py, color);
                }
            }
        }
    }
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

// ===========================================================================
// Graphical Plot Rendering Functions for OLED Display
// ===========================================================================

// Mode 0: NEURON SCHEMATIC DIAGRAM & DASHBOARD
static void draw_mode0_diagram(void) {
    OLED_Display_DrawString(&oled, 0, 0, "NEURON DASHBOARD", OLED_WHITE);
    OLED_Display_DrawFastHLine(&oled, 0, 9, 128, OLED_WHITE);

    // Input x1 circle
    if (neuron_out_x1) {
        OLED_Display_FillCircle(&oled, 8, 22, 5, OLED_WHITE);
    } else {
        OLED_Display_DrawCircle(&oled, 8, 22, 5, OLED_WHITE);
    }

    // Input x2 circle
    if (neuron_out_x2) {
        OLED_Display_FillCircle(&oled, 8, 50, 5, OLED_WHITE);
    } else {
        OLED_Display_DrawCircle(&oled, 8, 50, 5, OLED_WHITE);
    }

    // Summation node (Sigma)
    OLED_Display_DrawCircle(&oled, 34, 36, 8, OLED_WHITE);
    OLED_Display_DrawFastHLine(&oled, 30, 36, 9, OLED_WHITE);
    OLED_Display_DrawFastVLine(&oled, 34, 32, 9, OLED_WHITE);

    // Weights w1 & w2 connection lines
    OLED_Display_DrawLine(&oled, 13, 22, 26, 31, OLED_WHITE);
    OLED_Display_DrawLine(&oled, 13, 50, 26, 41, OLED_WHITE);

    // Bias b line into summation node
    OLED_Display_DrawLine(&oled, 34, 12, 34, 28, OLED_WHITE);

    // Output line to result box
    OLED_Display_DrawLine(&oled, 42, 36, 52, 36, OLED_WHITE);

    // Result box
    if (neuron_out_z_color == NEURON_GREEN) {
        OLED_Display_FillRect(&oled, 52, 29, 10, 14, OLED_WHITE);
        OLED_Display_DrawChar(&oled, 54, 32, '1', OLED_BLACK);
    } else {
        OLED_Display_DrawRect(&oled, 52, 29, 10, 14, OLED_WHITE);
        OLED_Display_DrawChar(&oled, 54, 32, '0', OLED_WHITE);
    }

    // Text metrics on right
    char buf[32];
    snprintf(buf, sizeof(buf), "w1:%s", fmt_milli(neuron_out_w1));
    OLED_Display_DrawString(&oled, 66, 12, buf, OLED_WHITE);

    snprintf(buf, sizeof(buf), "w2:%s", fmt_milli(neuron_out_w2));
    OLED_Display_DrawString(&oled, 66, 22, buf, OLED_WHITE);

    snprintf(buf, sizeof(buf), "b :%s", fmt_milli(neuron_out_b));
    OLED_Display_DrawString(&oled, 66, 32, buf, OLED_WHITE);

    snprintf(buf, sizeof(buf), "z :%s", fmt_milli(neuron_out_z));
    OLED_Display_DrawString(&oled, 66, 42, buf, OLED_WHITE);

    snprintf(buf, sizeof(buf), "=>[%s]", neuron_out_z_color == NEURON_GREEN ? "TRUE " : "FALSE");
    OLED_Display_DrawString(&oled, 66, 52, buf, OLED_WHITE);
}

// Mode 1: WEIGHT 1 (w1) LINE GRAPH PLOT
static void draw_mode1_w1_graph(void) {
    // Graph box x=4..58, y=10..58
    OLED_Display_DrawRect(&oled, 4, 10, 54, 48, OLED_WHITE);

    // Horizontal zero axis at y=34
    for (int16_t x = 6; x < 56; x += 3) {
        OLED_Display_SetPixel(&oled, (uint8_t)x, 34, OLED_WHITE);
    }

    // Plot slope line y = w1 * x + b
    int16_t y0 = 34 - (int16_t)(((int32_t)neuron_out_b * 20) / 1000);
    int16_t y1 = 34 - (int16_t)(((int32_t)(neuron_out_w1 + neuron_out_b) * 20) / 1000);

    if (y0 < 11) y0 = 11;
    if (y0 > 57) y0 = 57;
    if (y1 < 11) y1 = 11;
    if (y1 > 57) y1 = 57;

    OLED_Display_DrawLine(&oled, 6, y0, 56, y1, OLED_WHITE);

    // Active input dot
    int16_t active_x = neuron_out_x1 ? 56 : 6;
    int16_t active_y = neuron_out_x1 ? y1 : y0;
    OLED_Display_FillCircle(&oled, active_x, active_y, 3, OLED_WHITE);

    // Labels & Info on Right
    char buf[32];
    OLED_Display_DrawString(&oled, 62, 0, "w1 GRAPH", OLED_WHITE);

    snprintf(buf, sizeof(buf), "w1: %s", fmt_milli(neuron_out_w1));
    OLED_Display_DrawString(&oled, 62, 12, buf, OLED_WHITE);

    snprintf(buf, sizeof(buf), "x1: %s", neuron_out_x1 ? "ON (1)" : "OFF(0)");
    OLED_Display_DrawString(&oled, 62, 22, buf, OLED_WHITE);

    snprintf(buf, sizeof(buf), "A : %s", fmt_cdeg(neuron_out_angle_w1));
    OLED_Display_DrawString(&oled, 62, 32, buf, OLED_WHITE);

    snprintf(buf, sizeof(buf), "y0: %s", fmt_milli(neuron_out_line_w1_at0));
    OLED_Display_DrawString(&oled, 62, 42, buf, OLED_WHITE);

    snprintf(buf, sizeof(buf), "y1: %s", fmt_milli(neuron_out_line_w1_at1));
    OLED_Display_DrawString(&oled, 62, 52, buf, OLED_WHITE);
}

// Mode 2: WEIGHT 2 (w2) LINE GRAPH PLOT
static void draw_mode2_w2_graph(void) {
    // Graph box x=4..58, y=10..58
    OLED_Display_DrawRect(&oled, 4, 10, 54, 48, OLED_WHITE);

    // Horizontal zero axis at y=34
    for (int16_t x = 6; x < 56; x += 3) {
        OLED_Display_SetPixel(&oled, (uint8_t)x, 34, OLED_WHITE);
    }

    // Plot slope line y = w2 * x + b
    int16_t y0 = 34 - (int16_t)(((int32_t)neuron_out_b * 20) / 1000);
    int16_t y1 = 34 - (int16_t)(((int32_t)(neuron_out_w2 + neuron_out_b) * 20) / 1000);

    if (y0 < 11) y0 = 11;
    if (y0 > 57) y0 = 57;
    if (y1 < 11) y1 = 11;
    if (y1 > 57) y1 = 57;

    OLED_Display_DrawLine(&oled, 6, y0, 56, y1, OLED_WHITE);

    // Active input dot
    int16_t active_x = neuron_out_x2 ? 56 : 6;
    int16_t active_y = neuron_out_x2 ? y1 : y0;
    OLED_Display_FillCircle(&oled, active_x, active_y, 3, OLED_WHITE);

    // Labels & Info on Right
    char buf[32];
    OLED_Display_DrawString(&oled, 62, 0, "w2 GRAPH", OLED_WHITE);

    snprintf(buf, sizeof(buf), "w2: %s", fmt_milli(neuron_out_w2));
    OLED_Display_DrawString(&oled, 62, 12, buf, OLED_WHITE);

    snprintf(buf, sizeof(buf), "x2: %s", neuron_out_x2 ? "ON (1)" : "OFF(0)");
    OLED_Display_DrawString(&oled, 62, 22, buf, OLED_WHITE);

    snprintf(buf, sizeof(buf), "A : %s", fmt_cdeg(neuron_out_angle_w2));
    OLED_Display_DrawString(&oled, 62, 32, buf, OLED_WHITE);

    snprintf(buf, sizeof(buf), "y0: %s", fmt_milli(neuron_out_line_w2_at0));
    OLED_Display_DrawString(&oled, 62, 42, buf, OLED_WHITE);

    snprintf(buf, sizeof(buf), "y1: %s", fmt_milli(neuron_out_line_w2_at1));
    OLED_Display_DrawString(&oled, 62, 52, buf, OLED_WHITE);
}

// Mode 3: 2D PLANE DECISION BOUNDARY MAP
static void draw_mode3_plane_map(void) {
    // Map bounding box x=6..54, y=10..58
    OLED_Display_DrawRect(&oled, 6, 10, 48, 48, OLED_WHITE);

    int16_t w1 = neuron_out_w1;
    int16_t w2 = neuron_out_w2;
    int16_t b  = neuron_out_b;

    // Pattern in z >= 0 region
    for (int16_t py = 12; py < 56; py += 3) {
        for (int16_t px = 8; px < 54; px += 3) {
            int32_t val_x2 = ((int32_t)(px - 8) * 1000) / 46;
            int32_t val_x1 = ((int32_t)(56 - py) * 1000) / 46;
            int32_t z = (w1 * val_x1) / 1000 + (w2 * val_x2) / 1000 + b;
            if (z >= 0) {
                OLED_Display_SetPixel(&oled, (uint8_t)px, (uint8_t)py, OLED_WHITE);
            }
        }
    }

    // Decision boundary line: w1*x1 + w2*x2 + b = 0
    int16_t pts_x[4], pts_y[4];
    uint8_t npts = 0;

    // Edge 1: x1 = 0 (bottom py=56) -> x2 = -b / w2
    if (w2 != 0) {
        int32_t x2_val = (- (int32_t)b * 1000) / w2;
        if (x2_val >= 0 && x2_val <= 1000) {
            pts_x[npts] = 8 + (int16_t)((x2_val * 46) / 1000);
            pts_y[npts] = 56;
            npts++;
        }
    }
    // Edge 2: x1 = 1 (top py=10) -> x2 = (-b - w1) / w2
    if (w2 != 0 && npts < 4) {
        int32_t x2_val = ((- (int32_t)b - w1) * 1000) / w2;
        if (x2_val >= 0 && x2_val <= 1000) {
            pts_x[npts] = 8 + (int16_t)((x2_val * 46) / 1000);
            pts_y[npts] = 10;
            npts++;
        }
    }
    // Edge 3: x2 = 0 (left px=8) -> x1 = -b / w1
    if (w1 != 0 && npts < 4) {
        int32_t x1_val = (- (int32_t)b * 1000) / w1;
        if (x1_val >= 0 && x1_val <= 1000) {
            pts_x[npts] = 8;
            pts_y[npts] = 56 - (int16_t)((x1_val * 46) / 1000);
            npts++;
        }
    }
    // Edge 4: x2 = 1 (right px=54) -> x1 = (-b - w2) / w1
    if (w1 != 0 && npts < 4) {
        int32_t x1_val = ((- (int32_t)b - w2) * 1000) / w1;
        if (x1_val >= 0 && x1_val <= 1000) {
            pts_x[npts] = 54;
            pts_y[npts] = 56 - (int16_t)((x1_val * 46) / 1000);
            npts++;
        }
    }

    if (npts >= 2) {
        OLED_Display_DrawLine(&oled, pts_x[0], pts_y[0], pts_x[1], pts_y[1], OLED_WHITE);
    }

    // 4 Corner Dots
    OLED_Display_FillCircle(&oled, 8, 56, 2, OLED_WHITE);  // (0,0)
    OLED_Display_FillCircle(&oled, 8, 10, 2, OLED_WHITE);  // (1,0)
    OLED_Display_FillCircle(&oled, 54, 56, 2, OLED_WHITE); // (0,1)
    OLED_Display_FillCircle(&oled, 54, 10, 2, OLED_WHITE); // (1,1)

    // Highlight active corner
    int16_t cur_px = neuron_out_x2 ? 54 : 8;
    int16_t cur_py = neuron_out_x1 ? 10 : 56;
    OLED_Display_DrawCircle(&oled, cur_px, cur_py, 4, OLED_WHITE);

    // Text on Right
    char buf[32];
    OLED_Display_DrawString(&oled, 60, 0, "PLANE MAP", OLED_WHITE);

    snprintf(buf, sizeof(buf), "z00:%s", fmt_milli(neuron_out_z00));
    OLED_Display_DrawString(&oled, 60, 12, buf, OLED_WHITE);

    snprintf(buf, sizeof(buf), "z10:%s", fmt_milli(neuron_out_z10));
    OLED_Display_DrawString(&oled, 60, 22, buf, OLED_WHITE);

    snprintf(buf, sizeof(buf), "z01:%s", fmt_milli(neuron_out_z01));
    OLED_Display_DrawString(&oled, 60, 32, buf, OLED_WHITE);

    snprintf(buf, sizeof(buf), "z11:%s", fmt_milli(neuron_out_z11));
    OLED_Display_DrawString(&oled, 60, 42, buf, OLED_WHITE);

    snprintf(buf, sizeof(buf), "z :%s", fmt_milli(neuron_out_z));
    OLED_Display_DrawString(&oled, 60, 52, buf, OLED_WHITE);
}

// Mode 4: CORNER HEIGHTS BAR CHART PLOT
static void draw_mode4_corner_bars(void) {
    OLED_Display_DrawString(&oled, 0, 0, "CORNER HEIGHTS z", OLED_WHITE);
    OLED_Display_DrawFastHLine(&oled, 0, 9, 128, OLED_WHITE);

    // Baseline at y=36
    OLED_Display_DrawFastHLine(&oled, 4, 36, 74, OLED_WHITE);

    int16_t z_vals[4] = {neuron_out_z00, neuron_out_z10, neuron_out_z01, neuron_out_z11};
    int16_t bar_x[4] = {10, 28, 46, 64};
    const char *labels[4] = {"00", "10", "01", "11"};

    for (uint8_t i = 0; i < 4; i++) {
        int16_t zv = z_vals[i];
        int16_t h = (int16_t)(((int32_t)abs(zv) * 20) / 1000);
        if (h > 24) h = 24;

        if (zv >= 0) {
            OLED_Display_FillRect(&oled, bar_x[i], 36 - h, 10, h + 1, OLED_WHITE);
        } else {
            OLED_Display_FillRect(&oled, bar_x[i], 36, 10, h + 1, OLED_WHITE);
        }

        // Outline highlight on active corner bar
        if ((i == 0 && !neuron_out_x1 && !neuron_out_x2) ||
            (i == 1 && neuron_out_x1 && !neuron_out_x2)  ||
            (i == 2 && !neuron_out_x1 && neuron_out_x2)  ||
            (i == 3 && neuron_out_x1 && neuron_out_x2)) {
            OLED_Display_DrawRect(&oled, bar_x[i] - 2, 10, 14, 52, OLED_WHITE);
        }

        OLED_Display_DrawString(&oled, bar_x[i] - 1, 56, labels[i], OLED_WHITE);
    }

    // Right text metrics (x=80..127)
    char buf[32];
    snprintf(buf, sizeof(buf), "w1:%s", fmt_milli(neuron_out_w1));
    OLED_Display_DrawString(&oled, 80, 12, buf, OLED_WHITE);

    snprintf(buf, sizeof(buf), "w2:%s", fmt_milli(neuron_out_w2));
    OLED_Display_DrawString(&oled, 80, 22, buf, OLED_WHITE);

    snprintf(buf, sizeof(buf), "b :%s", fmt_milli(neuron_out_b));
    OLED_Display_DrawString(&oled, 80, 32, buf, OLED_WHITE);

    snprintf(buf, sizeof(buf), "z :%s", fmt_milli(neuron_out_z));
    OLED_Display_DrawString(&oled, 80, 42, buf, OLED_WHITE);

    snprintf(buf, sizeof(buf), "=>[%s]", neuron_out_z_color == NEURON_GREEN ? "TRUE " : "FALSE");
    OLED_Display_DrawString(&oled, 80, 52, buf, OLED_WHITE);
}

// Update OLED screen with selected visual plot mode
static void update_oled_insights(void) {
    sync_neuron_data();
    OLED_Display_Reset(&oled);

    switch (oled_table_mode) {
    case 0:
        draw_mode0_diagram();
        break;
    case 1:
        draw_mode1_w1_graph();
        break;
    case 2:
        draw_mode2_w2_graph();
        break;
    case 3:
        draw_mode3_plane_map();
        break;
    case 4:
        draw_mode4_corner_bars();
        break;
    }

    OLED_Display_Update(&oled);
}

// Draw visual LED light bars for 3 servos and new OLED table control row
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
    // Servo 2 on L1 (PC5) -> SERVO_PWM_TIM2_CH1
    s0 = servo_init(R0, SERVO_PWM_TIM1_CH1, slot_pos[s0_slot], 1);
    s1 = servo_init(R1, SERVO_PWM_TIM1_CH2, slot_pos_for_reverse[s1_slot], 1);
    s2 = servo_init(L1, SERVO_PWM_TIM2_CH1, slot_pos[s2_slot], 1);

    servo_t* active_servos[3] = {s0, s1, s2};

    printf("\r\n===================================================\r\n");
    printf("  InspireRV Servo Control with Graphical OLED Insights\r\n");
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
                if (col <= 4) { // Cols 0..4: Select OLED Plot Mode 0..4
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
            // JOY 2: Previous OLED Plot Mode
            else if (JOY_2_pressed()) {
                oled_table_mode = (oled_table_mode + 4) % 5;
                updated_oled = true;
            }
            // JOY 8: Next OLED Plot Mode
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
