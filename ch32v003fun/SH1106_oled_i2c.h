#ifndef SH1106_OLED_I2C_H
#define SH1106_OLED_I2C_H

/**
 * @file SH1106_oled_i2c.h
 * @brief SH1106 I2C OLED display driver for CH32V003,
 *        modeled after inspire3d_display.h.
 *
 * User-defined specs must be placed in funconfig.h before using this driver:
 *   - OLED_WIDTH        Display width in pixels (e.g. 128)
 *   - OLED_HEIGHT       Display height in pixels (e.g. 64)
 *   - OLED_COL_OFFSET   Controller RAM column offset (e.g. 2 for SH1106)
 *   - OLED_CONTRAST     Initial contrast value (0x00..0xFF)
 *   - OLED_PRECHARGE    Pre-charge period command value (e.g. 0x1F or 0x22)
 *   - OLED_ENABLE_TEXT  Optional: set to 1 to include font and text helpers
 *                       (OLED_Display_DrawChar / OLED_Display_DrawString)
 *   - OLED_EXTERNAL_VCC Optional: define for external VCC mode instead of
 *                       internal DC/DC charge pump
 */

#include <stdint.h>
#include <string.h>
#include "funconfig.h"
#include "ch32v003_i2c.h"

#define OLED_DRIVER_MODEL "SH1106"

#ifndef OLED_WIDTH
#error "OLED_WIDTH must be defined in funconfig.h"
#endif
#ifndef OLED_HEIGHT
#error "OLED_HEIGHT must be defined in funconfig.h"
#endif
#ifndef OLED_COL_OFFSET
#error "OLED_COL_OFFSET must be defined in funconfig.h"
#endif
#ifndef OLED_CONTRAST
#error "OLED_CONTRAST must be defined in funconfig.h"
#endif
#ifndef OLED_PRECHARGE
#error "OLED_PRECHARGE must be defined in funconfig.h"
#endif

#define OLED_PAGES (OLED_HEIGHT / 8)

// I2C control bytes
#define OLED_CTRL_CMD           0x00    // Co = 0, D/C# = 0 (command stream)
#define OLED_CTRL_DATA          0x40    // Co = 0, D/C# = 1 (GDDRAM data stream)

// ===========================================================================
// SH1106 Commands
// extract from datasheet https://cdn.sparkfun.com/assets/2/6/8/9/7/1.3inch-SH1106-OLED_Datasheet.pdf
// ===========================================================================
#define OLED_CMD_SET_LOW_COL        0x00    // 0x00..0x0F
#define OLED_CMD_SET_HIGH_COL       0x10    // 0x10..0x1F
#define OLED_CMD_SET_PUMP_VOLT_8V   0x32    // VPP = 8V
#define OLED_CMD_SET_PUMP_VOLT_9V   0x33    // VPP = 9V
#define OLED_CMD_SET_START_LINE     0x40    // 0x40..0x7F
#define OLED_CMD_SET_CONTRAST       0x81
#define OLED_CMD_SEG_REMAP_NORMAL   0xA0    // Column 0 -> SEG0
#define OLED_CMD_SEG_REMAP_INV      0xA1    // Column 127 -> SEG0
#define OLED_CMD_ENTIRE_DISP_OFF    0xA4    // Resume RAM content display
#define OLED_CMD_ENTIRE_DISP_ON     0xA5    // Force all pixels ON
#define OLED_CMD_NORMAL_DISPLAY     0xA6    // 1 = pixel ON
#define OLED_CMD_INVERSE_DISPLAY    0xA7    // 0 = pixel ON
#define OLED_CMD_SET_MULTIPLEX      0xA8
#define OLED_CMD_SET_CHARGE_PUMP    0xAD    // 0x8B = internal VCC, 0x8A = external VCC
#define OLED_CMD_DISPLAY_OFF        0xAE
#define OLED_CMD_DISPLAY_ON         0xAF
#define OLED_CMD_SET_PAGE_ADDR      0xB0    // 0xB0..0xB7
#define OLED_CMD_COM_SCAN_INC       0xC0    // Normal COM scan
#define OLED_CMD_COM_SCAN_DEC       0xC8    // Remapped COM scan
#define OLED_CMD_SET_DISPLAY_OFFSET 0xD3
#define OLED_CMD_SET_CLK_DIV        0xD5
#define OLED_CMD_SET_PRECHARGE      0xD9
#define OLED_CMD_SET_COM_PINS       0xDA
#define OLED_CMD_SET_VCOMH          0xDB

// ===========================================================================
// Types
// ===========================================================================
typedef enum OLED_Color {
    OLED_BLACK = 0,
    OLED_WHITE = 1
} OLED_Color;

typedef struct OLED_Display {
    uint8_t buffer[OLED_PAGES][OLED_WIDTH]; // Monochrome framebuffer
    uint8_t addr;                           // 7-bit I2C slave address
    uint8_t col_offset;                     // Controller RAM column offset
    uint8_t contrast;                       // Contrast (0..255)
    uint8_t inverted;                       // 0 = normal, 1 = inverted
} OLED_Display;

#if defined(OLED_ENABLE_TEXT) && OLED_ENABLE_TEXT
#include "../data/oled_font.h"
#endif

// ===========================================================================
// Low-level I2C Helpers
// ===========================================================================
static inline i2c_result_e OLED_Display_SendCommand(OLED_Display *display, uint8_t cmd) {
    return i2c_write(display->addr, OLED_CTRL_CMD, I2C_REGADDR_1B, &cmd, 1);
}

static inline i2c_result_e OLED_Display_SendCommands(OLED_Display *display, uint8_t *cmds, uint8_t len) {
    return i2c_write(display->addr, OLED_CTRL_CMD, I2C_REGADDR_1B, cmds, len);
}

// ===========================================================================
// Coordinate Helpers
// ===========================================================================
static inline void OLED_Display_Coords2PageBit(uint8_t y, uint8_t *page, uint8_t *mask) {
    *page = y >> 3;
    *mask = (uint8_t)(1U << (y & 0x07));
}

// ===========================================================================
// Core Display API
// ===========================================================================
static inline i2c_result_e OLED_Display_Update(OLED_Display *display);
static inline void OLED_Display_Reset(OLED_Display *display);
static inline i2c_result_e OLED_Display_Clear(OLED_Display *display);

static inline i2c_result_e OLED_Display_Init(OLED_Display *display, uint8_t addr) {
    display->addr = addr;
    display->col_offset = OLED_COL_OFFSET;
    display->contrast = OLED_CONTRAST;
    display->inverted = 0;

    uint8_t init_cmds[] = {
        OLED_CMD_DISPLAY_OFF,
        (uint8_t)(OLED_CMD_SET_LOW_COL  | (display->col_offset & 0x0F)),
        (uint8_t)(OLED_CMD_SET_HIGH_COL | ((display->col_offset >> 4) & 0x0F)),
        OLED_CMD_SET_START_LINE | 0x00,
        OLED_CMD_SET_PAGE_ADDR  | 0x00,
        OLED_CMD_SET_CONTRAST, OLED_CONTRAST,
        OLED_CMD_SEG_REMAP_INV,
        OLED_CMD_NORMAL_DISPLAY,
        OLED_CMD_SET_MULTIPLEX, (uint8_t)(OLED_HEIGHT - 1),
#ifdef OLED_EXTERNAL_VCC
        OLED_CMD_SET_CHARGE_PUMP, 0x8A,
        OLED_CMD_SET_PUMP_VOLT_8V,
#else
        OLED_CMD_SET_CHARGE_PUMP, 0x8B,
        OLED_CMD_SET_PUMP_VOLT_9V,
#endif
        OLED_CMD_COM_SCAN_DEC,
        OLED_CMD_SET_DISPLAY_OFFSET, 0x00,
        OLED_CMD_SET_CLK_DIV, 0x80,
        OLED_CMD_SET_PRECHARGE, OLED_PRECHARGE,
        OLED_CMD_SET_COM_PINS, 0x12,
        OLED_CMD_SET_VCOMH, 0x40
    };

    Delay_Ms(100);

    i2c_result_e res = OLED_Display_SendCommands(display, init_cmds, sizeof(init_cmds));
    if (res != I2C_RESULT_OK) {
        return res;
    }

    res = OLED_Display_Clear(display);
    if (res != I2C_RESULT_OK) {
        return res;
    }

    Delay_Ms(100);
    return OLED_Display_SendCommand(display, OLED_CMD_DISPLAY_ON);
}

static inline void OLED_Display_SetPixel(OLED_Display *display, uint8_t x, uint8_t y, OLED_Color color) {
    if (x >= OLED_WIDTH || y >= OLED_HEIGHT) {
        return;
    }
    uint8_t page, mask;
    OLED_Display_Coords2PageBit(y, &page, &mask);
    if (color == OLED_WHITE) {
        display->buffer[page][x] |= mask;
    } else {
        display->buffer[page][x] &= (uint8_t)(~mask);
    }
}

static inline void OLED_Display_SetBGColor(OLED_Display *display, OLED_Color color) {
    uint8_t fill = (color == OLED_WHITE) ? 0xFF : 0x00;
    memset(display->buffer, fill, sizeof(display->buffer));
}

static inline i2c_result_e OLED_Display_SetBrightness(OLED_Display *display, uint8_t contrast) {
    display->contrast = contrast;
    uint8_t cmds[2] = {OLED_CMD_SET_CONTRAST, contrast};
    return OLED_Display_SendCommands(display, cmds, 2);
}

static inline i2c_result_e OLED_Display_SetInvert(OLED_Display *display, uint8_t invert) {
    display->inverted = invert ? 1 : 0;
    return OLED_Display_SendCommand(display,
        display->inverted ? OLED_CMD_INVERSE_DISPLAY : OLED_CMD_NORMAL_DISPLAY);
}

static inline i2c_result_e OLED_Display_SetPower(OLED_Display *display, uint8_t on) {
    return OLED_Display_SendCommand(display, on ? OLED_CMD_DISPLAY_ON : OLED_CMD_DISPLAY_OFF);
}

static inline i2c_result_e OLED_Display_Update(OLED_Display *display) {
    for (uint8_t page = 0; page < OLED_PAGES; page++) {
        uint8_t cmds[3] = {
            (uint8_t)(OLED_CMD_SET_PAGE_ADDR | page),
            (uint8_t)(OLED_CMD_SET_LOW_COL  | (display->col_offset & 0x0F)),
            (uint8_t)(OLED_CMD_SET_HIGH_COL | ((display->col_offset >> 4) & 0x0F))
        };
        i2c_result_e res = OLED_Display_SendCommands(display, cmds, 3);
        if (res != I2C_RESULT_OK) {
            return res;
        }
        res = i2c_write(display->addr, OLED_CTRL_DATA, I2C_REGADDR_1B, display->buffer[page], OLED_WIDTH);
        if (res != I2C_RESULT_OK) {
            return res;
        }
    }
    return I2C_RESULT_OK;
}

static inline void OLED_Display_Reset(OLED_Display *display) {
    OLED_Display_SetBGColor(display, OLED_BLACK);
}

static inline i2c_result_e OLED_Display_Clear(OLED_Display *display) {
    OLED_Display_Reset(display);
    return OLED_Display_Update(display);
}

// ===========================================================================
// Canvas Rendering
// ===========================================================================
/**
 * @brief Draw a custom-size row-major 2D array (0 = black, non-zero = white)
 *        onto the framebuffer starting at (x, y).
 *        Pass a 2D array as (const uint8_t *)sprite.
 */
static inline void OLED_Display_PrintCanvas(
    OLED_Display *display,
    uint8_t x,
    uint8_t y,
    uint8_t width,
    uint8_t height,
    const uint8_t *canvas
) {
    for (uint8_t row = 0; row < height; row++) {
        uint16_t py = (uint16_t)y + row;
        if (py >= OLED_HEIGHT) {
            break;
        }
        for (uint8_t col = 0; col < width; col++) {
            uint16_t px = (uint16_t)x + col;
            if (px >= OLED_WIDTH) {
                break;
            }
            OLED_Color color = canvas[(uint16_t)row * width + col] ? OLED_WHITE : OLED_BLACK;
            OLED_Display_SetPixel(display, (uint8_t)px, (uint8_t)py, color);
        }
    }
}

#if defined(OLED_ENABLE_TEXT) && OLED_ENABLE_TEXT
// ===========================================================================
// Text Rendering Helpers
// ===========================================================================
static inline void OLED_Display_DrawChar(OLED_Display *display, uint8_t x, uint8_t y, char c, OLED_Color color) {
    if (c < 0x20 || c > 0x7E) {
        c = ' ';
    }
    const uint8_t *glyph = oled_font_5x7[(uint8_t)(c - 0x20)];
    OLED_Color bg = (color == OLED_WHITE) ? OLED_BLACK : OLED_WHITE;

    for (uint8_t col = 0; col < OLED_FONT_WIDTH; col++) {
        uint8_t bits = glyph[col];
        for (uint8_t row = 0; row < OLED_FONT_HEIGHT; row++) {
            OLED_Display_SetPixel(display, (uint8_t)(x + col), (uint8_t)(y + row),
                (bits & (1U << row)) ? color : bg);
        }
    }
    // 1-pixel spacing column
    for (uint8_t row = 0; row < OLED_FONT_HEIGHT; row++) {
        OLED_Display_SetPixel(display, (uint8_t)(x + OLED_FONT_WIDTH), (uint8_t)(y + row), bg);
    }
}

static inline void OLED_Display_DrawString(OLED_Display *display, uint8_t x, uint8_t y, const char *str, OLED_Color color) {
    uint8_t cur_x = x;
    uint8_t cur_y = y;

    while (*str != '\0') {
        if (*str == '\n') {
            cur_x = x;
            cur_y = (uint8_t)(cur_y + OLED_FONT_HEIGHT + 1);
            str++;
            continue;
        }
        if ((uint16_t)cur_x + OLED_FONT_WIDTH + 1 > OLED_WIDTH) {
            cur_x = x;
            cur_y = (uint8_t)(cur_y + OLED_FONT_HEIGHT + 1);
        }
        if (cur_y + OLED_FONT_HEIGHT > OLED_HEIGHT) {
            break;
        }
        OLED_Display_DrawChar(display, cur_x, cur_y, *str, color);
        cur_x = (uint8_t)(cur_x + OLED_FONT_WIDTH + 1);
        str++;
    }
}
#endif // OLED_ENABLE_TEXT

#endif // SH1106_OLED_I2C_H
