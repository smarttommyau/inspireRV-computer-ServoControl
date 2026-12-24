#ifndef _FUNCONFIG_H
#define _FUNCONFIG_H

#define CH32V003 1
#define FUNCONF_USE_DEBUGPRINTF 0
#define FUNCONF_USE_UARTPRINTF 1
#define FUNCONF_UART_PRINTF_BAUD 115200
#define horizontalButtons 8
#define verticalButtons 8
#define NUM_LEDS (horizontalButtons * verticalButtons)

#define FUNCONF_SYSTICK_USE_HCLK 1
#define INTERNAL_INSPIRE_MATRIX 1

// SH1106 I2C OLED display configuration
#define OLED_WIDTH       128
#define OLED_HEIGHT      64
#define OLED_I2C_ADDR    0x3C   // 7-bit address
#define OLED_COL_OFFSET  2      // SH1106 132-column RAM offset for 128px panel
#define OLED_CONTRAST    0xFF
#define OLED_PRECHARGE   0x1F
#define OLED_ENABLE_TEXT 1      // 1 = include font & text functions

#endif

/**
 * Board Servo Pin Definitions:
 * R0 = PC6
 * R1 = PC7
 * L0 = PA1
 * L1 = PC5
 */
#define R0  GPIOv_from_PORT_PIN(GPIO_port_C, 6)
#define R1  GPIOv_from_PORT_PIN(GPIO_port_C, 7)
#define L0  GPIOv_from_PORT_PIN(GPIO_port_A, 1)
#define L1  GPIOv_from_PORT_PIN(GPIO_port_C, 5)
