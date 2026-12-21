#define CH32V003_I2C_IMPLEMENTATION

#include <stdio.h>
#include "funconfig.h"
#include "../ch32v003fun/ch32v003fun.h"
#include "../ch32v003fun/SH1106_oled_i2c.h"

static OLED_Display oled;

int main(void) {
    SystemInit();
    i2c_init();

    printf("\r\nI2C OLED Display Test (%s %dx%d, addr=0x%02X)\r\n",
        OLED_DRIVER_MODEL, OLED_WIDTH, OLED_HEIGHT, OLED_I2C_ADDR);

    i2c_result_e res = OLED_Display_Init(&oled, OLED_I2C_ADDR);
    if (res != I2C_RESULT_OK) {
        printf("OLED init failed! i2c_result=%d\r\n", res);
        while (1) {
            Delay_Ms(500);
        }
    }

    OLED_Display_Reset(&oled);
    OLED_Display_DrawString(&oled, 28, 28, "Hello World!", OLED_WHITE);
    OLED_Display_Update(&oled);

    printf("Displayed: Hello World!\r\n");

    while (1) {
        Delay_Ms(1000);
    }

    return 0;
}
