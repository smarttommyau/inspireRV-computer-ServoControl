TARGET:= i2c_oled_display_test
CH32V003FUN?= ../ch32v003fun
include $(CH32V003FUN)/ch32v003fun.mk

ifeq ($(OS),Windows_NT)
	RM = del /Q /F
else
	RM = rm -f
endif

clean:
	$(RM) $(TARGET).elf $(TARGET).hex $(TARGET).bin $(TARGET).map $(TARGET).lst \
		$(TARGET).o $(TARGET).d $(TARGET).srec $(TARGET).sym $(TARGET).lss \
		generated_*.ld || true
