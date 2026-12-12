.PHONY:flash
flash:logger2.hex
	avrdude -p m328p -c arduino -P COM7 -b 115200 -U flash:w:logger2.hex
logger2.elf:logger2.c 
	avr-gcc -mmcu=atmega328p -Os -o logger2.elf logger2.c -DF_CPU=16000000UL  

logger2.hex:logger2.elf
	avr-objcopy -O ihex logger2.elf logger2.hex 
	
	

