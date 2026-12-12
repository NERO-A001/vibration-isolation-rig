
#include <avr/io.h>
#include <stdio.h>
#include <util/delay.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#define MPU_A 0x68
#define MPU_B 0X69



int uart_put_char(char c, FILE *stream);
uint8_t twi_read_ack();
void mpu_setting(uint8_t address);
uint8_t mpu_read_burst(uint8_t reg, uint8_t *buf, uint8_t n, uint8_t address);
uint8_t mpu_read(uint8_t reg, uint8_t address);
void mpu_write(uint8_t reg, uint8_t value, uint8_t address);
void frame(uint8_t id, uint16_t count, uint8_t *dbp);
void uart_init();
void uart_send(char c);
uint8_t twi_start();
uint8_t twi_write(uint8_t data);
uint8_t twi_read_nack();
void twi_recover();
void twi_stop();
void pwm();
volatile uint8_t ready_a, ready_b;
volatile uint16_t count_a, count_b, last_change;
uint8_t bus_error, fail_status;
uint8_t duty[15] = {255, 240, 225, 210, 195, 180, 170, 160, 150, 140, 130, 120};
ISR(INT0_vect){
	if((PIND & (1<<2)) == (1<<2)){
		count_a++;
		ready_a = 1;
	}
	EIFR = (1<<INTF0);
}
ISR(INT1_vect){
	if((PIND & (1<<3)) == (1<<3)){
		count_b++;
		ready_b = 1;
	}
	EIFR = (1<<INTF1);
}
static FILE uart_out = FDEV_SETUP_STREAM(uart_put_char,NULL, _FDEV_SETUP_WRITE);


int main(){
	int i, step = 0;
	DDRD |= (1<<4) | (1<<7);
	PORTD &= ~(1<<4);
	PORTD &= ~(1<<7);
	uint8_t buf[6], nfail, why1 = 0, why2 = 0;
	uint16_t copy, count = 0;
	uart_init();
	stdout = &uart_out;
	printf("start \n");
	_delay_ms(5);
	TWBR = 12;
	TWSR = 0;
	twi_recover();
	mpu_setting(MPU_A);
	mpu_setting(MPU_B);
	pwm();
	for(i = 0, last_change = 0; i<15; i++){
		while(OCR1A < duty[0]){
			OCR1A++;
			_delay_ms(10);
		}
	}
	printf("BEGIN\n");
	_delay_ms(5);
	EICRA |= (1<<ISC01) | (1<<ISC00);
	EICRA |= (1<<ISC11) | (1<<ISC10);
	sei();
	EIFR = (1 << INTF0);
	EIFR = (1 << INTF1);
	EIMSK |= (1<<INT0);
	EIMSK |= (1<<INT1);
	while(1){
		if(ready_a == 1){
			ready_a = 0;
			ATOMIC_BLOCK(ATOMIC_RESTORESTATE){
				copy = count_a;
			}
			while((PIND & (1<<2)) != 0 && count<2000){
				count++;
			} 
			count = 0;
			nfail = 0;
			if((mpu_read_burst(0x3B, buf, 6, MPU_A)) == 0){
				PORTD |= (1<<4);
				frame(0, copy, buf);
				PORTD &= ~(1<<4);
			} 
			else{
				why1 = fail_status;
				nfail = 1;
				if((mpu_read_burst(0x3B, buf, 6, MPU_A)) == 0){
					PORTD |= (1<<4);
					frame(0, copy, buf);
					PORTD &= ~(1<<4);
				}
				else{
					why2 = fail_status;
					nfail = 2;
				}
			}
			if(nfail > 0){
				frame(2, why1, buf);
			}
			if(nfail ==2){
				frame(2, why2, buf);
			}
		}
		if(ready_b == 1){
			ready_b = 0;
			ATOMIC_BLOCK(ATOMIC_RESTORESTATE){
				copy = count_b;
			}
			if(copy - last_change >= 4000){
				step++;
				last_change = copy;
			}
			if(step <15){
				OCR1A = duty[step];
			}
			else{
				OCR1A = 0;
			}
			while((PIND & (1<<3)) != 0 && count<2000){
				count++;
			}
			count = 0;
			nfail = 0;
			if((mpu_read_burst(0x3B, buf, 6, MPU_B)) == 0){
				PORTD |= (1<<7);
				frame(1, copy, buf);
				PORTD &= ~(1<<7);
			} 
			else{
				why1 = fail_status;
				nfail = 1;
				if((mpu_read_burst(0x3B, buf, 6, MPU_B)) == 0){
					PORTD |= (1<<7);
					frame(1, copy, buf);
					PORTD &= ~(1<<7);
				}
				else{
					why2 = fail_status;
					nfail = 2;
				}
			}
			if(nfail > 0){
				frame(2, 256+why1, buf);
			}
			if(nfail ==2){
				frame(2, 256+why2, buf);
			}

		}
	}		
}

void pwm(){
	OCR1A = 0;
	TCCR1A |= (1<<COM1A1) | (1<<WGM10);
	TCCR1B |= (1<<CS10);
	DDRB |= (1<<1);
}
void twi_recover(){
	int i;
	TWCR = 0;
	for(i = 0; i<9; i++){
		if((PINC & (1<<4)) == (1<<4)){
			break;
		}
		else{
			DDRC |= (1<<5);
			_delay_us(5);
			DDRC &= ~(1<<5);
			_delay_us(5);
		}
	}
	DDRC |= (1<<4);
	_delay_us(5);
	DDRC &= ~(1<<4);
	_delay_us(5);
	TWCR = (1<<TWEN);
}
	
void frame(uint8_t id, uint16_t count, uint8_t *dbp){
	uint8_t sum;
	int i;
	sum = 0;
	uart_send(0xA5);
	uart_send(0x5A);
	uart_send(id);
	sum +=id;
	uart_send(count>>8);
	sum += (count>>8);
	uart_send(count & 0xFF);
	sum += (count & 0xFF);
	for(i = 0; i < 6; dbp++, i++){
		uart_send(*dbp);
		sum += *dbp;
	}
	uart_send(sum);
}
	
	

void mpu_setting(uint8_t address){
	printf("This is sensor %#x\n", address);
	_delay_ms(5);
	mpu_write(0x6B, 0x80, address);
	_delay_ms(100);
	printf("After reset: %#x\n",mpu_read(0x6B, address));
	_delay_ms(5);
	mpu_write(0x6B, 0x01, address);
	mpu_write(0x19, 1, address);
	mpu_write(0x1A, 1, address);
	mpu_write(0x1B, 0x00, address);
	mpu_write(0x1C, 0x00, address);
	mpu_write(0x38, 0x01, address);
	printf("INT_PIN_CFG: %#x\n", mpu_read(0x37, address));
	_delay_ms(5);
	printf("GYRO_CONFIG: %#x\n", mpu_read(0x1B, address));
	_delay_ms(5);
	printf("ACCEL_CONFIG: %#x\n", mpu_read(0x1C, address));
	_delay_ms(5);
	printf("INT_ENABLE: %#x\n", mpu_read(0x38, address));
	_delay_ms(5);
	printf("WHO_AM_I: %#x\n", mpu_read(0x75, address));
	_delay_ms(5);
	printf("PWR_MGMT_1: %#x\n", mpu_read(0x6B, address));
	_delay_ms(5);
	printf("CONFIG: %#04x\n", mpu_read(0x1A, address));
	_delay_ms(5);
	printf("SMPLRT_DIV: %#x\n", mpu_read(0x19, address));
	_delay_ms(5);
}
	
uint8_t twi_read_ack(){
	uint8_t status;
	uint16_t count = 0;
	TWCR = (1<<TWINT) | (1<<TWEA) | (1<<TWEN);
	while((TWCR & (1<<TWINT)) == 0 && count<2000){
		count++;
	}
	if(count==2000){
		fail_status = 0xFF;
		bus_error = 1;
		return fail_status;
	}
	status = TWSR & 0xF8;
	if(status != 0x50){
		fail_status = status;
		bus_error = 1;
	}

	return TWDR;	
}	
uint8_t mpu_read_burst(uint8_t reg, uint8_t *buf, uint8_t n, uint8_t address){
	bus_error = 0;
	uint8_t status, write_byte, read_byte;
	int i;
	write_byte = address<<1;
	read_byte = (1<<0) | (address<<1);
	status = twi_start();
	if((status != 0x08)){
		fail_status = status;
		twi_recover();
		return 1;
	}
	status = twi_write(write_byte);
	if(status != 0x18){
		fail_status = status;
		twi_recover();
		return 1;
	}
	status = twi_write(reg);
	if(status != 0x28){
		fail_status = status;
		twi_recover();
		return 1;
	}
	status = twi_start();
	if((status != 0x10)){
		fail_status = status;
		twi_recover();
		return 1;
	}
	status = twi_write(read_byte);
	if(status != 0X40){
		fail_status = status;
		twi_recover();
		return 1;
	}
	for(i = 0; i <= n-2;i++){
		buf[i] = twi_read_ack();
		if(bus_error == 1){
		twi_recover();
		return 1;
	}
	}
	buf[n-1] = twi_read_nack();
	if(bus_error == 1){
		twi_recover();
		return 1;
	}
	twi_stop();
	return 0;
}

	
	

void mpu_write(uint8_t reg, uint8_t value, uint8_t address){
	uint8_t status, write_byte;
	write_byte = address<<1;
	status = twi_start();
	if((status != 0x08)){
		printf("start failed, %#x\n", status);
		twi_stop();
		while(1){
		}
	}
	status = twi_write(write_byte);
	if(status != 0x18){
		printf("write to %#x failed, status %#x.\n", write_byte, status);
		twi_stop();
		while(1){
		}
	}
	status = twi_write(reg);
	if(status != 0x28){
		printf("write to register failed, status %#x.\n", status);
		twi_stop();
		while(1){
		}
	}
	status = twi_write(value);
	if(status != 0x28){
		printf("write to value failed, status %#x.\n", status);
		twi_stop();
		while(1){
		}
	}
	twi_stop();
}
uint8_t mpu_read(uint8_t reg, uint8_t address){
	uint8_t status, byte, write_byte, read_byte;
	write_byte = address<<1;
	read_byte = (1<<0) | (address <<1);
	status = twi_start();
	if((status != 0x08)){
		printf("start failed, %#x\n", status);
		twi_stop();
		while(1){
		}
	}
	status = twi_write(write_byte);
	if(status != 0x18){
		printf("write to %#x failed, status %#x.\n", write_byte, status);
		twi_stop();
		while(1){
		}
	}
	status = twi_write(reg);
	if(status != 0x28){
		printf("write to register failed, status %#x.\n", status);
		twi_stop();
		while(1){
		}
	}
	status = twi_start();
	if((status != 0x10)){
		printf("start failed, %#x\n", status);
		twi_stop();
		while(1){
		}
	}
	status = twi_write(read_byte);
	if(status != 0X40){
		printf("write to d register failed, status %#x.\n", status);
		twi_stop();
		while(1){
		}
	}
	byte = twi_read_nack();
	twi_stop();
	return byte;
}

uint8_t twi_start(){
	uint16_t count = 0;
	TWCR = (1<<TWINT) | (1<<TWSTA) | (1<<TWEN);
	while((TWCR & (1<<TWINT)) == 0 && count<2000){
		count++;
	}
	if(count ==2000){
		fail_status = 0xFF;
		return fail_status;
	}
	return TWSR & 0xF8;
}

uint8_t twi_write(uint8_t data){
	uint16_t count = 0;
	TWDR = data;
	TWCR = (1<<TWINT) | (1<<TWEN);
	while((TWCR & (1<<TWINT)) == 0 && count<2000){
		count++;
	}
	if(count == 2000){
		fail_status = 0xFF;
		return fail_status;
	}
	return TWSR & 0xF8;
}

uint8_t twi_read_nack(){
	uint8_t status;
	uint16_t count = 0;
	TWCR = (1<<TWINT) | (1<<TWEN);
	while((TWCR & (1<<TWINT)) == 0 && count<2000){
		count++;
	}
	if(count ==2000){
		fail_status = 0xFF;
		bus_error = 1;
		return fail_status;
	}
	status = TWSR & 0xF8;
	if(status != 0x58){
		fail_status = status;
		bus_error = 1;
	}
  	return TWDR;
}

void twi_stop(){
	uint16_t count = 0;
	TWCR = (1<<TWINT) | (1<<TWSTO) | (1<<TWEN);
	while((TWCR & (1<<TWSTO)) != 0 && count <2000){
	count++;
	}
}

void uart_init(){
	UBRR0 = 3;
	UCSR0C = 6;
	UCSR0B |= (1<<RXEN0);
	UCSR0B |=(1<<TXEN0);
}

void uart_send(char c){
	while((UCSR0A & (1<<UDRE0)) == 0){
	}
	UDR0 = c;
}
int uart_put_char(char c, FILE *stream){
	(void)stream;
	if(c == '\n'){
		uart_send('\r');
	}
	uart_send(c);
	return 0;
}
