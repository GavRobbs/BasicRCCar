#define F_CPU 8000000UL
#define BAUD 19200UL
#define UBRR ((F_CPU / (16UL *  BAUD)) - 1UL)
#define MAX_STR_LEN 255

#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdlib.h>
#include <stdio.h>
#include <util/delay.h>
#include <stdarg.h>

#define LIGHT_PIN PB0

//Our ring buffer structure
typedef struct
{
    uint8_t buffer[MAX_STR_LEN];
    uint8_t head;
    uint8_t tail;
} RingBuffer;

//The structure of a packet from the transmitter
typedef struct __attribute__((packed))
{
    uint8_t packet_header;
    int8_t left_speed;
    int8_t right_speed;
    uint16_t servo_position;
    uint8_t light_status;
    uint8_t seq;
    uint8_t checksum;
} TransmitterPacket;

//Utility functions for the ring buffer, check for free space
uint8_t rb_free_space(volatile RingBuffer * rb)
{
    if(rb->head >= rb->tail){
        return (MAX_STR_LEN - 1) - (rb->head - rb->tail);
    } else{
        return (rb->tail - rb->head - 1);
    }
}

uint8_t rb_write(volatile RingBuffer * rb, uint8_t c)
{
	uint8_t next = (rb->head + 1) % MAX_STR_LEN;
	if(next == rb->tail){
		//No space left to write
		return 1;
	}

	rb->buffer[rb->head] = c;
	rb->head = next;
	return 0;
}

uint8_t rb_read(volatile RingBuffer * rb, uint8_t * c)
{
	if(rb->head == rb->tail)
	{
		return 1;
	}

	*c = rb->buffer[rb->tail];
	rb->tail = (rb->tail + 1) % MAX_STR_LEN;
	return 0;
}

//Stores the input output data bytes
volatile RingBuffer output_buffer = {{0}, 0, 0};

//Stores the input data bytes
volatile RingBuffer input_buffer = {{0}, 0, 0};

//Stores the sequence number of the packet we just received
volatile uint8_t lastSequenceCount = 0;

/* As a safety precaution, we stop transmission if no packet is received for at least 800 ms. The math here is that 
we use a prescaler of 1024, meaning the clock ticks at 7813 Hz (8000000 Hz / 1024). This means that 1 tick is approximately 0.13 ms.
This means that we need 800/0.13 = 6153 ticks to pass without getting a message before we shut everything down. A single timer 0 overflow
has 256 ticks, which means we need to overflow approximately 24 times before we can say 800 ms has passed.
*/
volatile uint8_t lastPacketTicks = 0;
volatile uint8_t lastDebugMessage = 0;
volatile uint8_t showDebugMessage = 0;

volatile uint8_t isAlive = 1;

void initUSART()
{
    //Setup our USART
    UBRR0H = (unsigned char)(UBRR >> 8);
    UBRR0L = (unsigned char)(UBRR & 0xFF);
    UCSR0B = (1 << RXEN0) | (1 << TXEN0) | (1 << RXCIE0);
    UCSR0C = (1 << UCSZ00) | (1 << UCSZ01);
}

void initTimer()
{
    /* We're multitasking with timer 0, we use a prescaler of 1024 and use it in CTC to PWM our left wheel 
	and use the overflow to check when we got the last packet for our safety shutoff. */
    TCCR0B |= (1 << CS00) | (1 << CS02);
    TCCR0A |= (1 << WGM01) | (1 << WGM00) | (1 << COM0A1);
    TIMSK0 |= (1 << TOIE0);

    //Timer 2 is used to PWM the right wheel also with CTC, also to print debug messages
    TCCR2B |= (1 << CS20) | (1 << CS22);
    TCCR2A |= (1 << WGM21) | (1 << WGM20) | (1 << COM2A1);
    TIMSK2 |= (1 << TOIE2);

    //Timer 1 is used for servo control - div 8 prescaler with fast PWM mode 14 and compare in OCR1A, with clear on compare
    TCCR1B |= (1 << CS11) | (1 << WGM12) | (1 << WGM13);
    TCCR1A |= (1 << WGM11) | (1 << COM1A1);
    ICR1 = 20000;
    OCR1A = 1500;
}

void initGPIO()
{
	//Setup pin B1 for our servo output

	//PB1 - servo PWM, PB0 - light, PB3 - right wheel PWM
	DDRB = (1 << PB1) | (1 << PB0) | (1 << PB3);

	//PC1 and 2 as h bridge outputs for the left wheel, 3 and 4 for the right wheel
	DDRC = (1 << PC1) | (1 << PC2) | (1 << PC3) | (1 << PC4);

	//PD6 - left wheel PWM
	DDRD = (1 << PD6);
}

uint8_t uart_write_frame(const void * data, uint8_t length)
{
    //For sending bytes

    const uint8_t * bytes = (const uint8_t*)data;

    //Critical section, we don't want an interrupt to block us here
    uint8_t sreg = SREG;
    cli();

    if(rb_free_space(&output_buffer) < length){
        SREG = sreg;
        return 0;
    }

    for(uint8_t i = 0; i < length; i++)
    {
        output_buffer.buffer[output_buffer.head] = bytes[i];
        output_buffer.head = (output_buffer.head + 1) % MAX_STR_LEN;
    }

    UCSR0B |= (1 << UDRIE0);
    SREG = sreg;
    return 1;
}

uint8_t uart_printf(const char * fmt, ...)
{
    char buffer[255];
    va_list args;
    va_start(args, fmt);

    int len = vsnprintf(buffer, sizeof(buffer), fmt, args);
    
    va_end(args);

    if(len < 0)
    {
        return 0;
    }

    if(len > sizeof(buffer))
    {
        len = sizeof(buffer) - 1;
    }

    buffer[len] = '\0';

    return uart_write_frame(buffer, (uint8_t)len);
}

ISR(TIMER0_OVF_vect)
{
	lastPacketTicks++;
	if(lastPacketTicks >= 24)
	{
		isAlive = 0;
	}

}

ISR(TIMER2_OVF_vect)
{
	lastDebugMessage++;
	if(lastDebugMessage >= 10)
	{
		lastDebugMessage = 0;
		showDebugMessage = 1;
	}
}

ISR(USART_UDRE_vect)
{
    if(output_buffer.head == output_buffer.tail)
    {
        UCSR0B &= ~(1 << UDRIE0);
        return;
    }

    UDR0 = output_buffer.buffer[output_buffer.tail];
    output_buffer.tail = (output_buffer.tail + 1) % MAX_STR_LEN;
}

ISR(USART_RX_vect)
{
	char c = UDR0;
	rb_write(&input_buffer, (uint8_t)c);
}

//Leaving these here in case I want smoothing in the future, but thats unlikely
uint16_t smooth(uint16_t oldValue, uint16_t newValue, uint16_t smoothFactor)
{
    return ((oldValue * (smoothFactor - 1)) + newValue) / smoothFactor;
}

void cleanState(uint16_t * oldValues, uint16_t * newValues, uint16_t smoothFactor)
{
    //Applies EWMA to smooth out the values from the controllers
    newValues[0] = smooth(oldValues[0], newValues[0], smoothFactor);
    newValues[1] = smooth(oldValues[1], newValues[1], smoothFactor);
    newValues[2] = smooth(oldValues[2], newValues[2], smoothFactor);
    newValues[3] = oldValues[3];
}

typedef enum {
	AWAITING_START,
	READING_DATA
} ParserState;

typedef enum {
	LEFT_WHEEL,
	RIGHT_WHEEL
} Wheel;

ParserState packet_parser_state = AWAITING_START;

void update_wheel(Wheel w, int8_t speed)
{
	volatile uint8_t * wheelValueReg;
	uint16_t finalSpeed;

	if(speed == -128)
	{
		speed = -127;
	}

	int8_t direction = 0;

	if(speed < 0)
	{
		finalSpeed = (-(int32_t)speed * 255) / 127;
		direction = -1;
	} else if(speed > 0)
	{
		finalSpeed = ((int32_t)speed * 255) / 127;
		direction = 1;
	} else{
		finalSpeed = 0;
	}

	if(w == LEFT_WHEEL)
	{
		wheelValueReg = &OCR0A;

		if(direction == 1)
		{
			PORTC |= (1 << PC1);
			PORTC &= ~(1 << PC2);
		} else{
			PORTC |= (1 << PC2);
			PORTC &= ~(1 << PC1);
		}
	}

	if(w == RIGHT_WHEEL)
	{
		wheelValueReg = &OCR2A;

		if(direction == 1)
		{
			PORTC |= (1 << PC3);
			PORTC &= ~(1 << PC4);
		}
		else{
			PORTC |= (1 << PC4);
			PORTC &= ~(1 << PC3);
		}
	}

	/* This was an interesting AI assisted note, basically since the motor is an inductor, we don't want to rapidly change direction, 
	so drop it to 0 first, use a small delay, then go to the final speed */
	*wheelValueReg = 0;
	_delay_ms(5);
	*wheelValueReg = (uint8_t)finalSpeed; 
	
}


void apply_packet(TransmitterPacket * p)
{
	update_wheel(LEFT_WHEEL, p->left_speed);
	update_wheel(RIGHT_WHEEL, p->right_speed);

	OCR1A = p->servo_position;
	
	if(!p->light_status)
	{
		PORTB &= ~(1 << LIGHT_PIN);
	} else{
		PORTB |= (1 << LIGHT_PIN);
	}
}

uint8_t construct_packet(TransmitterPacket *p, uint8_t *invals)
{
	p->packet_header = invals[0];
	p->left_speed = invals[1];
	p->right_speed = invals[2];
	p->servo_position = ((uint16_t)invals[4] << 8) + invals[3];
	p->light_status = invals[5];
	p->seq = invals[6];
	p->checksum = invals[7]; 

	uint8_t calculated_checksum = invals[0] ^ invals[1] ^ invals[2] ^ invals[3] ^ invals[4] ^ invals[5] ^ invals[6];
	if(calculated_checksum != p->checksum)
	{
		p = NULL;
		return 1;
	}
	return 0;
}

void debug_print_packet(TransmitterPacket *p)
{
	uart_printf("HEADER: %d, LS: %d, RS: %d, SERVO: %u, LIGHT: %d, SEQ: %d, CHECK: %d \n", p->packet_header, 
		p->left_speed, p->right_speed, p->servo_position, p->light_status, p->seq, p->checksum);
}


void shutdown()
{
	update_wheel(LEFT_WHEEL, 0);
	update_wheel(RIGHT_WHEEL, 0);

	OCR1A = 1500;
	PORTB &= ~(1 << LIGHT_PIN);
}

int main(void)
{
    initUSART();
    initTimer();
    initGPIO();

    sei();

    uint8_t raw_packet_data[8];
    uint8_t numRawBytesRead = 0;
    uint8_t raw = 0;

    uart_printf("We are online! \n");

    while(1)
    {
	if(!isAlive)
	{
		//Turn off all motors and lights
		uart_printf("Shutting down! \n");
		shutdown();
	}
	/* On each iteration, try to read a value from the input buffer. If its a start signal and we're awaiting start,
	we switch to reading data, otherwise we just accumulate data till we have our 8 bytes, then we parse.*/
	if(rb_read(&input_buffer, &raw)){
		//Throw an error if we don't read anything from the ring buffer
		packet_parser_state = AWAITING_START;
		numRawBytesRead = 0;
		continue;
	}

	if(packet_parser_state == AWAITING_START)
	{
		if(raw == 0xAA)
		{
			packet_parser_state = READING_DATA;
			raw_packet_data[numRawBytesRead] = raw;
			numRawBytesRead++;
		}
	}
	else if(packet_parser_state == READING_DATA)
	{
		raw_packet_data[numRawBytesRead] = raw;
		numRawBytesRead++;
	}

	if(numRawBytesRead == 8)
	{
		TransmitterPacket packet = {0, 0, 0, 0, 0, 0, 0};

		if(construct_packet(&packet, raw_packet_data))
		{ 
			//There was an error constructing the packet
			//Invalid checksum most likely
			//Just ignore it
		} 
		else{
			uint8_t delta = packet.seq - lastSequenceCount;
			if(delta == 0){
				//This is a duplicate packet
			} else{
				apply_packet(&packet);
				if(showDebugMessage)
				{
					showDebugMessage = 0;
					debug_print_packet(&packet);
				}
			}
			lastPacketTicks = 0;
			isAlive = 1;
		
		}

		packet_parser_state = AWAITING_START;
		numRawBytesRead = 0;
	}

	_delay_ms(5);
    }

    return 0;
}
