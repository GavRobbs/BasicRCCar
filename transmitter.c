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

volatile RingBuffer output_buffer = {{0}, 0, 0};
volatile uint8_t queueMessage = 0;
volatile uint8_t tovf_count = 0;
volatile uint8_t lastLightChange = 10;
volatile uint8_t seqCount = 0;

void initUSART()
{
    //Setup our USART
    UBRR0H = (unsigned char)(UBRR >> 8);
    UBRR0L = (unsigned char)(UBRR & 0xFF);
    UCSR0B = (1 << RXEN0) | (1 << TXEN0);
    UCSR0C = (1 << UCSZ00) | (1 << UCSZ01);
}

void initTimer()
{
    //1024 divider prescale for timer 0 and turn on the overflow interrupt
    TCCR0B |= (1 << CS00) | (1 << CS02);
    TIMSK0 |= (1 << TOIE0);
}

void initInputs()
{
    //64 prescaler with AVCC reference
    ADMUX = (1 << REFS0);
    ADCSRA = (1 << ADPS2) | (1 << ADPS1) | (1 << ADEN);

    //Setup pin B0 as an input and activate the pullup resistor
    DDRB &= ~(1 << PB0);
    PORTB |= (1 << PB0);
}

unsigned char serial_receive(void)
{
    //Blocking serial receive function - may fix
    while(!(UCSR0A & (1 << RXC0))){};
    return UDR0;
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
    char buffer[128];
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
    tovf_count++;
    if(tovf_count == 4)
    {
        queueMessage = 1;
        tovf_count = 0;
    }

    if(lastLightChange < 10){
	lastLightChange++;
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

TransmitterPacket createPacket(uint8_t packet_header, int8_t left_speed, int8_t right_speed, uint16_t servo_position, uint8_t light_status, uint8_t seq)
{
    TransmitterPacket t = { 
                .packet_header = packet_header,
                .left_speed = left_speed,
                .right_speed = right_speed, 
                .servo_position = servo_position,
                .light_status = light_status,
		.seq = seq,
                .checksum = 0
            };
    t.checksum = packet_header ^ left_speed ^ right_speed ^ (servo_position & 0xFF) ^ (servo_position >> 8) ^ light_status ^ seq;
    return t;

}

void readState(uint16_t * values)
{
    //Preserve the top 3 bits of ADMUX where the voltage reference is and start with ADC0
    ADMUX = 0b11100000 & ADMUX;
    _delay_us(20);

    //Wait for any previous conversions to complete
    while(ADCSRA & (1 << ADSC)){};

    for(uint8_t channel = 0; channel <3; channel++)
    {
        //channel 0 - left speed control
        //channel 1 - right speed control
        //channel 2 - servo control
        //channel 3 - light status

        ADMUX = (ADMUX & 0xF0) | (channel + 1);

        /* Run two conversions for each channel, but discard the first value to give the ADC time to properly calibrate. */
        ADCSRA |= (1 << ADSC);
        while(ADCSRA & (1 << ADSC)){};

        ADCSRA |= (1 << ADSC);
        while(ADCSRA & (1 << ADSC)){};

        values[channel] = ADC;
    }

    //Read the button state, but remember that since its pullup, its inverted, so 
    //we have to convert the value to something that makes sense
    values[3] = 1 - (PINB & (1 << PB0));

}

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

uint16_t calculateAdjustedServoPosition(uint16_t rawPosition, uint8_t deadZone)
{
    int16_t centered = rawPosition - 512;

    if(centered > -deadZone && centered < deadZone)
    {
        centered = 0;
    } else if(centered >= deadZone){
        centered -= deadZone;
    } else{
        centered += deadZone;
    }

    uint16_t spos = 1500 + ((int32_t)centered * 500) / (512-deadZone);

    if(spos < 1000){
        spos = 1000;
    }

    if(spos > 2000){
        spos = 2000;
    }

    return spos;
}

int8_t calculateAdjustedStickPosition(uint16_t rawPosition, uint8_t deadZone)
{
	int16_t centered = rawPosition - 512;

	if(centered > -deadZone && centered < deadZone)
	{
		centered = 0;
	} else if(centered >= deadZone){
		centered -= deadZone;
	} else{
		centered += deadZone;
	}

	int32_t stickAdjusted = (int32_t)centered * 127 / (512 - deadZone);
	if(stickAdjusted > 127){
		stickAdjusted = 127;
	}

	if(stickAdjusted < -127){
		stickAdjusted = -127;
	}
	return stickAdjusted;
}

int main(void)
{
    initUSART();
    initTimer();
    initInputs();

    sei();

    //uart_printf("You are connected to the AVR device!\r\n");

    uint16_t rawState[] = {0, 0, 0, 0};
    uint16_t smoothState[] = {0, 0, 0, 0};
    uint8_t previousButton = 0;
    uint8_t buttonNow = 0;
    uint8_t lightStatus = 0;

    while(1)
    {
        readState(rawState);
        cleanState(rawState, smoothState, 4);

	//Use this for the toggle behaviour of our light button
	buttonNow = rawState[3];
	if(buttonNow && !previousButton && lastLightChange >= 10)
	{
		lightStatus = 1 - lightStatus;
		lastLightChange = 0;
	}

	previousButton = buttonNow;

        if(queueMessage == 1)
        {
            uint8_t sreg = SREG;
            cli();

            queueMessage = 0;
	    int8_t left = calculateAdjustedStickPosition(smoothState[0], 30);
	    int8_t right = calculateAdjustedStickPosition(smoothState[1], 20);
            TransmitterPacket t = createPacket(0xAA, left, right, 
			calculateAdjustedServoPosition(smoothState[2], 10), lightStatus, seqCount++);
            uart_write_frame(&t, sizeof(t));

            SREG = sreg;
        } 
        
    }

    return 0;
}
