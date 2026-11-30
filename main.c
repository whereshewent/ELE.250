/*
 * project.c
 *
 * Created: 11.11.2026 16.36.14
 * Author : fxdung
 */ 

#define F_CPU 16000000UL
#define BAUD 9600		//Baud rate
#define MYUBRR	F_CPU/16/BAUD-1		//USART Baud Rate Register, equation from datasheet

#include <avr/io.h>
#include <avr/sleep.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <stdio.h>
#include <util/delay.h>

#define NUM_TASKS 5 
#define MIN_FREQ 50
#define MAX_FREQ 1000
// Volatile should be use when a variable is shared with ISR
uint16_t pot_val, target_freq = MIN_FREQ;
int16_t usart_offset = 0;

/* These cooperative scheduling functions are revised based on the course's code template*/
volatile struct 
{
	void (*job) (void);
	int16_t delay; 
	uint16_t interval; 
	int8_t run;	
} task_list[NUM_TASKS];

void add_task(uint8_t task_id, void (*job) (void), int16_t delay, uint16_t interval)
{
	if (task_id < NUM_TASKS)
	{
		task_list[task_id].job = job; 
		task_list[task_id].delay = delay; 
		task_list[task_id].interval = interval; 
		task_list[task_id].run = 0;
	}
}

void update_task_list(void)
{
	for (uint8_t i = 0; i < NUM_TASKS; i++)
	{
		if (task_list[i].job != NULL)
		{
			if (task_list[i].delay == 0)
			{
				++task_list[i].run;
				if (task_list[i].interval != 0)
					task_list[i].delay = task_list[i].interval;
				else 
					task_list[i].delay = -1;		// one-shot task finished
			}
			else if (task_list[i].delay > 0)
				--task_list[i].delay;
		}
	}
}

void dispatcher(void)
{
	for (uint8_t i = 0; i < NUM_TASKS; i++)
	{
		if (task_list[i].job != NULL)
		{
			if (task_list[i].run > 0)
			{
				task_list[i].job();
				// removed one shot task from the queue
				if (task_list[i].interval == 0)
					task_list[i].job = NULL;
				/* disable Timer 2' ISR when running update_task_list
				to prevent race condition */  
				ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
				{
					--task_list[i].run;	
				}
			}
		}
	}
}

// PCINT19's ISR wakes up the system without relying on clk_IO when there is a logical change in pin 19.
// specifically, the pin takes value 1 when switch connects to VCC and 0 to ground. Any swing between these two
// will trigger the ISR. The reason we shouldn't use ISR(INT1_vect) here is because it relies on clk_IO to detect 
// rising or falling edge
ISR(PCINT2_vect) {}

// Timer 2's ISR which updates task list when timer counter equals to compare output every 1 ms
ISR(TIMER2_COMPA_vect)
{
	update_task_list();	
}

void GPIO_init(void)
{
	// Output on PORTB: sounder (PB1)
	DDRB |= (1 << PB1);
	// Start sounder OFF
	PORTB &= ~(1 << PB1);
	// Input on PORTB: MOSI, MISO, SCK lines from the ISP Connector
	DDRB &= ~((1 << PB3) | (1 << PB4) | (1 << PB5)); 
	// Enable pull-up resistors on ISP inputs 
	PORTB |= (1 << PB3) | (1 << PB4) | (1 << PB5); 
	
	// Input on PORTC (Analog): potentiometer (PC0), pull-up resistor not needed 
	DDRC &= ~(1 << PC0);
	PORTC &= ~(1 << PC0);
	
	// TXD and RXD in PORTD will be handled separately in USART_init
	// Input on PORTD: PD3 (Switch)
	DDRD &= ~(1 << PD3); 
	// Disable internal pull-up resistor (external resistor R2 used) 
	PORTD &= ~(1 << PD3); 
	// Output on PORTD: PD6 (LED)
	DDRD |= (1 << PD6);
	// Start LED OFF
	PORTD &= ~(1 << PD6); 
} 

void timer_init(void)
{
	/* Timer 0: Controls LED brightness */
	// Fast PWM Mode 3, non-inverting mode, clear OC0A on compare match (TCNT0 == OCR0A)
	// OC0A overwrites the voltage level of LED at PD6
	TCCR0A |= (1 << COM0A1) | (1 << WGM01) | (1 << WGM00);
	// Reset timer 0's counter
	TCNT0 = 0; 
	// Start the threshold for LED brightness in dark (0%)
	OCR0A = 0;
	// 16 MHz clock with prescaler 256 -> 62.5 kHz clock speed or 16 μs/tick
	TCCR0B |= (1 << CS02);
	
	/* Timer 2: Generates an internal 1 ms scheduler tick via TIMER2_COMPA_vect. */ 
	// Fast PWM Mode 7 (TOP = OCR2A, clear TCNT2 on match, OC2A pin disconnected)
	TCCR2A |= (1 << WGM21) | (1 << WGM20);
	TCCR2B |= (1 << WGM22);
	// Reset timer 2's counter
	TCNT2 = 0;	
	// TOP = 125 ticks (0 .. 124)
	// that means 125 * 8 μs = 1 ms for ISR(TIMER2_COMPA_vect) to fire
	OCR2A = 124; 
	// Set the timer/counter2, output compare A match interrupt enable bit
	TIMSK2 |= (1 << OCIE2A); 
	// 16 MHz clock with prescaler 128 --> 125 kHz clock speed or 8 μs/tick
	TCCR2B |= (1 << CS22) | (1 << CS20); 
	
	/* Timer 1: Generates a 50-1000 Hz square wave on OC1A (PB1) for the sounder. */
	// Fast PWM (update OCR1A when the timer is reset)
	// Toggle OC1A (PB1) on compare match (TCNT1 == OCR1A) to generate a 50% duty-cycle square wave
	// OC1A overwrites the voltage level of the sounder at PB1
	TCCR1A |= (1 << COM1A0) | (1 << WGM10) | (1 << WGM11);
	TCCR1B |= (1 << WGM12) | (1 << WGM13);
	// Reset timer 1's counter
	TCNT1 = 0;
	// f_OC1A = target frequency (the threshold of the counter1)
	// OCR1A = fclk_IO / (2 * prescaler_factor * f_OC1A) - 1 (derived equation from datasheet)
	OCR1A = 1000000UL/target_freq - 1;
	// 16 MHz clock with prescaler 8 --> 2 MHz clock speed or 0.5 μs/tick
	TCCR1B |= (1 << CS11);
	TCCR1B &= ~((1 << CS10) | (1 << CS12));
}

void ADC_init(void)
{
	// AVCC = 5V with 100nF external capacitor at AREF pin 
	// REFS1 = 0, REFS0 = 1
	ADMUX &= ~(1 << REFS1);
	ADMUX |= (1 << REFS0); 
	
	// set ADC enable bit (ADEN)
	// 16 MHz with prescaler 128 (ADPS2:0 = 111) 
	// results in 125 kHz input clock frequency which gives max resolution
	ADCSRA |= (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
}

void USART_init(uint16_t ubrr)
{
	//Set baud rate, 16 bit register
	UBRR0H = (uint8_t)(ubrr >> 8);	//high byte by shifting
	UBRR0L = (uint8_t)ubrr;
	//Enable USART transmitter and receiver
	UCSR0B |= (1 << RXEN0) | (1 << TXEN0);
	//Set frame format: 8 data, 1 stop bit, no parity
	UCSR0C |= (1 << UCSZ01) | (1 << UCSZ00);
}

/* LED breathing function. It adjusts the current brightness of the LED which is used as TOP value for timer 0's compare output OCR0A. 
255 * 2 = 510 calls in total to complete a cycle of dim, bright and dim.*/
void LED_breathe(void)
{
	// Static variables keeps the values of the variables in RAM so they're not erased between function calls
	static uint16_t level = 0; 
	static int8_t step = 1; 
	
	// Increase the brightness exponentially for visual aesthetic 
	OCR0A = (level * level) >> 8; 
	level += step;
	// reverse the counter when the brightness tops or hits bottom
	if (level == UINT8_MAX)
		step = -1;	
	else if (level == 0)
		step = 1;
}

/* Read the potentiometer from analog pin 0 and store the digital value in pot_val. */
void potentiometer_read(void)
{
	// select PC0/ADC0, analog channel 0 (MUX3:0 = 0000)
	ADMUX &= ~((1 << MUX3) | (1 << MUX2) | (1 << MUX1) | (1 << MUX0));
	// set ADC start conversion bit 
	ADCSRA |= (1 << ADSC);
	// wait until the conversion finishes before getting the value
	while (ADCSRA & (1 << ADSC)); 
	pot_val = ADC;
}

/* Update the sounder when user changes potentiometer's value or sends offset from virtual terminal. */
void sounder_update(void)
{
	// 10-bit ADC converter gives potentiometer's value range 0 ... 1023 
	// C-style casting (type)variable
	int16_t temp_freq = pot_val + usart_offset;
	// only update target frequency when it falls in the designed range (50, 1000) Hz
	if (temp_freq < MIN_FREQ)
		target_freq = MIN_FREQ; 
	else if (temp_freq > MAX_FREQ)
		target_freq = MAX_FREQ;
	else 
		target_freq = temp_freq;
	// update threshold counter for timer 1  (equation from datasheet)
	OCR1A = 1000000UL/target_freq - 1;
} 

/* Transmit the current frequency and offset of the sounder to the virtual terminal's display. */
void USART_tx(void)
{
	char msg [50]; 
	snprintf(msg, sizeof(msg), "Frequency: %u Hz | Offset = %d\r\n", target_freq, usart_offset);
	uint8_t i = 0; 
	/// Send characters in the message string to the USART buffer sequentially 
	while (msg[i] != '\0')
	{
		// Wait until the transmit buffer is empty (UDRE0 = 1)
 		while(!(UCSR0A & (1<<UDRE0))); 
		// Send each character to the USART buffer
		UDR0 = msg[i++];
	}
}

/* Read the offset from user's input keyboard +, -  through USART receive data buffer. */
void USART_rx(void)
{
	// Update the offset when the data transmission is complete
	if (UCSR0A & (1<<RXC0))
	{
		// The content of UDR0 will be flushed right after it is read so a dummy variable is needed here
		uint8_t c = UDR0;
		// Only adjust the offset if it results in frequency that belongs to the target range
		if (c == '-' && target_freq + usart_offset >= MIN_FREQ)
			usart_offset -= 10;
		else if (c == '+' && target_freq + usart_offset <= MAX_FREQ)
			usart_offset += 10;
	}
}

/* Initialize tasks to the scheduler with parameters (task_id, working_function, starting_time, recurrence) */
void init_tasks(void)
{
	for (uint8_t i = 0; i < NUM_TASKS; i++)
	{
		task_list[i].job = NULL;
		task_list[i].delay = 0;
		task_list[i].interval = 0;
		task_list[i].run = 0;
	}
	
	// LED frequency is a bit less than 0.25 Hz (510 funtion calls * 4ms in between)
	add_task(0, LED_breathe, 50, 3);
	// Read newly adjusted frequency from potentiometer every 50 ms
	add_task(1, potentiometer_read, 60, 49);
	// Update the sounder's frequency every 50 ms
	add_task(2, sounder_update, 70, 49);
	// Check offset input from user every 20 ms
	add_task(3, USART_rx, 0, 19);
	// Print the updated output of frequency and offset to terminal every 2 ms 
	add_task(4, USART_tx, 80, 1999);
}


int main(void)
{
	GPIO_init();
	timer_init();
	ADC_init();
	USART_init(MYUBRR);
	init_tasks();
	// Set pin change interrupt control register for pin 19 (switch)
	PCICR |= (1 << PCIE2); 
	// Set pin change mask register for pin 19 (switch)
	PCMSK2 |= (1 << PCINT19);
	// set global interrupt bit
	sei();

    while (1) 
    { 
		// run scheduled tasks
		dispatcher();
		
		// if switch connects to ground (PD3 == 0)
		if (!(PIND & (1 << PD3)))
		{
			// Disconnect LED from Timer 0 
			TCCR0A &= ~(1 << COM0A1);
			// Ensure LED is off
			PORTD &= ~(1 << PD6);
			// Disconnect sounder from Timer 1
			TCCR1A &= ~(1 << COM1A0);
			// Ensure sounder is off
			PORTB &= ~(1 << PB1);
			// set power down sleep mode for maximum energy saving
			// using these macros from sleep.h instead of setting bits in registers
			set_sleep_mode(SLEEP_MODE_PWR_DOWN);
						
			while (1)
			{
				// prevent race condition by keeping sleep atomic
				cli();
				if (!(PIND & (1 << PD3)))
				{
					// set sleep enable bit
					sleep_enable();
					sei();
					// Execute CPU SLEEP assembly instruction
					sleep_cpu();
					sleep_disable();			
					// give C1 time to charge
					_delay_ms(10);
					continue;
				}
				// safe fallback global interrupt enable
				sei();
				break;
			}
			// connect timers to output devices once switch is connected to VCC 
			TCCR0A |= (1 << COM0A1);
			TCCR1A |= (1 << COM1A0);
		}
		
		// Timer 2's ISR wakes the CPU from idle sleep mode on each scheduler tick
		// As clk_IO and clk_ADC remain active, sounder, LED, ADC, and USART stay usable
		// This saves massive amount of energy since dispatcher needs very little CPU time to complete the tasks
		set_sleep_mode(SLEEP_MODE_IDLE); 
		cli();
		sleep_enable(); 
		sei();
		sleep_cpu();
		sleep_disable();
    }
}	
