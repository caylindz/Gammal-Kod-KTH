#include <avr/io.h>        // for register names like TCCR1B
#include <avr/interrupt.h> // for sei(), cli(), and ISR()
#include <stdio.h>

#define FREQ_CPU 16000000UL
#define TIMER1_PRESCALER 8UL


//////////////RESULTS///////////////////////////////////
/*For all results, see attached videos. An arduino Nano was used for this lab

- I was able to achieve reliable results at 0.1Hz where the duty cycle was correct within +/- 3% (it was set to 25% on the function generator)

- The highest frequency however I was able to measure was up until about 50kHz, 
  I seem to maybe have gotten some aliasing effects somehow that I didn't know how to solve when I reached 50kHz.
  I was able to get reliable results up until about 49 kHz and when I reached 50kHz it started reading it as 25kHz 
  and from thereon the result was approximately halfed.

So achieved range was: 0.1 Hz - 50 kHz and I hope this range is acceptable

I also checked so that the arduino could sense changing frequencies and so this was also tested and was successful 
(this did have a slight formatting error in them that i did not notice but was fixed later in the code)

*/


//////////////////INFO ///////////////////

/*A PWM signal is a square wave with:
	•	Period (T) = time for one full cycle.
	•	Frequency (f) = 1 / T.
	•	Duty cycle (%) = (time the signal is HIGH during the period) / T × 100. 
*/

/*
Pin D8 on the ArduinoNano = physical pin PB0 = special pin called ICP1 (Input Capture).
This pin has hardware support  for recording the signal changes without delay.
We feed the signal into this pin so we can timestanmp each edge */

/*The ATmega runs at 16 MHz, we therfore need a scaler to not get overflow. 
Timers in the ATmega328P are 16-bit counters (they count from 0 up to 65535).
precaler --> scales down the number of time we record per second high number means less recordings */





volatile uint32_t OverflowCount = 0;     // how many times Timer1 wrapped around
volatile uint32_t RisingEdge = 0;     // Timestamp of the most recent rising edge
volatile uint32_t FallingEdge = 0;     // Timestamp of the most recent falling edge
volatile uint32_t PeriodTime = 0;  // Period between two rising edges
volatile uint32_t HighTime = 0;    // High time between rising and falling edge


volatile uint8_t HasRisen = 0; // Keeps track if we have seen a rising edge
volatile uint8_t HasFallen = 0; // Keeps track if we have a falling edge
volatile uint8_t MeasurementDone = 0; // Keeps track of when we have completed computations
volatile uint32_t counter = 0; //Counts period to help with High Hz measurements


void timer_setup(void){
  // Seting pin D8 (PB0) as input
  DDRB &= ~(1 << DDB0); 

  //Set PB5 (Arduino D13 LED) as output for debugging reasons
  DDRB |= (1 << DDB5);

  // Setting to normal mode for counting
  TCCR1A = 0;

  // Setting up the bits in TCCR1B for Timer1 so that we capture on rising edges, enable noise cancelling, and have prescaler = 64
  TCCR1B = (1<<ICES1) | (1<<ICNC1) | (1<<CS11);
  

  TCNT1 = 0; // Resetting timer to 0

  // Enables Input Capture Interrupt (so we know when edges occur) and  enable Timer1 Overflow Interrupt (so we can count how many times the timer wrapped around).
  TIMSK1 = (1<<ICIE1) | (1<<TOIE1); 
  TIFR1 = (1<<ICF1) | (1<<TOV1); // flags events like capture and overflow

}

ISR(TIMER1_OVF_vect) {
    OverflowCount++;
}

ISR(TIMER1_CAPT_vect) {

    PINB |= (1 << PINB5);

    uint8_t  RisingCheck = (TCCR1B & (1 << ICES1)) != 0;    // Check for knowing which edge just triggered
    uint32_t t = ((uint32_t)OverflowCount << 16) | ICR1;    

    TCCR1B ^= (1 << ICES1); 

    if (RisingCheck) {
        // if we have previosuly seen a rising edge, calculate period between the two
        if (HasRisen) {
            PeriodTime = t - RisingEdge;
        }
        RisingEdge = t;
        HasRisen   = 1;

        // if we have seen the falling edge for this cycle, we know we have a full measurement
        if (HasFallen) {
            MeasurementDone = 1;
            HasFallen = 0;  // reset the fall so we don't reuse it
        }
    } else {
        // if we have seen a rising edge and are now on a falling edge we can calculate the high time
        if (HasRisen) {
            HighTime  = t - RisingEdge; 
            HasFallen = 1;
        }
    }
}


void setup(void) {
    timer_setup();
    uart_init_115200();  
    sei();               

    //Debug to see that the UART is running properly
    printf("System Ready");
}

void loop(void) {
    
    if (MeasurementDone) {
        cli();                      
        uint32_t p = PeriodTime;
        uint32_t h = HighTime;
        MeasurementDone = 0;
        sei();   

        //Used during higher Hz measurements to not print so frequently
        /*                
        if (++counter < 10000) {
            return;                        
        }
        counter= 0;
        */

        if (p != 0) {
            const uint32_t sampling = FREQ_CPU / TIMER1_PRESCALER;
            uint32_t freq  = (sampling * 100ULL) / p;          // frequency ×100 to preserve decimals
            uint32_t duty = (h * 10000ULL) / p;         // duty % ×100 to preserve decimals

            uint32_t FreqInteger = freq / 100; 
            uint32_t FreqDecimal = freq % 100;
            uint32_t DutyInteger = duty/ 100;
            uint32_t DutyDecimal = duty % 100;

            printf("F=%lu.%02lu Hz  D=%lu.%02lu%%\n",FreqInteger, FreqDecimal, DutyInteger, DutyDecimal );
        }
    }
}

static int uart_putchar(char c, FILE *stream) {
    if (c == '\n') uart_putchar('\r', stream);
    while (!(UCSR0A & (1 << UDRE0))) { }
    UDR0 = c;
    return 0;
}

FILE uart_stdout;

void uart_init_115200(void) {
    UCSR0A |= (1 << U2X0);
    UBRR0H = 0;
    UBRR0L = 16;
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00); // 8N1
    UCSR0B = (1 << TXEN0);

    fdev_setup_stream(&uart_stdout, uart_putchar, NULL, _FDEV_SETUP_WRITE);
    stdout = &uart_stdout;
}



