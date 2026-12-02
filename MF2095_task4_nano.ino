/*
 * thermistor_task4_nano.c  (ATmega328P @ 16 MHz, Arduino Nano)
 * Features:
 *  - Timer1 fires at 10 Hz → starts an ADC conversion each tick
 *  - ADC reads a 10k NTC thermistor divider on ADC0 (A0) and raises an interrupt when done
 *  - Timer0 overflows → blink heartbeat LED ~1 Hz (using overflow counting)
 *  - INT0 button (D2) cycles modes: 0=Live, 1=Stats, 2=Log-to-EEPROM
 *  - USART0 @ 9600 baud prints data to the PC terminal (USB on the Nano)
 *  - EEPROM logs one averaged temperature per 60 s (persists across resets)
 *  - Watchdog (optional) for robustness
 *
 * Wiring (recommended):
 *   5V -- 10k (fixed) --+-- A0 (PC0/ADC0) -- 10k NTC -- GND
 *                        |
 *                       (tap to A0 reads the mid-point voltage)
 *   LED: use on-board LED on D13 (PB5) or your own with resistor.
 *   Button: D2 (PD2 / INT0) to GND (internal pull-up enabled in code).
 *
 * Build example (avr-gcc):
 *   avr-gcc -mmcu=atmega328p -DF_CPU=16000000UL -Os thermistor_task4_nano.c -o thermistor_task4_nano.elf -lm \
 *           -Wl,-u,vfprintf -lprintf_flt
 *   avr-objcopy -O ihex thermistor_task4_nano.elf thermistor_task4_nano.hex
 *   avrdude -c arduino -p m328p -P COM3 -b 57600 -U flash:w:thermistor_task4_nano.hex
 *   (Adjust COM port as needed; drop -lprintf_flt if you don't need float printf.)
 */
// Tell libraries the CPU is 16 MHz so time/baud math is correct

#define FREQ_CPU 16000000UL

// Low-level chip register names (ports, timers, ADC, USART, etc.)
#include <avr/io.h>
// Interrupt support (ISR(), cli(), sei())
#include <avr/interrupt.h>
// EEPROM read/write (non-volatile memory)
#include <avr/eeprom.h>
// Watchdog control (optional safety reset)
#include <avr/wdt.h>
// Math functions for the thermistor formula (logf, sqrtf)
#include <math.h>
// printf support for sending text over serial
#include <stdio.h>
// bool / true / false
#include <stdbool.h>

/* ========================== USER CONFIG ========================== */
// Serial speed to PC terminal (bits per second)
#define BAUD 9600UL

// Which analog pin to read (ADC0 = PC0 = Arduino A0)
#define ADC_CHANNEL     0
// Use AVcc (5V) as the ADC reference (remember AREF decoupling capacitor ~100 nF)
#define REF_AVCC

// Thermistor / divider constants for the Beta equation
#define R_FIXED         10000.0f    // series resistor in the divider (10kΩ)
#define R0              10000.0f    // thermistor resistance at 25°C (10kΩ)
#define BETA            3950.0f     // Beta constant (typical 3950)
#define T0_K            298.15f     // 25°C in Kelvin

// Pace the ADC: take 10 samples per second (every 0.1 s)
#define SAMPLE_HZ       10
// Smoothing factor for moving average (bigger → smoother)
#define AVG_WINDOW      16
// Save one value to EEPROM every 60 seconds
#define LOG_PERIOD_S    60

// LED pin mapping — use the Nano's on-board LED on PB5 (D13) (MAYBE REMOVE)
#define LED_PORT        PORTB
#define LED_DDR         DDRB
#define LED_PIN         PB5

/* ========================== UART (printf) ========================= */
// Compute USART0 baud register from CPU speed and desired baud rate
//#ifndef UBRR0_VALUE
#define UBRR0_VALUE ((F_CPU / (16UL * BAUD)) - 1)
//#endif

// Send one character over USART0 (printf uses this under the hood)
static int uart_putchar(char c, FILE *stream) {
    while (!(UCSR0A & (1 << UDRE0))); // wait until data register empty
    UDR0 = c;                         // load byte to transmit
    return 0;                         // success
}

// Create a FILE stream so printf() writes via uart_putchar
static FILE uart_out = FDEV_SETUP_STREAM(uart_putchar, NULL, _FDEV_SETUP_WRITE);

// Initialize USART0 hardware for 8N1 @ BAUD and bind stdout to UART
static void uart_init(void) {
    UCSR0B = 0; // disable TX/RX while configuring
    UBRR0H = (uint8_t)(UBRR0_VALUE >> 8);   // baud high byte
    UBRR0L = (uint8_t)(UBRR0_VALUE & 0xFF); // baud low byte
    // 8 data bits, no parity, 1 stop bit (8N1)
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
    UCSR0B = (1 << TXEN0) | (1 << RXEN0);   // enable transmitter and receiver
    stdout = &uart_out;                     // make printf() go to USART0
}

/* ========================== GLOBAL STATE ========================= */
// Friendly names for the three operating modes
typedef enum { MODE_LIVE = 0, MODE_STATS = 1, MODE_LOG = 2 } app_mode_t;

// Timebase counter: increments 10 times per second in the Timer1 ISR
volatile uint32_t g_tick_10hz = 0;
// Tracks LED ON/OFF phase for heartbeat blinking (MAYBE REMOVE)
volatile uint8_t  g_led_phase = 0;

// Latest ADC sample and a "new data ready" flag (set by ADC ISR)
volatile uint16_t g_adc_last = 0;
volatile uint8_t  g_adc_ready = 0;

// Button press flag set by INT0 ISR; debounced in main loop
volatile uint8_t  g_button_raw = 0;
// Start in live-print mode
app_mode_t        g_mode = MODE_LIVE;

// Smoothed average temperature; min/max trackers since boot
static float g_avg = 0.0f;
static float g_min = 1000.0f, g_max = -1000.0f;

// For one-per-second stats (mean, standard deviation)
static float g_sum = 0.0f, g_sum2 = 0.0f;
static uint16_t g_n = 0;

// EEPROM "bookmark" and data array (temps stored as tenths of °C)
uint16_t EEMEM eeprom_index_eemem;
int16_t  EEMEM eeprom_log[1024]; // ~2KB: 1024 * 2 bytes

/* ========================== HELPERS ============================== */
// Configure LED pin as output (off) and button input with internal pull-up (D2/INT0)
static void gpio_init(void) {
    LED_DDR  |= (1 << LED_PIN);    // LED pin output (PB5 / D13)
    LED_PORT &= ~(1 << LED_PIN);   // LED off

    DDRD  &= ~(1 << PD2);          // PD2 (INT0 / D2) input
    PORTD |=  (1 << PD2);          // enable pull-up (reads 1 when not pressed)
}

// Start Timer0: we'll count its overflows to make ~1-second LED toggles
static void timer0_init(void) {
    // ATmega328P uses TCCR0A/TCCR0B. We'll use normal mode, prescaler 1024.
    TCCR0A = 0;                               // normal mode
    TCCR0B = (1 << CS02) | (1 << CS00);       // prescaler /1024
    TIMSK0 |= (1 << TOIE0);                   // enable overflow interrupt
    // With 16 MHz and /1024: tick ~64 µs, overflow every ~16.384 ms.
    // We'll count ~61 overflows ≈ ~1.0 s in the ISR for a 1 Hz blink.
}

// Start Timer1 in CTC mode to create a 10 Hz "metronome" for ADC/timebase
static void timer1_init(void) {
    // Compare target: F_CPU / prescaler / desired_hz = 16e6 / 1024 / 10 = 1562.5 → 1562
    uint16_t ocr = (uint16_t)((F_CPU / 1024UL) / SAMPLE_HZ);
    TCCR1A = 0;                                                // normal compare (no PWM)
    TCCR1B = (1 << WGM12) | (1 << CS12) | (1 << CS10);         // CTC, prescaler /1024
    OCR1A  = ocr;                                              // 10 Hz ISR on Compare A
    TIMSK1 |= (1 << OCIE1A);                                   // enable 10 Hz ISR
    // NOTE: We'll start the ADC conversion from the Timer1 ISR (portable and simple).
}

// Configure ADC: AVcc reference, prescaler 128 → 16 MHz / 128 = 125 kHz ADC clock
static void adc_init(uint8_t channel) {
#ifdef REF_AVCC
    ADMUX  = (1 << REFS0) | (channel & 0x0F); // AVcc reference, select channel
#else
    ADMUX  = (channel & 0x0F);                // external AREF (if you prefer)
#endif
    // Prescaler 128 gives 125 kHz ADC clock (within datasheet spec)
    ADCSRA = (1 << ADEN) | (1 << ADIE) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
    // We do NOT use auto-trigger here — instead, Timer1 ISR starts each conversion:
    // ADCSRA |= (1 << ADATE);  // (left disabled on purpose)
    // Start the first conversion so the ADC is primed (optional)
    ADCSRA |= (1 << ADSC);
}

// Configure external interrupt INT0 (button on D2/PD2) on falling edge (press)
static void int0_init(void) {
    EICRA |=  (1 << ISC01);   // ISC01:0 = 10 → falling edge triggers
    EICRA &= ~(1 << ISC00);
    EIFR  |=  (1 << INTF0);   // clear any pending interrupt flag
    EIMSK |=  (1 << INT0);    // enable INT0
}

// Optional: enable watchdog so MCU will reset itself if it gets stuck (~1s)
static void watchdog_init(void) {
    WDTCSR = (1 << WDCE) | (1 << WDE);                // timed sequence unlock
    WDTCSR = (1 << WDE) | (1 << WDP2) | (1 << WDP1);  // enable, set ~1s timeout
}

/* Convert ADC reading (0..1023) to °C using the Beta model for NTCs */
static float adc_to_temp_c(uint16_t adc) {
    if (adc == 0)   adc = 1;     // protect from divide-by-zero
    if (adc == 1023) adc = 1022; // protect from divide-by-zero
    // Compute thermistor resistance from divider: Rntc = Rfixed * ADC / (1023-ADC)
    float r = R_FIXED * ((float)adc) / (1023.0f - (float)adc);
    // 1/T = 1/T0 + (1/BETA) * ln(R/R0)
    float invT = (1.0f / T0_K) + (1.0f / BETA) * logf(r / R0);
    // Convert Kelvin to Celsius
    float tC = (1.0f / invT) - 273.15f;
    return tC;
}

/* Debounce the button using 10 Hz ticks: require ≥300 ms between accepted presses */
static bool debounce_ok(void) {
    static uint32_t last = 0;   // last accepted press time (in 0.1 s ticks)
    uint32_t now = g_tick_10hz; // current time (in 0.1 s ticks)
    if ((now - last) >= 3) {    // 3 * 0.1 s = 0.3 s
        last = now;
        return true;            // OK to accept this press
    }
    return false;               // too soon → likely bounce
}

/* Write a temperature (in tenths of °C) to EEPROM and advance the index */
static void eeprom_log_temp_tenths(int16_t t10) {
    uint16_t idx = eeprom_read_word(&eeprom_index_eemem); // read current index
    if (idx < (sizeof(eeprom_log)/sizeof(eeprom_log[0]))) {
        eeprom_write_word((uint16_t*)&eeprom_log[idx], (uint16_t)t10); // store value
        eeprom_write_word(&eeprom_index_eemem, idx + 1);               // bump index
    }
}

/* ========================== INTERRUPTS =========================== */
// Timer1 Compare A: fires 10 times per second → bump timebase and kick off ADC
ISR(TIMER1_COMPA_vect) {
    g_tick_10hz++;                        // now +0.1 s
    // Start an ADC conversion if one is not already running
    if (!(ADCSRA & (1 << ADSC))) {        // ADSC=1 while conversion in progress
        ADCSRA |= (1 << ADSC);            // start single conversion
    }
}

// Timer0 overflow: happens ~61 times per second @16MHz/1024; toggle LED roughly once/sec
ISR(TIMER0_OVF_vect) {
    static uint8_t cnt = 0; // counts overflows
    if (++cnt >= 61) {      // ~61 * 16.384 ms ≈ 0.999 s
        cnt = 0;
        g_led_phase ^= 1;   // flip LED state
        if (g_led_phase) LED_PORT |=  (1 << LED_PIN); // ON
        else             LED_PORT &= ~(1 << LED_PIN); // OFF
    }
}

// External interrupt 0 (button on PD2/D2) → just flag it; main loop will debounce
ISR(INT0_vect) {
    g_button_raw = 1;
}

// ADC conversion complete → store sample and flag "new data ready"
ISR(ADC_vect) {
    g_adc_last  = ADC;   // read 10-bit ADC result (ADCL must be read before ADCH; ADC macro handles it)
    g_adc_ready = 1;     // signal main loop to process it
}

/* ========================== APPLICATION LOGIC ==================== */
// Rotate modes: 0→1→2→0 and print the new mode
static void app_cycle_mode(void) {
    g_mode = (app_mode_t)((g_mode + 1) % 3);
    printf("[Mode] -> %u\r\n", (unsigned)g_mode);
}

// Handle a new temperature sample: smooth, update min/max, collect stats
static void app_on_sample(float tC) {
    // IIR moving average: brings g_avg toward tC by 1/AVG_WINDOW each sample
    g_avg += (tC - g_avg) * (1.0f / (float)AVG_WINDOW);

    if (tC < g_min) g_min = tC; // update minimum
    if (tC > g_max) g_max = tC; // update maximum

    // Accumulate for once-per-second stats (mean, stddev)
    g_sum  += tC;
    g_sum2 += tC * tC;
    g_n++;
}

// Print a live line for each sample (mode 0)
static void app_print_live(uint16_t raw, float tC) {
    printf("LIVE,raw=%u,T=%.2fC,avg=%.2fC,min=%.2fC,max=%.2fC\r\n",
           raw, tC, g_avg, g_min, g_max);
}

// Once per second, print stats (mean and standard deviation), then reset counters
static void app_print_stats_1hz(void) {
    if (g_n == 0) return;                     // nothing collected this second
    float mean = g_sum / (float)g_n;          // average over last second
    float var  = (g_sum2 / (float)g_n) - (mean * mean); // variance
    float sd   = (var > 0.0f) ? sqrtf(var) : 0.0f;      // standard deviation
    printf("STATS,mean=%.2fC,sd=%.2fC,n=%u\r\n", mean, sd, g_n);
    // Reset accumulators for the next second window
    g_sum = g_sum2 = 0.0f; g_n = 0;
}

// If a full minute passed, save the smoothed temperature to EEPROM and report
static void app_log_every_minute(uint32_t now_tick_10hz) {
    static uint32_t last_log_tick = 0;                    // last log time (0.1 s ticks)
    if ((now_tick_10hz - last_log_tick) >= (LOG_PERIOD_S * SAMPLE_HZ)) {
        int16_t t10 = (int16_t)lrintf(g_avg * 10.0f);     // °C → tenths as integer
        eeprom_log_temp_tenths(t10);                      // write to EEPROM
        last_log_tick = now_tick_10hz;                    // remember log time
        uint16_t idx2 = eeprom_read_word(&eeprom_index_eemem); // next index
        printf("LOGGED,idx=%u,val=%.1fC\r\n", idx2 - 1, t10 / 10.0f);
    }
}

/* ========================== MAIN ================================= */
int main(void) {
    cli();                  // disable interrupts during setup

    gpio_init();            // LED + button pins
    uart_init();            // serial for printf to PC
    timer0_init();          // heartbeat LED timer
    timer1_init();          // 10 Hz timebase; also kicks ADC each tick
    adc_init(ADC_CHANNEL);  // configure ADC (interrupt on conversion complete)
    int0_init();            // button (INT0) falling edge
    // watchdog_init();     // optional: enable self-reset safety

    sei();                  // enable interrupts globally

    // Say hello on serial with current configuration
    printf("\r\nThermistor Nano app started. F_CPU=%lu, %u Hz sampling\r\n",
           (unsigned long)F_CPU, SAMPLE_HZ);
    printf("Modes: 0=Live, 1=Stats, 2=Log. Press D2 (INT0) to cycle.\r\n");

    uint32_t last_1hz_mark = 0; // remembers when the last whole second rolled over

    while(1) { // superloop: runs forever //CHANGED TO WHILE(1)
        // If you enabled the watchdog above, uncomment:
        // wdt_reset(); // "I'm alive" ping to prevent reset

        // If the button was pressed and debounce says OK → change mode
        if (g_button_raw && debounce_ok()) {
            g_button_raw = 0;  // consume the event
            app_cycle_mode();  // rotate mode and print it
        }

        // If a new ADC sample arrived, read it, convert to °C, and handle it
        if (g_adc_ready) {
            uint16_t raw;
            float tC;

            // Take the sample and clear the flag atomically (can't be interrupted here)
            cli();
            raw = g_adc_last;
            g_adc_ready = 0;
            sei();

            tC = adc_to_temp_c(raw); // raw (0..1023) → °C
            app_on_sample(tC);       // update average, min/max, stats

            if (g_mode == MODE_LIVE) {
                app_print_live(raw, tC); // print each sample live in mode 0
            }
        }

        // Once per second tasks, based on 10 Hz ticks
        uint32_t t = g_tick_10hz; // current 0.1 s tick count
        if ((t / SAMPLE_HZ) != (last_1hz_mark / SAMPLE_HZ)) {
            last_1hz_mark = t; // a new whole second has started

            if (g_mode == MODE_STATS) {
                app_print_stats_1hz(); // print stats once per second in mode 1
            } else if (g_mode == MODE_LOG) {
                // small progress line every second while logging
                uint16_t idx = eeprom_read_word(&eeprom_index_eemem);
                printf("LOG,avg=%.2fC,next_idx=%u\r\n", g_avg, idx);
                app_log_every_minute(t); // actually write to EEPROM every 60 s
            }
        }
    }

    // never reached (embedded programs don't "return")
}