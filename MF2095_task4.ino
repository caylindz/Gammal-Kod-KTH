#include <avr/io.h>         // names for ports/registers (PORTB, ADCSRA, etc)
#include <avr/interrupt.h>  // ISR() macro, cli()/sei()
#include <avr/eeprom.h>     // read/write EEPROM
#include <avr/wdt.h>        // watchdog control
#include <util/delay.h>     // (unused after init; can be removed)
#include <math.h>           // logf(), sqrtf()
#include <stdio.h>          // printf()
#include <stdbool.h>        // bool, true/false
 
 #define FREQ_CPU 8000000UL

 /* 5V
    |
    |--- 10kΩ resistor (fixed)
    |
    +----> to ADC pin on the chip (reads voltage)
    |
    |--- thermistor ---> GND

    1.	Start up: set up all the hardware (ADC, timers, button, LED, serial).
	2.	Blink LED: once per second, show that it’s alive.
	3.	Every 0.1 sec:
        •	ADC measures the thermistor’s voltage.
        •	Program turns that into a temperature.
        •	It smooths the result using an average.
	4.	Depending on mode:
        •	Mode 0 → print live readings.
        •	Mode 1 → print one averaged reading every second.
        •	Mode 2 → store a reading in EEPROM every minute.
	5.	Button → switches between modes.
	6.	Watchdog → restarts if anything goes wrong.
*/

#define BAUD 9600UL //defining update rate
#define ADCPIN 0 //defining what pin we connect the thermistor to (ADC0)
#define RESISTOR_VALUE 10000.0f //defining the value of the resistor connected to ground to calculte temp conversion
#define R0 10000.0f //defining the resting resistance of the thermistor
#define BETA 3950.0f 
#define T0_K 298.15f
#define SAMPLE_HZ 10
#define LOG_PERIOD_S 60
#define LED_PIN PB0

// create a struct to define different modes for button pushes
typedef enum {
  MODE_LIVE = 0,
  MODE_STATS,
  MODE_EEMOM_LOG
} app_mode_t;

void app_init(void);
void app_on_button(void);        // called when button_event flag set
void app_update(void);           // called each loop; prints at correct cadence
void app_on_sample(float tC);    // feed new temperature sample


void adc_init(uint8_t channel);         // sets AVcc ref, prescalers, auto-trigger
bool adc_take(uint16_t *out);           // returns true once per conversion
void timers_init(void);             // Timer1 10 Hz, Timer0 heartbeat
uint32_t tick_10hz_now(void);       // read-only 10 Hz tick counter (atomic copy)

// Sensor variables 
float sensor_adc_to_tempC(uint16_t adc);
void  sensor_reset(void);
void  sensor_feed(float tC);     // update moving average & min/max
float sensor_avg(void);
float sensor_min(void);
float sensor_max(void);

//EEPROM log
void log_init(void);                     // read current index from EEPROM
void log_maybe_every_min(float tC);      // called from superloop, checks tick to decide

// button functions
void button_init(void);       // config INT0 falling edge + pull-up
bool button_take_event(void); // returns true once per debounced press


// print function to uart
void serial_init_9600(void);   // sets stdout to UART


int main(void) {
  cli();

  serial_init_9600();
  timers_init();
  adc_init(/*ADC0*/ 0);
  button_init();
  sensor_reset();
  app_init();
  log_init();

  // optional watchdog ~1s
  // wdt_enable(WDTO_1S);

  sei();

  printf("\r\nThermistor app ready. Modes: Live/Stats/Log. Press INT0.\r\n");

  uint32_t last_tick_seen = 0;

  for (;;) {
    // if (wdt) wdt_reset();

    // 1) New ADC sample?
    uint16_t s;
    if (adc_take(&s)) {
      float tC = sensor_adc_to_tempC(s);
      sensor_feed(tC);
      app_on_sample(tC);
    }

    // 2) Button?
    if (button_take_event()) {
      app_on_button();
    }

    // 3) Once per 1 Hz “beat”, do slower tasks & prints
    uint32_t t = tick_10hz_now();
    if (t / 10 != last_tick_seen / 10) {
      last_tick_seen = t;
      app_update();                  // handle printing cadence by mode
      log_maybe_every_min(sensor_avg());
    }
  }
}
