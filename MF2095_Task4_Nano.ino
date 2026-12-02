#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>

/*
In this lab an arduino nano was used instead of a chip with ATMega 16. The idea with this program was to create a 
temperature sensor with a thermistor. A thermistor is a component whose resistance changes based on temperature and by
creating a volateg dvider with a thermistor and then connecting it to an ADC channel we can calculate the temperature in the room. 

OBSERVE THAT IN THIS LAB I SWITCHED OUT THE THERMISTOR FOR A POTENTIOMETER TO BETTER SHOW A VARIANCE IN RESISTANCE SINCE IT WAS 
DIFFICULT TO DO SO WITH A THERMISTOR. THE IMPLEMENTATION SHOULD OTHERIWSE BE THE SAME.  

It should also be noted that when I was tetsing this program I did not have access to a button and therefore had to amnually change 
the mode in the code. I sincerly do apologize for this but I believe that this should also in practice be the same and all of my
code connected to the button push is still in this file, it is just not initialized. 

I have implemented two modes in this code which is changed by a button push. The two modes are LIVE and STATS where LIVE displays 
the raw ADC data, its conversion to °C as well as min/max observed so far. STATS dispalys mean, standard deviation and number of 
data points collected so far. Two videos have been provided in the submission which show this.
*/



#define F_CPU 16000000UL
#define BAUD_RATE 115200UL
#define ADC_CHANNEL  0
#define SAMPLE_HZ 10           

// "Thermistor" constants used for conversion of ADC to °C
#define FIXED_RESISTOR 10000.0f
#define THERMISTOR_RES 10000.0f
#define CONVERSION_CONST 3950.0f
#define TEMP_KELVIN 298.15f



typedef enum {
    MODE_LIVE = 0,
    MODE_STATS = 1
} buttonmode_t;

// Global variables used by the ISRs and main loop
volatile uint8_t  ButtonPush   = 0; // indicates when button interrupt occurs
volatile uint32_t Counter10Hz  = 0;
volatile uint8_t  ADCCheck     = 0; // flag indicating when new ADC data is available
volatile uint16_t RecentSample = 0; // stores latest ADC value

// Variables for temperature calculations and statistics
static float AverageTemp = 0.0f;
static float TempMin     = 1000.0f;
static float TempMax     = -1000.0f;

static float    TempSum       = 0.0f;
static float    TempSumSquare = 0.0f;
static uint16_t SampleCount   = 0;

buttonmode_t CurrentMode = MODE_LIVE; // changed manually in tests but should change with button press


/* =================== UART PACKAGE =================== */

#define UBRR0_VALUE ((F_CPU / (8UL * BAUD_RATE)) - 1)
static FILE uart_out;

static int uart_putchar(char c, FILE *stream) {
    while (!(UCSR0A & (1 << UDRE0)));
    UDR0 = c;
    return 0;
}

static void UartInit(void) {
    UCSR0B = 0;
    UCSR0A = (1 << U2X0);                       // double speed
    UBRR0H = (uint8_t)(UBRR0_VALUE >> 8);
    UBRR0L = (uint8_t)(UBRR0_VALUE & 0xFF);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);     // 8N1
    UCSR0B = (1 << TXEN0) | (1 << RXEN0);

    fdev_setup_stream(&uart_out, uart_putchar, NULL, _FDEV_SETUP_WRITE);
    stdout = &uart_out;
}

/* ==================== FUNCTIONS PACKAGE ======================== */

// Debounce check for button press. Ensure that the button was really pressed.
static bool DebounceCheck(void) {
    static uint32_t last = 0;
    uint32_t now = Counter10Hz;
    if ((now - last) >= 3) { last = now; return true; }
    return false;
}

// Toggle between modes depedning on when button is pushed
static void ButtonMode(void) {
    CurrentMode = (buttonmode_t)((CurrentMode + 1) % 2);
    printf("[MODE] -> %u\r\n", (unsigned)CurrentMode);
}

// Converts raw ADC to °C
static float ConvertADCtoTemp(uint16_t adc) {

    // avoids division by zero
    if (adc == 0){
        adc = 1; 
    }else{
        if(adc == 1023){
            adc = 1022;
        } 
    }   
   
   // Resistor math for converting the ADC signal to temperature
    float ThermistorRes = FIXED_RESISTOR * ((float)adc) / (1023.0f - (float)adc);
    float InverseTemp = (1.0f / TEMP_KELVIN) + (1.0f / CONVERSION_CONST) * logf(ThermistorRes / THERMISTOR_RES);
    float TempC = (1.0f / InverseTemp) - 273.15f;

    return TempC;
}

// Updates running stats for calculating min, max, average and values used when calculating variance
static void SampleUpdate(float TempC) {

    if (TempC < TempMin){
        TempMin = TempC;
    }
    if (TempC > TempMax){
        TempMax = TempC;
    } 

    TempSum += TempC;
    TempSumSquare += TempC * TempC;
    SampleCount++;
}

/* ==================== DISPLAY FUNCTIONS ======================== */

static void DisplayLiveValues(uint16_t RawData, float TempC) {
    // converts and stores values as scaled integers to simplify printf
    int16_t t10   = (int16_t)lrintf(TempC * 10.0f); 
    int16_t min10 = (int16_t)lrintf(TempMin * 10.0f);
    int16_t max10 = (int16_t)lrintf(TempMax * 10.0f);

    printf("MODE: LIVE\r\n Raw = %u    Temperature = %d.%01dC      Min = %d.%01dC     Max = %d.%01dC\r\n",
           RawData, t10/10,   abs((int)(t10 % 10)), min10/10, abs((int)(min10 % 10)), max10/10, abs((int)(max10 % 10)));
}

// Displays the statistical values mean, standard deviation, and number of data points
static void DisplayStatValues(void) {

    if (SampleCount == 0){
        return;
    } 

    float mean = TempSum / (float)SampleCount;;
    float var = (TempSumSquare / (float)SampleCount) - (mean * mean);;
    float sd;

     if (var > 0.0f)
            sd = sqrtf(var);
     else
            sd = 0.0f;

    int16_t mean10 = (int16_t)lrintf(mean * 10.0f);
    int16_t sd10   = (int16_t)lrintf(sd   * 10.0f);

    printf("MODE: STATS\r\n     Mean = %d.%01dC    Standard Deviation = %d.%01dC     Data Points = %u\r\n",
           mean10/10, abs(mean10%10), sd10/10,   abs(sd10%10), SampleCount+1);

}


/* ================== INIT PACKAGE ===================== */

// Initializes button pin as input with internal pull-up
static void ButtonsInit(void) {
    DDRD  &= ~(1 << PD2);  // D2 input
    PORTD |=  (1 << PD2);  // pull-up enabled
}

// Initializes Timer1 for 10 Hz interrupts to pace ADC sampling
static void Timer1Init(void) {
    uint16_t ocr = (uint16_t)((F_CPU / 1024UL) / SAMPLE_HZ) - 1;
    TCCR1A = 0;
    TCCR1B = (1 << WGM12) | (1 << CS12) | (1 << CS10); // prescaler 1024
    OCR1A  = ocr;
    TIMSK1 |= (1 << OCIE1A); // enables compare interrupt
}

// Initialize ADC to read from given channel with interrupt on conversion complete
static void AdcInit(uint8_t channel) {
    ADMUX  = (1 << REFS0) | (channel & 0x0F); 
    ADCSRA = (1 << ADEN) | (1 << ADIE) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
    ADCSRA |= (1 << ADSC); 

// Initializes external interrupt on INT0 (button) for falling edge trigger
static void Int0Init(void) {
    EICRA |=  (1 << ISC01);
    EICRA &= ~(1 << ISC00);  // falling edge trigger
    EIFR  |=  (1 << INTF0);  // clear pending interrupts
    EIMSK |=  (1 << INT0);   // enable INT0 interrupts
}

/* ===================== ISRs ========================== */

// External interrupt service routine for button press
ISR(INT0_vect) {
    ButtonPush = 1;
}

// ADC interrupt service routine when new conversion is complete
ISR(ADC_vect) {
    RecentSample = ADC; // store ADC result
    ADCCheck     = 1; // flag for main loop
}

// Timer1 compare interrupt - runs at 10 Hz, used to trigger ADC reads
ISR(TIMER1_COMPA_vect) {
    Counter10Hz++;
    // Start an ADC conversion if one isn't in progress
    if (!(ADCSRA & (1 << ADSC))) { ADCSRA |= (1 << ADSC); }
}

/* ===================== MAIN ========================== */

void setup() {
    ButtonsInit();
    UartInit();
    Timer1Init();
    AdcInit(ADC_CHANNEL);
    // Int0Init(); // commented away since we currently do not have a physical button
    sei();
}

void loop() {

    uint32_t SecondsFlag = 0;


    while (1) {

        uint32_t t = Counter10Hz;
        // not used function but should change the mode if the button is pushed and the debounce check is passed
        if (ButtonPush && DebounceCheck()) {
            ButtonPush = 0;
            ButtonMode();
        }

        // If new ADC data is ready, read and process it
        if (ADCCheck) {
            uint16_t RawData;
            float TempC;

            cli();
            RawData  = RecentSample;
            ADCCheck = 0;
            sei();

            TempC = ConvertADCtoTemp(RawData);
            SampleUpdate(TempC);

            if (CurrentMode == MODE_LIVE) {
                DisplayLiveValues(RawData, TempC);
            }
        }

        // Once every second, display statistics if in STATS mode
        if ((t / SAMPLE_HZ) != (SecondsFlag / SAMPLE_HZ)) {
            SecondsFlag = t;
            if (CurrentMode == MODE_STATS) {
                DisplayStatValues();
            }
        }
    }
}

