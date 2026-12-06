/*
votex cooler firmware
(c) s. walker
released under GNU v3

see the bottom of this file for design notes
*/

#include <Arduino.h>
#include <Wire.h>

#include <Adafruit_GFX.h>
#include <ArduinoJson.h>
#include <ArduinoJson.hpp>
#include <ESP32_ST7789_Fast.h>
#include <GEM_u8g2.h>
#include <LittleFS.h>
#include <U8g2lib.h>
#include <WebServer.h>
#include <WiFi.h>
#include <cmath> // if needed for std::isfinite
#include <esp_mac.h>
#include <limits.h>
#include <math.h>
#include <stdint.h>

// png graph files take a little more time to create (+100ms), but are a lot
// smaller (2kb vs 64kb) which means a lot less work for the http server and
// wifi / networking code.

#include "driver/ledc.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include <PNGenc.h>
#include <Preferences.h>
#include <algorithm>
#include <cstring>
#include <esp_heap_caps.h>
#include <stdlib.h>
#include <type_traits>
// my private libraries
#include "rbufLog.h"
#include <MaskedTFT.h>             // TFT graphics driver with support for masks
#include <PsramCanvas16.h>         // canvas libary that supports psram and masks
#include <qEncoder.h>              // rotary encoder and button library
#include <ringBufferGraph-float.h> // ring buffers for storing graph data

rbufLog rlog;

#define TFT_MOSI 11
#define TFT_SCK 12
// pin 38 conflects with psram on esp32-s3 R8 boaard, R2 board is ok
#define TFT_DC 38
#define TFT_RST 39
#define TFT_WIDTH 240
#define TFT_HEIGHT 240

// was ESP32_ST7789_Fast

MaskedTFT tft( TFT_DC, TFT_RST, -1, TFT_SCK, TFT_MOSI );

// setup rotary encoder knob and buttons
qEncoder encoder;

// move gfx data to psram
// without this memory will be tight
#define PSRAM

#ifdef PSRAM
// adjust the size of the html graph images here
PsramCanvas16 canvasHTML( 240, 240 );
#else
GFXcanvas16 canvasHTML( 240, 240 );
#endif

// number of data points to store in the ring buffers
#define DATAPOINTS max( (int)canvasHTML.width(), (int)TFT_WIDTH )

// Wi-Fi network: WIFI_SSID and WIFI_PASSWORD live in secrets.h, which git
// ignores. Copy secrets.h.example to secrets.h and fill them in.
#include "secrets.h"
uint32_t lastWiFiAttemptMs = 0;
bool httpServerStarted = false;
constexpr uint32_t WIFI_RETRY_MS = 10000;

// used to serve the html portal
WebServer server( 80 );

/*
Just me tring to keep a running list of pins in use.  A esp-32 n16R2 use psram
mode QSPI so we can use pin 38, but on a R8 board the psram uses OPI mode and
pin 38 is not available

I was really tight on pins and was planing on using 43 if I had to, but
thankfully I had an R2 board.  Sometimes it better to be lucky than good.

1, 2, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 21, 38=>43, 39, 40,
41, 42, 43, 47, 48
*/
const int COOLER_PIN[4] = { 21, 13, 47, 48 };

// I used two displays, one for the gem menu GUI (sh1106) and one for
// the graphs (color TFT ST7789)
//
// ==================================================
// SH1106 I2C pins
// ==================================================

#define I2C_SDA 8
#define I2C_SCL 9

// ==================================================
// ST7789 SPI pins
// ==================================================
//
// ST7789 labels:
//   SDA = SPI MOSI
//   SCL = SPI clock
//   No MISO
//   No CS
// ==================================================

// ==================================================
// Encoder and buttons
// ==================================================

#define ENCODER_PIN_A 40
#define ENCODER_PIN_B 41
#define ENCODER_BUTTON 42
#define BACK_BUTTON 15
#define CONFIRM_BUTTON 18

// ==================================================
// ADC inputs
// ==================================================

const uint8_t adcPins[] = { 1, 2, 4, 5, 6, 7, 10, 14, 16, 17 };

const int numChannels = sizeof( adcPins ) / sizeof( uint8_t );
const int maxScale = 10;

// main handles into graph data
struct rbufGraph *rbg[numChannels];

// we are storing into psram so there is no need to make this small
// most images are less than 2.1kB

constexpr size_t PNG_BUFFER_SIZE = 16 * 1024;

// buffers to hold the graph images that are served via http
static PNGENC pngEncoder;
uint8_t *pngBuffer[numChannels];
size_t pngSize[numChannels];

// used to clear display when swiching tft display mode from graph <-> text
bool needClear = true;

// ==================================================
// Display objects
// ==================================================

// The display needs a lock otherwise the TFT spi core will send commands out of
// order and crash the system.

SemaphoreHandle_t displayMutex;

// We have to lock the image creation and the html serving to prevent
// corruption of the canvas / png image data

SemaphoreHandle_t imageMutex[numChannels];

// softwarePWM and safetyCheck lock
SemaphoreHandle_t switchMutex;

// unused, don't really need it
// protects the powerSettings[] and oldPowerSettingsp[] from softwarePWM and drawHeader
SemaphoreHandle_t powerMutex;

// SH1106 128x64 u8g2
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2( U8G2_R0, U8X8_PIN_NONE );

/*
 * ESP32_ST7789_Fast constructor:
 *
 * ESP32_ST7789_Fast(DC, RST, CS, SCLK, MOSI)
 *
 * This display has no CS pin, so CS is -1.
 */

// GEM main handle
GEM_u8g2 menu( u8g2 );

SelectOptionInt channelOptions[] = {
    { "All", -1 }, { "C1", 0 }, { "C2", 1 }, { "C3", 2 }, { "C4", 3 }, { "H1", 4 }, { "H2", 5 }, { "H3", 6 }, { "H4", 7 }, { "CT", 8 }, { "HT", 9 },
};

SelectOptionInt engineOptions[] = {
    { "Custom", 0 }, { "BangBang", 1 }, { "PID", 2 }, { "PWM Test", 3 }, { "Static", 4 },
};

// stores the current ADC readings after over-sampling and averaging
volatile float adcValues[numChannels];

// once adcValues has valid temperature reading this will be true
// used by Setup() to known when other tasks can be started that
// depend on valid temperature data.

bool ADCReady = false;

// the softwarePWM keeps these set to the currrent gpio pin state
volatile bool powerSetting[4] = { 0, 0, 0, 0 };

/***************************/
/* menu editable variables */
/***************************/

float setPointT = -1.4; // desired beverage temp
float setPointM = -5.0; // freezing point of system coolant (water or ethonol/water mixture)
float waterMark = 0.1;  // dead band control on bang bang
bool autoZoom = true;   // show the longest term graph that is complete

int overSampling = 128; // will add this number of new adc reading into the ring buffer on each call
int windowLength = 8;   // size of adc ring buffer

// channel -1 == all channels / used by graph
int curChannel = -1;

// controlled by gem library / only used of auto zoom is off
int curScale = 5;

bool enableGraph = true; // TFT will show graph if true and text status if false
bool graphAll = true;    // When enableGraph is true determins if 10 mini graphs are shown or 1 big graph (false)

// if true, that mosfet channel is turned off
bool disableChan1, disableChan2, disableChan3, disableChan4;

// Starting values are replaced when auto-tuning completes.
// These are just defaults, changes in the GEM menu system will overwrite these
float kP = 4500.0;
float kI = 3.1;
float kD = 9000.0;
float kBias = 10.0;
int curEngine = 0; // determins what logic / control engine to use (bang,pid,static,ect)
int oldEngine = 0; // needed to keep track of when the engine changes so we can reset the needsSetup

// PWM state variable
// Depends on the engine if this is a input or an output...
// The static engine uses this to set it's fixed pwm duty
// The pid engine uses to display it's current pwm duty
// If you change it when it's an output (pid) your changes will be overwritten on the next cycle
float curDutyPercent = 0;

// ==================================================
// Timing
// ==================================================

// most of the sub-systems are now tasks and don't need a loop timer anymore

unsigned long lastLogUpdate = 0;     // last loging (not really used anymore)
unsigned long lastControlUpdate = 0; // last control / logic engine run
unsigned long lastGraphStore = 0;    // last storeage of graph data to littlefs nv storage

// monitor loop() cycle times for debuging
unsigned long lastLoop = 0;
unsigned long avgLoop = 0;
unsigned long sumLoop = 0;
unsigned long cntLoop = 0;

// this has more than gfx stuff now
// todo: fix name / break things up into files
#include "gfx.h" // fix for arduino messing up prototypes

// -----------------------------------------------------------------------------
// RGB565 colors
// -----------------------------------------------------------------------------
/*
static constexpr uint16_t COLOR_BLACK = 0x0000;
static constexpr uint16_t COLOR_WHITE = 0xFFFF;
static constexpr uint16_t COLOR_GRID = 0x4208;
static constexpr uint16_t COLOR_ZERO = 0x7BEF;
static constexpr uint16_t COLOR_TRACE = 0x07E0;
static constexpr uint16_t COLOR_TEXT = 0xFFFF;
*/

const uint16_t COLOR_RED = 0xF800;
const uint16_t COLOR_GREEN = 0x07E0;
const uint16_t COLOR_BLUE = 0x001F;
const uint16_t COLOR_YELLOW = 0xFFE0;
const uint16_t COLOR_CYAN = 0x07FF;
const uint16_t COLOR_MAGENTA = 0xF81F;
const uint16_t COLOR_ORANGE = 0xFD20;
const uint16_t COLOR_PURPLE = 0x8010;

// ==================================================
// ADC functions
// ==================================================

void configureAdcs() {
    analogReadResolution( 12 );

    // This does work
    analogSetAttenuation( ADC_11db );

    for( uint8_t i = 0; i < numChannels; i++ ) {
        pinMode( adcPins[i], INPUT );

        /*
         * Use ADC_11db with older Arduino-ESP32 cores.
         *
         * If this name is undefined, use:
         *
         * analogSetPinAttenuation(
         *   adcPins[i],
         *   ADC_ATTEN_DB_11
         * );
         */

        // This doesn't work
        // analogSetPinAttenuation(adcPins[i], ADC_6db);

        // fill buffer with valid data before we start
        int adcRingBufferSize = windowLength * overSampling;
        float average = readStableMilliVolts( adcPins[i], adcRingBufferSize, overSampling );   
        
        adcValues[i] = average;

        rbufCycle( rbg[i], average );

    }
}

uint16_t avgAnalogReadMilliVolts( uint8_t channel, uint16_t count ) {
    uint32_t sum = 0;
    uint16_t value;
    double fValue;

    for( uint16_t i = 0; i < count; i++ )
        // fValue = ewma(filter[channel],(double)
        // analogReadMilliVolts(adcPins[channel]) ); sum += analogRead(pin);
        sum += analogReadMilliVolts( adcPins[channel] );

    value = sum / count;

    // fValue = ewma(filter[channel],(float)value);
    //  if(channel == 9)
    //  rlog.printf("avg: %d\n",value);

    return ( value );
}

float temperatureStdDev( const float readings[], size_t count ) {
    if( count < 2 ) {
        return NAN;
    }

    // Welford's method
    float mean = 0.0f;
    float sumSquaredDifferences = 0.0f;

    for( size_t i = 0; i < count; i++ ) {
        float delta = readings[i] - mean;
        mean += delta / ( i + 1 );
        float deltaAfterUpdate = readings[i] - mean;
        sumSquaredDifferences += delta * deltaAfterUpdate;
    }

    return sqrtf( sumSquaredDifferences / ( count - 1 ) );
}

/*
Use these to fine-tune the NTC temperature sensors.
0.1C ~= 3mV

Using a spare esp32-s3 I bench tested to see if adc 1&2 returned the
same by connecting a 1V wire to pin 7 & 15 and comparing the return
values from analogReadMilliVolts().  I chose those pin numbers because
they are side by side on my dev board and each is on a different adc.

pin 10 or less are on adc1
pin 11-20 are on adc2

adc2 read about 15 mv higher than adc1 on my test setup.  My actual
machine appears to be about 30mv different based on the numbers, but
since it's sealed up and I can't get a meter to anything anymore I
can't be really sure.

I am sure about the bench tested board.

I have four options, fudge the ADC1 numbers up, fudge the ADC2 numbers
down, ignore it, use the balanceCorrection() function to generate a
custom fudge table for everything but the last two channels.
*/

const float adcFudge = 30;

// float adcCorrection[numChannels] = {adcFudge, adcFudge, adcFudge, adcFudge, adcFudge, adcFudge, adcFudge, 0, 0, 0}; // First seven are on ADC1
// float adcCorrection[numChannels] = {0, 0, 0, 0, 0, 0, 0, -adcFudge, -adcFudge, -adcFudge}; // Last three are on ADC2

// I'm going with nothing at the moment
float adcCorrection[numChannels] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };

/*
I feel like the NWS/NOAA processing global warming data.  If the real data doesn't match our
prediction model, fudge it so it does...  If people notice the bad data, hide it in a mountain
of bad data...
*/

void balanceCorrection() {
    int i;
    float avg, sum;
    int16_t delta[numChannels] = {};

    avg = sum = 0;

    for( i = 0; i < 4; i++ )
        sum += adcValues[i] - adcCorrection[i];

    avg = sum / 4;

    for( i = 0; i < 4; i++ )
        delta[i] = avg - ( adcValues[i] - adcCorrection[i] );

    avg = sum = 0;

    for( i = 4; i < 8; i++ )
        sum += adcValues[i] - adcCorrection[i];

    avg = sum / 4;

    for( i = 4; i < 8; i++ )
        delta[i] = avg - ( adcValues[i] - adcCorrection[i] );

    rlog.printf( "int16_t adcCorrection[numChannels] = {%d, %d, %d, %d, %d, %d, %d, %d, 0, 0};\n", delta[0], delta[1], delta[2], delta[3], delta[4], delta[5],
                 delta[6], delta[7] );

    bool nwsIt = true;

    // If a sensor is more than 35mV off, we have a real problem so don't nwsIt
    for( i = 0; i < 8; i++ )
        if( abs( delta[i] ) > 35 )
            nwsIt = false;

    if( nwsIt )
        for( i = 0; i < 8; i++ )
            adcCorrection[i] = delta[i];
}

int smoothie( int val, int oldVal, int factor ) {
    int delta = val - oldVal;
    return ( val + ( val - oldVal ) / factor );
}

#define NTC_INVALID_MILLIVOLTS INT16_MIN
const float VCC_MV = 3300.0f;
const float R_FIXED = 10440.0f;
const float R0 = 10000.0f;
const float BETA = 3950.0f;
const float T0_K = 298.15f; // 25 °C in Kelvin

// reverse of ntcTemperatureC - it returns the milliVolts of a temperature

float ntcMilliVolts( float temperatureC ) {
    float temperatureK;
    float ntcResistance;
    float millivolts;

    temperatureK = temperatureC + 273.15f;

    /* Reject NaN, infinity, and temperatures at or below absolute zero. */
    if( !isfinite( temperatureC ) || temperatureK <= 0.0f ) {
        rlog.printf( "ntcMilliVolts: invalid temperature: %f\n", temperatureC );
        return NTC_INVALID_MILLIVOLTS;
    }

    /*
     * Inverse Beta equation:
     *
     * R_NTC = R0 * exp(BETA * (1/T - 1/T0))
     */
    ntcResistance = R0 * expf( BETA * ( ( 1.0f / temperatureK ) - ( 1.0f / T0_K ) ) );

    /*
     * Circuit:
     *
     * VCC -> NTC -> ADC junction -> fixed resistor -> GND
     */
    millivolts = VCC_MV * R_FIXED / ( R_FIXED + ntcResistance );

    /* Round to the nearest whole millivolt. */
    // millivolts = roundf( millivolts );

    /* Clamp to the valid int16_t millivolt range. */
    if( millivolts < 0.0f ) {
        millivolts = 0.0f;
    }

    return ( millivolts );
}

float ntcTemperatureC( float millivolts ) {

    // Avoid division by zero and invalid resistance values
    if( millivolts == 0 || millivolts >= VCC_MV ) {
        rlog.printf( "ntcTemperatureC called with invalid value: %f\n", millivolts );
        abort();
        return NAN;
    }

    // For: VCC -> NTC -> ADC junction -> fixed resistor -> GND
    float ntcResistance = R_FIXED * ( ( VCC_MV / millivolts ) - 1.0f );

    // Beta equation
    float temperatureK = 1.0f / ( ( 1.0f / T0_K ) + ( log( ntcResistance / R0 ) / BETA ) );

    return temperatureK - 273.15f;
}

/* example usage
float filtered = 0.0f;  // Initialize once
float alpha = 0.2f;     // Lower = smoother, slower response

float output = ewmaFilter(new_sample, alpha, &filtered);
*/

float ewmaFilter( float input, float alpha, float *state ) {
    // alpha should be between 0.0f and 1.0f
    *state = alpha * input + ( 1.0f - alpha ) * ( *state );
    return *state;
}

// added support for a 1mv deadband

// Returns <0 on error, millivolts average otherwise.
// Fills a ring buffer of count elements on the first run.
// After the ring buffer is full, it adds overSampling new data points,
// averages the buffer, and returns that average.
// The buffer is freed and recreated if count changes.
// Not reentrant-safe; used on a single core/function/loop.

float readStableMilliVolts( int pin, int count, int extra ) {
    // All of the static state per pin data...
    const int maxPin = 20; // max ADC pins on an ESP32-S3
    static int16_t *data[maxPin] = {};
    static size_t dataCount[maxPin] = {};
    static size_t stored[maxPin] = {};
    static size_t nextIndex[maxPin] = {};
    static float ewma[maxPin] = {};

    // Deadband state: values are millivolts, not raw ADC counts.
    static float lastAverage[maxPin] = {};
    static bool haveLastAverage[maxPin] = {};

    int newReadings = 0; // Not static, so we get extraReadings new readings every call

    if( pin < 0 || pin >= maxPin || count == 0 ) {
    	rlog.printf("readStableMilliVolts: invalid pin: %d\n",pin);
        return -1;
    }

    if( count > SIZE_MAX / sizeof( *data[pin] ) )
        return -2;

    // Recreate the buffer if the requested window size changed.
    if( count != dataCount[pin] ) {
        rlog.printf( "re/creating adc ring buffer of size %zu with extra %d\n", count, extra );
        int16_t *tmp = (int16_t *)calloc( count, sizeof( *data[pin] ) );

        if( tmp == nullptr )
            return -3;

        free( data[pin] );
        data[pin] = tmp;
        dataCount[pin] = count;
        stored[pin] = 0;
        nextIndex[pin] = 0;
        haveLastAverage[pin] = false;
    }

    const unsigned long start = millis();

    while( true ) {
        const int16_t reading = (int16_t)analogReadMilliVolts( pin );

        data[pin][nextIndex[pin]] = reading;
        nextIndex[pin] = ( nextIndex[pin] + 1 ) % count;

        if( stored[pin] < count )
            stored[pin]++;
        else
            newReadings++; // Counts new readings after the ring buffer is full

        // Once we have extraReadings + a full ring buffer, return the average.
        if( newReadings >= extra ) {
            int16_t low = data[pin][0];
            int16_t high = data[pin][0];
            int32_t sum = 0;

            for( size_t i = 0; i < count; i++ ) {
                if( data[pin][i] < low )
                    low = data[pin][i];

                if( data[pin][i] > high )
                    high = data[pin][i];

                sum += data[pin][i];
            }

            float average = ( (float)sum / (float)count );

            // average = roundf(average * 100.0) / 100.0;

            // Hold the previous result if the new average is within +/- 0.01 C.
            // This messes with the direction finding, we're better off dealing with a
            // little noise
            if( 0 ) // testing
                if( haveLastAverage[pin] ) {
                    const float difference = ntcTemperatureC( average ) - ntcTemperatureC( lastAverage[pin] );

                    if( fabsf( difference ) <= 0.01 )
                        return lastAverage[pin];
                }

            // ewma the number
            if( 0 ) {
                const float alpha = 0.04f; // Lower = smoother, slower response

                if(ewma[pin] == 0)
                	ewma[pin] = average;
                //if(pin == 16)
                	//Serial.printf("raw C: %6.3f ",ntcTemperatureC( average ) );
                
                float output = ewmaFilter( average, alpha, &ewma[pin] );

                lastAverage[pin] = output;
            } else {
                lastAverage[pin] = average;
            }

            haveLastAverage[pin] = true;
            return ( lastAverage[pin] );
        }
    }
}

/******************/
/* FreeRTOS tasks */
/******************/
// softpwm settings

// returns the duty for a given percent and max duty
#define DUTY( percent, maxduty ) (int)( percent * (float)maxduty / 100.0f )

const int numSwitches = 4;
const uint32_t periodMs = 2000;
const uint32_t maxDuty = periodMs / portTICK_PERIOD_MS; // actual number of real duty levels
const uint32_t dutyStep = maxDuty / numSwitches;

bool disableChannel[4] = {};

bool isDisabled( int chan ) {

    // check for saftyCheck disable
    // these will timeout and self reset
    if( disableChannel[chan] )
        return true;

    // check for manual disable (gem menu disable options)
    // manual disables do not timeout and persist across power cycles

    if( disableChan1 && chan == 0 )
        return true;
    if( disableChan2 && chan == 1 )
        return true;
    if( disableChan3 && chan == 2 )
        return true;
    if( disableChan4 && chan == 3 )
        return true;

    return false;
}

// Maximum time between checks of isDisabled(). Choose this to suit your safety needs.
const uint32_t maxSafetyPollMs = 1000;

const uint32_t switchOffDelayMs = 7;

/*
switchTask handles the software PWM.
Relies on external variables:
    curDutyPercent, maxDuty, COOLER_PIN, switchMutex, powerMutex,
    powerSetting, isDisabled(), DUTY(), and rlog.
*/
void switchTask( void *parameter ) {
    // physical outputs
    int outputs[numSwitches];
    uint32_t duty = 0;
    bool changed = false;

    for( ;; ) {
        if( xSemaphoreTake( switchMutex, pdMS_TO_TICKS( 20 ) ) == pdTRUE ) {
          //  float scaledPercent = ( curDutyPercent > 0.0f ) ? 60.0f + 0.40f * curDutyPercent : 0.0f;

          //  duty = DUTY( scaledPercent, maxDuty );
          	duty = DUTY( curDutyPercent, maxDuty );
            
          	for( int i = 0; i < numSwitches; i++ ) {
                if( isDisabled( i ) ) {
                    outputs[i] = LOW;
                } else {
                    outputs[i] = softwarePwm( duty, periodMs, ( periodMs / numSwitches ) * i );
                }

                digitalWrite( COOLER_PIN[i], outputs[i] );
            }

            // Update the shared state atomically as one batch.

            // FIXME: testing not using a mutex.  These are just indicators, if they get
            // out of sync it really shouldn't matter...
            // if( xSemaphoreTake( powerMutex, pdMS_TO_TICKS( 20 ) ) == pdTRUE ) {

            for( int i = 0; i < numSwitches; i++ ) {
                if( outputs[i] != powerSetting[i] )
                    changed = true;

                powerSetting[i] = outputs[i];
            }

            //     xSemaphoreGive( powerMutex );
            // } else {
            //     rlog.println( "switchTask: took too long to get powerMutex" );
            //}

            xSemaphoreGive( switchMutex );

            if( changed )
                notifyHeaderTask();
        } else {
            rlog.println( "switchTask: took too long to get switchMutex" );
        }

        uint32_t waitMs = msUntilNextPwmEdge( duty );

        if( waitMs == UINT32_MAX || waitMs > maxSafetyPollMs )
            waitMs = maxSafetyPollMs;

        TickType_t waitTicks = pdMS_TO_TICKS( waitMs );
        if( waitTicks == 0 )
            waitTicks = 1;

        ulTaskNotifyTake( pdTRUE, waitTicks );
    }
}

// The task handle lets code that changes duty or disabled state wake the task early.
TaskHandle_t switchTaskHandle = nullptr;

void setupSwitchTask() {
    for( int i = 0; i < numSwitches; ++i ) {
        pinMode( COOLER_PIN[i], OUTPUT );
        digitalWrite( COOLER_PIN[i], LOW );
    }

    BaseType_t result = xTaskCreate( switchTask, "switchTask",
                                     4096, // stack size; adjust if needed
                                     nullptr,
                                     6, // task priority
                                     &switchTaskHandle );

    if( result != pdPASS ) {
        switchTaskHandle = nullptr;
        rlog.println( "Failed to create switchTask" );
    }

    rlog.printf( "maxDuty: %lu tick: %lums\n", maxDuty, (unsigned long)portTICK_PERIOD_MS );
}

// Call this after changing curDutyPercent or a switch's disabled state.
void notifySwitchTask() {
    if( switchTaskHandle != nullptr )
        xTaskNotifyGive( switchTaskHandle );
}

// The power indicator control

void headerTask( void *prarm ) {
    for( ;; ) {
        if( xSemaphoreTake( displayMutex, pdMS_TO_TICKS( 100 ) ) == pdTRUE ) {
            drawHeader( tft );

            xSemaphoreGive( displayMutex );
        }

        TickType_t waitTicks = pdMS_TO_TICKS( 2000 );

        // Wakes on timeout or when another part of the program notifies the task.
        ulTaskNotifyTake( pdTRUE, waitTicks );
    }
}
TaskHandle_t headerTaskHandle = nullptr;

void setupHeaderTask() {
    BaseType_t ok =
        // xTaskCreatePinnedToCore(
        xTaskCreate( headerTask, "Header Task",
                     8192,             // stack size
                     nullptr,          // Task parameter
                     1,                // priority
                     &headerTaskHandle // Task handle
                                       //     ,1 // core number
        );

    if( ok != pdPASS ) {
        rlog.println( "Could not create header task" );
    }
}

// Call this after changing the power levels.
void notifyHeaderTask() {
    if( headerTaskHandle != nullptr )
        xTaskNotifyGive( headerTaskHandle );
}
/*
Depending on how NTC's are wired and what resistance is used for the fixed resistor.  The
min/max voltages read by the esp32's ADC will change.

10K fixed resistor:

Assuming a 10 kΩ NTC at 25°C, β = 3950 K, and an ideal 3.3 V divider with a 10 kΩ fixed resistor:

| Temperature | NTC to VCC, fixed resistor to GND | Fixed resistor to VCC, NTC to GND
| −10°C | 0.48 V | 2.82 V |
| 0°C | 0.76 V | 2.54 V |
| 10°C | 1.09 V | 2.21 V |
| 20°C | 1.46 V | 1.84 V |
| 25°C | 1.65 V | 1.65 V |
| 30°C | 1.83 V | 1.47 V |
| 40°C | 2.16 V | 1.14 V |

Across the range, **NTC to VCC** reads low at −10°C (about **0.48 V**) and high at 40°C (about **2.16 V**). **NTC to GND** reads high at −10°C (about **2.82
V**) and low at 40°C (about **1.14 V**). These are calculated divider voltages; ADC input loading and resistor/thermistor tolerances may affect actual readings.

37k fixed resistor:

| Temperature | NTC to VCC, 37 kΩ resistor to GND | 37 kΩ resistor to VCC, NTC to GND
| −10°C | 1.28 V | 2.02 V |
| 0°C | 1.73 V | 1.57 V |
| 10°C | 2.14 V | 1.16 V |
| 20°C | 2.46 V | 0.84 V |
| 25°C | 2.60 V | 0.70 V |
| 30°C | 2.71 V | 0.59 V |
| 40°C | 2.89 V | 0.41 V |

Across −10°C to 40°C, the first orientation ranges from **1.28 V to 2.89 V**; the second ranges from **2.02 V down to 0.41 V**. These are ideal calculated
values.

Summery:

    We use analogReadMilliVolts which returns a number with 11.6884 bits of information (log2(3300mV))

    Then we use multi sampling (upto 256 samples) to generate another ~3bits (64 samples) or
    ~4bits (256 samples) bits of information. (multi samples configured in the GEM menu)

    We then take that 14.7 - 15.7 bit number, scale it to myriovolts (10,000th of a volt) and store it into the 15 bit interger
    (+/- 32767) with ringBufGraph.  The ringBufGraph is only used for display so a little clipping isn't going to matter much,
    but the graphs look a lot better when using the full 15bits available.

    The highest voltage returned from any of the combinations above was 2.89v, which when converted to an interger myrioVolts
    (1/10000 of a volt), becomes 28,900 (~14.818 bits) which just fits into the 15bits (max 32767) of an int16_t .

    This may seem like a lot of extra work, but it means being able to measure the temperature down to a hundred of a C and
    see a 0.01C change on the graphs.
*/

void ADCTask( void *prarm ) {
    for( ;; ) {
        unsigned long start = millis();

        for( int i = 0; i < numChannels; i++ ) {

            // Then we scale it to myriovolts and store it into the 15 bit ringBufGraph.
            int adcRingBufferSize = windowLength * overSampling;
            float average = readStableMilliVolts( adcPins[i], adcRingBufferSize, overSampling ) + adcCorrection[i];

            adcValues[i] = average;

            rbufCycle( rbg[i], average );

            // Serial.printf("adc read of channel %d took %lums\n",i,millis()-start);
        }

        // this is only used to tell setup() that it's safe to startup the graphing
        ADCReady = true;

        // keep track of time used so we and keep a steady 1 sec update
        const unsigned long usedMs = millis() - start;

        if( usedMs >= 1000 )
            rlog.printf( "ADCTask: took %lums to read data for all channels\n", usedMs );

        // if we finish early (<1second) then wait for the next second
        const unsigned long delay = constrain( 1000 - usedMs, 1, 1000 );

        // lets not hog the cpu and keep a 1 sec time budget

        vTaskDelay( pdMS_TO_TICKS( delay ) );
    }
}

TaskHandle_t ADCTaskHandle = nullptr;

void setupADCTask() {
    BaseType_t ok =
        // xTaskCreatePinnedToCore(
        xTaskCreate( ADCTask, "ADC Reading",
                     8192,          // stack size
                     nullptr,       // Task parameter
                     1,             // lowest priority
                     &ADCTaskHandle // Task handle
                                    //     ,1 // core number
        );

    if( ok != pdPASS ) {
        rlog.println( "Could not create ADC task" );
    }
}
// handles the TFT display output

void graphTask( void *parameter ) {
    for( ;; ) {
        unsigned long start = millis();

        if( enableGraph ) {
            const int16_t headerHeight = 20;
            const int16_t xSpacing = 120;
            const int16_t ySpacing = ( TFT_HEIGHT - headerHeight ) / 5; // -1
            const int16_t graphHeight = ySpacing - 2;
            const int16_t graphWidth = xSpacing - 4;

            // -1 == all channels
            if( curChannel == -1 ) {
                if( xSemaphoreTake( displayMutex, pdMS_TO_TICKS( 200 ) ) == pdTRUE ) {
                    for( int chan = 0; chan < 4; chan++ )
                        drawGraph( tft, chan, 1, ySpacing * chan + headerHeight, graphWidth, graphHeight, BLUE );

                    for( int chan = 0; chan < 4; chan++ )
                        drawGraph( tft, chan + 4, 1 + xSpacing, ySpacing * chan + headerHeight, graphWidth, graphHeight, RED );

                    // row 5 - the main cold output and hot end output
                    drawGraph( tft, 8, 1, ySpacing * 4 + headerHeight, graphWidth, graphHeight, BLUE );
                    drawGraph( tft, 9, xSpacing, ySpacing * 4 + headerHeight, graphWidth, graphHeight, RED );
                    xSemaphoreGive( displayMutex );
                } else {
                    rlog.println( "failed to get displayMutex in graphTask:all channels" );
                }
            } else {
                if( xSemaphoreTake( displayMutex, pdMS_TO_TICKS( 200 ) ) == pdTRUE ) {
                    // tft.fillScreen(BLACK);

                    drawGraph( tft, curChannel, 1, headerHeight, 240 - 2, 240 - headerHeight - 2, WHITE );

                    drawHeader( tft );

                    xSemaphoreGive( displayMutex );
                } else {
                    rlog.println( "failed to get displayMutex in graphTask:one channel" );
                }
            }

            // next switch to text mode / drawAdcDisplay we will clear the display
            needClear = true;
        } else {
            // enableGraph == false
            // text mode
            if( xSemaphoreTake( displayMutex, pdMS_TO_TICKS( 100 ) ) == pdTRUE ) {
                if( needClear == true ) {
                    tft.maskClear();
                    tft.cls();
                    needClear = false;
                }
                drawHeader( tft );
                drawAdcDisplay();
                xSemaphoreGive( displayMutex );
            } else {
                rlog.println( "failed to get displayMutex in graphTask:text mode" );
            }
        }

        unsigned long end = millis();
        // rlog.printf("Time to draw: %lu\n", end - start);

        // Prevent the task from using 100% CPU.
        vTaskDelay( pdMS_TO_TICKS( ( enableGraph ) ? 1000 : 500 ) );
    }
}

TaskHandle_t graphTaskHandle = nullptr;

// Call this once from setup()
void setupGraphTask() {

    // xTaskCreatePinnedToCore(
    xTaskCreate( graphTask,       // Task function
                 "graphTask",     // Task name
                 5000,            // Stack size
                 nullptr,         // Task parameter
                 1,               // Task priority
                 &graphTaskHandle // Task handle
                                  //    ,0
                                  //// Core number: 0 or 1
    );
}

// creates graph png images in the background for the html portal

static void graphCreatorTask( void *parameter ) {
    int channel = 0;

    for( ;; ) {
        createGraphImage( channel ); // now returns bool
        channel = ( channel + 1 ) % numChannels;

        // Briefly block so the idle task and other priority-0 tasks can run.
        vTaskDelay( 100 );
    }
}

TaskHandle_t graphImageTaskHandle = nullptr;

void setupGraphImageTask() {
    BaseType_t ok =
        // xTaskCreatePinnedToCore(
        xTaskCreate( graphCreatorTask, "graphCreator",
                     8192,                 // stack size
                     nullptr,              // Task parameter
                     tskIDLE_PRIORITY,     // lowest priority
                     &graphImageTaskHandle // Task handle
                                           //     ,1 // core number
        );

    if( ok != pdPASS ) {
        rlog.println( "Could not create graph creator task" );
    }
}

// a flicker free text printer
// it clears and prints one character at a time
// remindes me of the old serial terminals, works well
// add a space at the end of the string so it will erase a bit extra

void clearPrint( Adafruit_GFX &display, const char *text, int16_t x, int16_t y, uint16_t textColor, uint16_t backgroundColor, uint8_t textSize = 1,
                 int16_t padding = 0 ) {
    display.setTextSize( textSize );
    display.setTextColor( textColor );

    int16_t cursorX = x;
    int16_t cursorY = y;

    for( const char *p = text; *p != '\0'; ++p ) {
        // Measure just this character at the current cursor position.
        char character[2] = { *p, '\0' };
        int16_t textX, textY;
        uint16_t textWidth, textHeight;

        display.getTextBounds( character, cursorX, cursorY, &textX, &textY, &textWidth, &textHeight );

        // Clear this character's area, then draw it.
        display.fillRect( textX - padding, textY - padding, textWidth + ( padding * 2 ), textHeight + ( padding * 2 ), backgroundColor );

        display.setCursor( cursorX, cursorY );
        display.print( *p );

        // Use the display's updated cursor so font-specific character widths
        // are handled correctly.
        cursorX = display.getCursorX();
        cursorY = display.getCursorY();
    }
}

// text mode tft display

void drawAdcDisplay() {
    int row, col, x, y, chan;
    char buf[64];
    float temp;
    static unsigned long lastSlopeCalc, lastLog;
    unsigned long now = millis();
    static float oldTemp, slope;
    float hotSum = 0;
    float coldSum = 0;
    float hotAvg;
    float coldAvg;
    int scale;

    if( now - lastLog > 10000 )
        Serial.println( "====== ADC Readings =======\n" );

    for( chan = 0; chan < 10; chan++ ) {
        row = chan;
        col = 0;

        x = 0;
        y = row * 22;

        temp = ntcTemperatureC( adcValues[chan] );

        if( chan < 4 )
            coldSum += temp;
        if( chan >= 4 && chan < 8 )
            hotSum += temp;

        struct rbufGraph *graph = rbg[chan];
        scale = min( rbufMaxScale( rbg[chan] ), 5 );
        struct rbuf *rb = graph->rb[scale];

        slope = rbufCalcSlope( rb ) / 60.0; // convert to C/Minute

        // if(millis() < 240000)
        //	slope = 0.0;

        snprintf( buf, 64, "%-2s %6.3fC %6.3fC ", channelName( chan ), temp, slope );

        clearPrint( tft,
                    buf, // text string
                    10 + x, 20 + y,
                    WHITE, // fg color
                    BLACK, // bg color
                    2,     // text size
                    2      // padding
        );

        if( now - lastLog > 10000 ) {
            float nextTemp, crossTemp;

            if( chan < 4 ) {
                nextTemp = ntcTemperatureC( adcValues[chan + 4] );
                crossTemp = ntcTemperatureC( adcValues[7 - chan] );
            } else if( chan >= 4 && chan < 8 ) {
                nextTemp = ntcTemperatureC( adcValues[chan - 4] );
                crossTemp = 0;
            } else if( chan == 8 ) {
                nextTemp = ntcTemperatureC( adcValues[9] );
                crossTemp = 0;
            } else if( chan == 9 ) {
                nextTemp = ntcTemperatureC( adcValues[8] );
                crossTemp = 0;
            }
            float diff = temp - nextTemp;
            float diff2 = temp - crossTemp;

            // add on some extra info for the serial port
            if( chan < 4 )
                Serial.printf( "%s C%d-H%d: %7.3f C%d-H%d: %7.3f Slope: %9.6fC/M\n", buf, chan + 1, chan + 1, diff, chan + 1, 3 - chan + 1, diff2, slope );
            else
                Serial.printf( "%s C-H: %7.3f Slope: %9.6fC/M\n", buf, diff, slope );
        }
    } // end for loop

    temp = ntcTemperatureC( adcValues[8] ); // Cold Tower

    if( now - lastSlopeCalc > 1000 ) {
        slope = ( temp - oldTemp ) / (float)( ( now - lastSlopeCalc ) / 1000.0 );

        if( now - lastSlopeCalc > 60000 * 10 ) {
            lastSlopeCalc = now;
            oldTemp = temp;
        }
    }

    if( now - lastLog > 10000 ) {
        coldAvg = coldSum / 4.0;
        hotAvg = hotSum / 4.0;

        Serial.println();

        Serial.printf( "using scale: %d - %lu\n", scale, millis() );

        Serial.printf( "Cold Average: %6.3f\n", coldAvg );
        for( int i = 0; i < 4; i++ ) {
            temp = ntcTemperatureC( adcValues[i] );
            Serial.printf( "C%d: %6.3f - average = %6.3f\n", i + 1, temp, temp - coldAvg );
        }

        Serial.println();
        Serial.printf( "Hot Average: %6.3f\n", hotAvg );
        for( int i = 0; i < 4; i++ ) {
            temp = ntcTemperatureC( adcValues[i + 4] );
            Serial.printf( "H%d: %6.3f - average = %6.3f\n", i + 1, temp, temp - hotAvg );
        }

        Serial.printf( "\nCT 60 Second Slope: %0.6f C/M  duty: %6.3f%%\n", slope * 60.0, curDutyPercent );

        /*
            enable if you want to see correction numbers that would balance your C1-4 and H1-4 temperature readings

            The four cold channels and the four hot channels each go into a manifold and become one coolant stream.
            That should make them all the same temperature, more or less, in a perfect world.  The real world is
            a little different.  Different resistance (both electrical and mechanical) will result in different
            flows (amps and l/Hr) and thus different temperatures.

            how to use:

            One time correction:
            let the system set overnight with all channels disabled (no peliter power), then grab the correction line
            from the serial output and replace the line at the top of adcRead(), then turn off nws mode.

            Full NWS/NOAA mode
            Just enable this line and leave it on.  It will calculate the correct offsets and apply them as it runs.
        */

        // balanceCorrection();

        Serial.println( "=====\n" );

        lastLog = now;
    } // lastLog check
}

const uint16_t WAIT_BACKGROUND = 0x0000;    // Black
const uint16_t WAIT_TEXT_COLOR = 0xFFFF;    // White
const uint16_t WAIT_SPINNER_COLOR = 0x07FF; // Cyan
const uint16_t WAIT_DIM_COLOR = 0x7BEF;     // Gray

// Draw one frame of the spinner
void drawSpinnerFrame( Adafruit_GFX &display, int16_t centerX, int16_t centerY, uint8_t frame, uint16_t backgroundColor ) {
    const int16_t innerRadius = 5;
    const int16_t outerRadius = 16;

    // Eight predefined spoke directions
    const int8_t dx[] = { 0, 7, 10, 7, 0, -7, -10, -7 };
    const int8_t dy[] = { -10, -7, 0, 7, 10, 7, 0, -7 };

    // Clear the previous spinner frame
    display.fillCircle( centerX, centerY, outerRadius + 2, backgroundColor );

    // Draw all spinner spokes
    for( uint8_t i = 0; i < 8; i++ ) {
        uint8_t spoke = ( i + frame ) % 8;

        uint16_t color = ( i == 0 ) ? WAIT_SPINNER_COLOR : WAIT_DIM_COLOR;

        display.drawLine( centerX + ( dx[spoke] * innerRadius ) / 10, centerY + ( dy[spoke] * innerRadius ) / 10, centerX + ( dx[spoke] * outerRadius ) / 10,
                          centerY + ( dy[spoke] * outerRadius ) / 10, color );
    }
}

// Call this repeatedly while waiting
void updatePleaseWait( Adafruit_GFX &display, bool active, uint16_t backgroundColor = WAIT_BACKGROUND ) {
    static bool started = false;
    static uint32_t lastUpdate = 0;
    static uint8_t frame = 0;

    uint32_t now = millis();

    // Stop and clear the wait screen
    if( !active ) {
        if( started ) {
            display.fillScreen( backgroundColor );
            started = false;
            frame = 0;
        }
        return;
    }

    // Set up the message on the first call
    if( !started ) {
        started = true;
        frame = 0;

        display.fillScreen( backgroundColor );

        display.setTextSize( 2 );
        display.setTextColor( WAIT_TEXT_COLOR, backgroundColor );

        const char message[] = "Please Wait";
        int16_t textX, textY;
        uint16_t textWidth, textHeight;

        display.getTextBounds( message, 0, 0, &textX, &textY, &textWidth, &textHeight );

        int16_t messageX = ( display.width() - textWidth ) / 2;
        int16_t messageY = display.height() / 2 - 35;

        display.setCursor( messageX, messageY );
        display.print( message );

        lastUpdate = now - 500; // Draw the first spinner immediately
    }

    // Advance the spinner every 500 milliseconds
    if( (uint32_t)( now - lastUpdate ) >= 500 ) {
        lastUpdate = now;
        frame = ( frame + 1 ) % 8;

        drawSpinnerFrame( display, display.width() / 2, display.height() / 2 + 5, frame, backgroundColor );
    }
}

/*
I was having a problem with settings disapearing after flashing so
the prefs load/save code is bloated with error checking.  The problem
was Arduino was writing boot_app0.bin at 0xE000 and erasing 0xE000–0xFFFF
even though my partition table didn't have a ota partition. Adding an
otadata partition worked around it.

# Name,     Type, SubType, Offset,   Size,      Flags
nvs,        data, nvs,     0x9000,   0x5000,
otadata,    data, ota,     0xE000,   0x2000,
factory,    app,  factory, 0x10000,  0x300000,
littlefs,   data, littlefs,0x310000, 0x4E0000,
coredump,   data, coredump,0x7F0000, 0x10000,

*/

Preferences prefs;

static void logPrefError( const char *operation, const char *key ) { rlog.printf( "Preferences %s failed for key '%s'\n", operation, key ); }

static int32_t readInt( const char *key, int32_t fallback ) {
    if( !prefs.isKey( key ) ) {
        logPrefError( "read (key missing; using default)", key );
        return fallback;
    }
    return prefs.getInt( key, fallback );
}

static float readFloat( const char *key, float fallback ) {
    if( !prefs.isKey( key ) ) {
        logPrefError( "read (key missing; using default)", key );
        return fallback;
    }
    return prefs.getFloat( key, fallback );
}

static bool readBool( const char *key, bool fallback ) {
    if( !prefs.isKey( key ) ) {
        logPrefError( "read (key missing; using default)", key );
        return fallback;
    }
    return prefs.getBool( key, fallback );
}

static bool checkWrite( size_t bytesWritten, const char *key ) {
    if( bytesWritten == 0 ) {
        logPrefError( "write", key );
        return false;
    } else {
        // rlog.printf("%s wrote %d bytes\n",key,bytesWritten);
    }
    return true;
}

static bool writeInt( const char *key, int32_t value ) { return checkWrite( prefs.putInt( key, value ), key ); }

static bool writeFloat( const char *key, float value ) { return checkWrite( prefs.putFloat( key, value ), key ); }

static bool writeBool( const char *key, bool value ) { return checkWrite( prefs.putBool( key, value ), key ); }

static void loadSettings() {
    if( !prefs.begin( "vortex", true ) ) {
        logPrefError( "open for reading", "vortex" );
        return;
    }

    rlog.println( "loadSettings()" );

    overSampling = readInt( "overSampling", overSampling );
    windowLength = readInt( "windowLength", windowLength );

    setPointT = readFloat( "setPointT", setPointT );
    setPointM = readFloat( "setPointM", setPointM );
    waterMark = readFloat( "waterMark", waterMark );

    kP = readFloat( "kP", kP );
    kI = readFloat( "kI", kI );
    kD = readFloat( "kD", kD );
    kBias = readFloat( "kBias", kBias );
    curDutyPercent = readFloat( "curDutyPercent", curDutyPercent );

    curEngine = readFloat( "Engine", curEngine );

    autoZoom = readBool( "autoZoom", autoZoom );
    curChannel = readInt( "curChannel", curChannel );
    curScale = readInt( "curScale", curScale );
    enableGraph = readBool( "enableGraph", enableGraph );

    if( curChannel < -1 || curChannel >= numChannels )
        curChannel = -1;
    graphAll = ( curChannel == -1 );

    for( int i = 0; i < 4; i++ ) {
        char key[12];

        //       snprintf(key, sizeof(key), "power%d", i);
        //       powerSetting[i] = readBool(key, powerSetting[i]);

        snprintf( key, sizeof( key ), "disable%d", i );
        bool disabled = readBool( key, false );

        switch( i ) {
        case 0:
            disableChan1 = disabled;
            break;
        case 1:
            disableChan2 = disabled;
            break;
        case 2:
            disableChan3 = disabled;
            break;
        case 3:
            disableChan4 = disabled;
            break;
        }
    }

    prefs.end();
}

void saveSettings() {
    kP = constrain( kP, 0.0, 10000.0 );
    kI = constrain( kI, 0.0, 10000.0 );
    kD = constrain( kD, 0.0, 10000.0 );
    kBias = constrain( kBias, 0.0, 10000.0 );

    if( !prefs.begin( "vortex", false ) ) {
        logPrefError( "open for writing", "vortex" );
        return;
    }

    rlog.println( "saveSettings()" );

    writeInt( "overSampling", overSampling );
    writeInt( "windowLength", windowLength );

    writeFloat( "setPointT", setPointT );
    writeFloat( "setPointM", setPointM );
    writeFloat( "waterMark", waterMark );

    writeFloat( "kP", kP );
    writeFloat( "kI", kI );
    writeFloat( "kD", kD );
    writeFloat( "kBias", kBias );
    writeFloat( "curDutyPercent", curDutyPercent );
    writeFloat( "Engine", curEngine );

    writeBool( "autoZoom", autoZoom );
    writeInt( "curChannel", curChannel );
    writeInt( "curScale", curScale );
    writeBool( "enableGraph", enableGraph );

    for( int i = 0; i < 4; i++ ) {
        char key[12];

        // powersettings are now
        //       snprintf(key, sizeof(key), "power%d", i);
        //        writeBool(key, powerSetting[i]);

        snprintf( key, sizeof( key ), "disable%d", i );
        bool disabled = false;

        switch( i ) {
        case 0:
            disabled = disableChan1;
            break;
        case 1:
            disabled = disableChan2;
            break;
        case 2:
            disabled = disableChan3;
            break;
        case 3:
            disabled = disableChan4;
            break;
        }

        writeBool( key, disabled );
    }

    prefs.end();

    // wake up the pwm incase any pid/pwm settings changed.
    notifySwitchTask();
}
void showMem() {
    String s;

    printMem();
    printStaMac();

    s = rlog.toString();

    popUpTail( s, false );
}
void showLogs() {
    String s;

    s = rlog.toString();

    popUpTail( s, false );
}

const char *tStr( unsigned long ms ) {
    static char buf[24];

    unsigned long totalSeconds = ms / 1000UL;
    unsigned long days = totalSeconds / 86400UL;
    unsigned long hours = ( totalSeconds / 3600UL ) % 24UL;
    unsigned long minutes = ( totalSeconds / 60UL ) % 60UL;
    unsigned long seconds = totalSeconds % 60UL;

    snprintf( buf, sizeof( buf ), "%lu:%02lu:%02lu:%02lu", days, hours, minutes, seconds );
    return buf;
}

// FIXME: this can crash

void clearGraphs() {
    for( int i; i < numChannels; i++ )
        rbufClearAll( rbg[i] );
}
void saveGraphs() {
    // flush the empty graphs to nv storage
    bool ok = storeGraphs( rbg, numChannels );

    if( ok )
        rlog.println( "Saving finished ok" );
    else
        rlog.println( "Error saving graph data to nv memory" );

    curScale = 0;
}

void loadGraphs() {
    // flush the empty graphs to nv storage
    bool ok = restoreGraphs( rbg, numChannels );

    if( ok )
        rlog.println( "Loading finished ok" );
    else
        rlog.println( "Error loading graph data from nv memory" );

    curScale = 0;
}
// ==================================================
// GEM menu
// ==================================================

// export the gem channel names for use outside of gem

const char *channelName( int chan ) {
    int i;

    for( i = 0; i < numChannels + 1; i++ ) {
        if( chan == channelOptions[i].val_int )
            return ( channelOptions[i].name );
    }
    return ( "??" );
}

GEMSelect channelSelect( sizeof( channelOptions ) / sizeof( SelectOptionInt ), channelOptions, GEM_LOOP );
GEMSelect engineSelect( sizeof( engineOptions ) / sizeof( SelectOptionInt ), engineOptions, GEM_LOOP );

GEMSpinnerBoundariesInt scaleBounds = { .step = 1, .min = 0, .max = maxScale - 1 };
GEMSpinner scaleSpinner( scaleBounds );

GEMSpinnerBoundariesFloat setPointBounds = { .step = 0.1, .min = -20.0, .max = 20.0 };
GEMSpinnerBoundariesFloat waterMarkBounds = { .step = 0.01, .min = 0.0, .max = 5.0 };
GEMSpinnerBoundariesInt adcBoundsRing = { .step = 1, .min = 1, .max = 60 };          // adc's ring buffer size
GEMSpinnerBoundariesInt adcBoundsOverSampling = { .step = 4, .min = 4, .max = 256 }; // how many new readings to take per cycle

GEMSpinner setPointTSpinner( setPointBounds );
GEMSpinner setPointMSpinner( setPointBounds );
GEMSpinner waterMarkSpinner( waterMarkBounds );
GEMSpinner adcSpinnerRing( adcBoundsRing );
GEMSpinner adcSpinnerOverSampling( adcBoundsOverSampling );

GEMPage menuPageMain( "Settings" );

GEMItem menuItemScale( "Zoom:", curScale, scaleSpinner, saveSettings );
GEMItem menuItemSetPointT( "SetPoint:", setPointT, setPointTSpinner, saveSettings );
GEMItem menuItemSetPointM( "Min Temp:", setPointM, setPointMSpinner, saveSettings );
GEMItem menuItemAutoZoom( "Auto Zoom:", autoZoom, saveSettings );
GEMItem menuItemEnableGraph( "Graph On:", enableGraph, saveSettings );
GEMItem menuItemChannelSelect( "Channel:", curChannel, channelSelect, saveSettings );

// on some engines this is read-only (pid,bang,custom), on some it is writeable (static)
// loop() watches this and forces a GEM drawMenu() if it changes
GEMItem menuItemCurDutyPercent( "Duty (%)", curDutyPercent, saveSettings );
GEMItem menuItemKP( "kP", kP, saveSettings );
GEMItem menuItemKI( "kI", kI, saveSettings );
GEMItem menuItemKD( "kD", kD, saveSettings );
GEMItem menuItemKBias( "kBias", kBias, saveSettings );
GEMItem menuItemWaterMark( "Watermark:", waterMark, waterMarkSpinner, saveSettings );
GEMItem menuItemEngineSelect( "Engine:", curEngine, engineSelect, saveSettings );

GEMItem menuItemDisableChan1( "DisableC1:", disableChan1, saveSettings );
GEMItem menuItemDisableChan2( "DisableC2:", disableChan2, saveSettings );
GEMItem menuItemDisableChan3( "DisableC3:", disableChan3, saveSettings );
GEMItem menuItemDisableChan4( "DisableC4:", disableChan4, saveSettings );

GEMItem menuItemWindowLength( "Wndow Len:", windowLength, adcSpinnerRing, saveSettings );
GEMItem menuItemOverSampling( "OverSamp:", overSampling, adcSpinnerOverSampling, saveSettings );
GEMItem menuItemShowMem( "Show Mem", showMem );
GEMItem menuItemShowLogs( "Show Log", showLogs );
GEMItem menuItemClearGraphs( "Clear Graph", clearGraphs );
GEMItem menuItemSaveGraphs( "Save Graph", saveGraphs );
GEMItem menuItemLoadGraphs( "Load Graph", loadGraphs );
/**************/
/* http stuff */
/**************/

static void handleGraph() {
    int channel = server.hasArg( "ch" ) ? server.arg( "ch" ).toInt() : 0;
    unsigned long start = millis();

    // rlog.println("in handleGraph");

    if( channel < 0 || channel > 9 ) {
        server.send( 400, "text/plain", "Channel must be 0-9" );
        return;
    }

    if( xSemaphoreTake( imageMutex[channel], pdMS_TO_TICKS( 1000 ) ) != pdTRUE ) {
        server.send( 503, "text/plain", "Graph imageMutex temporarily busy" );
        return;
    }

    if( pngSize[channel] <= 0 ) {
        rlog.println( "graph not ready" );
        server.send( 503, "text/plain", "Graph image temporarily non ready" );
        xSemaphoreGive( imageMutex[channel] );
        return;
    }
    // Keep the mutex until the shared output buffer has been sent.
    WiFiClient client = server.client();
    client.print( "HTTP/1.1 200 OK\r\n" );
    client.print( "Content-Type: image/png\r\n" );
    client.print( "Content-Length: " );
    client.print( pngSize[channel] );
    client.print( "\r\nCache-Control: no-store\r\n" );
    client.print( "Connection: close\r\n\r\n" );
    client.write( pngBuffer[channel], pngSize[channel] );
    client.stop();

    xSemaphoreGive( imageMutex[channel] );
}

static void createGraphImage( int channel ) {
    static int maxPngSize = 0;

    unsigned long start = millis();

    if( xSemaphoreTake( imageMutex[channel], pdMS_TO_TICKS( 1000 ) ) != pdTRUE ) {
        rlog.printf( "imageMutex timed out on channel %d\n", channel );
        return;
    }

    drawCanvas( channel );

    const uint16_t *pixels = canvasHTML.getBuffer();
    if( pixels == nullptr ) {
        rlog.println( "CanvasHTML buffer allocation failed" );
        xSemaphoreGive( imageMutex[channel] );
        return;
    }

    const int width = canvasHTML.width();
    const int height = canvasHTML.height();

    if( width <= 0 || height <= 0 ) {
        xSemaphoreGive( imageMutex[channel] );
        return;
    }

    // PNGenc expects 3 bytes per pixel: R, G, B.
    uint8_t *rgbLine = (uint8_t *)( malloc( static_cast<size_t>( width ) * 3 ) );

    if( rgbLine == nullptr ) {
        rlog.println( "Could not allocate PNG row buffer" );
        xSemaphoreGive( imageMutex[channel] );
        return;
    }

    int rc = pngEncoder.open( pngBuffer[channel], PNG_BUFFER_SIZE );
    if( rc != PNG_SUCCESS ) {
        free( rgbLine );
        rlog.println( "Could not open PNG encoder" );
        xSemaphoreGive( imageMutex[channel] );
        return;
    }

    rc = pngEncoder.encodeBegin( width, height, PNG_PIXEL_TRUECOLOR, 24, nullptr,
                                 6 ); // Compression level: 0–9

    if( rc == PNG_SUCCESS ) {
        for( int y = 0; y < height && rc == PNG_SUCCESS; ++y ) {
            for( int x = 0; x < width; ++x ) {
                const uint16_t p = pixels[y * width + x];

                const uint8_t r5 = ( p >> 11 ) & 0x1F;
                const uint8_t g6 = ( p >> 5 ) & 0x3F;
                const uint8_t b5 = p & 0x1F;

                rgbLine[x * 3 + 0] = ( r5 << 3 ) | ( r5 >> 2 );
                rgbLine[x * 3 + 1] = ( g6 << 2 ) | ( g6 >> 4 );
                rgbLine[x * 3 + 2] = ( b5 << 3 ) | ( b5 >> 2 );
            }

            rc = pngEncoder.addLine( rgbLine );

            if( ( y & 7 ) == 7 )
                taskYIELD();
        }
    }

    pngSize[channel] = pngEncoder.close();
    free( rgbLine );

    if( rc != PNG_SUCCESS || pngSize[channel] <= 0 || static_cast<size_t>( pngSize[channel] ) > PNG_BUFFER_SIZE ) {
        rlog.printf( "PNG encoding failed (rc=%d, size=%d)\n", rc, pngSize[channel] );
        xSemaphoreGive( imageMutex[channel] );
        return;
    }

    if( pngSize[channel] > maxPngSize ) {
        maxPngSize = pngSize[channel];
        // rlog.printf( "created PNG of maxSize %d\n", maxPngSize );
    }

    unsigned long end = millis();
    // rlog.printf("channel %d created PNG of %d x %d (%d bytes) in %lums\n",
    //               channel,width, height, pngSize[channel], end -
    // start);

    xSemaphoreGive( imageMutex[channel] );
}

static const char portalHtml[] PROGMEM = R"rawliteral(
<!doctype html>
<html>
<head>
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>Vortex Cooler</title>
  <style>
  :root {
      color-scheme: dark;
      font-family: system-ui, sans-serif;
    }
    body {
      max-width: 1200px;
      margin: 0 auto;
      padding: 16px;
      background: #10151c;
      color: #edf2f7;
    }
    h1 { margin-bottom: 4px; }
    
    .power-indicator {
      display: inline-block;
      margin: .25rem;
      padding: .5rem .8rem;
      border-radius: .4rem;
      color: white;
    }
    .power-indicator.on  { background: #1976d2; }
    .power-indicator.off { background: #d32f2f; }

    .settings {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(180px, 1fr));
      gap: .7rem;
      margin: 1rem 0;
    }
    label { display: block; }
    input, select, button { padding: .45rem; }
    button { margin: .2rem; }
    .group {
      display: grid;
      grid-template-columns: repeat(2, minmax(0, 1fr));
      gap: .7rem;
      margin: .7rem 0;
    }
    .card {     
      padding: 16px;
      background: #1b2530;
      border: 2px solid #344252;
      border-radius: 12px; } 

    .card img {  display: block;  width: 100%;  height: auto; margin: 0; }

    .card h3 { margin: .2rem 0 .5rem; }
    #singleGraph { max-width: 700px; margin: auto; }
    #status { min-height: 1.2em; text-align: center; }

    @media (max-width: 800px) {
      .group { grid-template-columns: 1fr; }
    }
  </style>
</head>
<body>
  <h1>Vortex Cooler</h1>

  <section class="settings">
    <label>Displayed channel
      <select id="curChannel"></select>
    </label>
    <label>Tower Set Point
      <input id="setPointT" type="number" step="any">
    </label>
    <label>Module Set Point
      <input id="setPointM" type="number" step="any">
    </label>
    <label>Water Mark
      <input id="waterMark" type="number" step="any">
    </label>
    <label><input id="autoZoom" type="checkbox"> Auto zoom</label>
    <label>Scale (when auto zoom is off)
      <input id="curScale" type="number" step="1">
    </label>
    <label><input id="enableGraph" type="checkbox"> Enable graph</label>
  </section>

  <h3>Power Status</h3>
  <div id="powerSettings"></div>

  <h3>Disable channels</h3>
  <div id="disabledChannels"></div>

  <div class="actions">
    <button id="save">Save settings</button>
    <button id="reload">Load saved settings</button>
  </div>
  <div id="status"></div>

  <section id="graphs">
    <div id="allGraphs">
      <div class="group">
        <div>
          <h2>Cold side</h2>
          <div id="coldGraphs"></div>
        </div>
        <div>
          <h2>Hot side</h2>
          <div id="hotGraphs"></div>
        </div>
      </div>
      <h2>Tower and tank</h2>
      <div class="group">
        <div id="towerGraph"></div>
        <div id="tankGraph"></div>
      </div>
    </div>
    <div id="singleGraph"></div>
  </section>

<script>
  const names = ['C1','C2','C3','C4','H1','H2','H3','H4','Tower','Tank'];
  const $ = id => document.getElementById(id);

  const channelSelect = $('curChannel');
  channelSelect.add(new Option('All channels', '-1'));
  names.forEach((name, ch) =>
    channelSelect.add(new Option(name, String(ch)))
  );

  for (let i = 0; i < 4; i++) {
    $('powerSettings').insertAdjacentHTML(
      'beforeend',
      `<div id="power${i}" class="power-indicator">Channel C${i + 1}: --</div>`
    );

    $('disabledChannels').insertAdjacentHTML(
      'beforeend',
      `<label><input type="checkbox" id="disable${i}"> Disable C${i + 1}</label>`
    );
  }

  function renderPowerSettings(values) {
    if (!Array.isArray(values)) return;

    values.forEach((value, i) => {
      const on = Boolean(value);
      const el = $('power' + i);
      el.classList.toggle('on', on);
      el.classList.toggle('off', !on);
      el.textContent = `Power C${i + 1}: ${on ? 'on' : 'off'}`;
    });
  }

  function makeCard(ch) {
    const card = document.createElement('div');
    card.className = 'card';
    card.dataset.channel = String(ch);
    card.innerHTML = `<h3>${names[ch]}</h3>
      <div id="value${ch}">--</div>
      <img id="graph${ch}" alt="${names[ch]} graph">`;
    return card;
  }

  [0,1,2,3].forEach(ch => $('coldGraphs').appendChild(makeCard(ch)));
  [4,5,6,7].forEach(ch => $('hotGraphs').appendChild(makeCard(ch)));
  $('towerGraph').appendChild(makeCard(8));
  $('tankGraph').appendChild(makeCard(9));

  function graphUrl(ch) {
    return '/graph?ch=' + ch + '&t=' + Date.now();
  }
function updateGraphView() {
  const ch = Number(channelSelect.value);
  const all = ch === -1;
  const graphEnabled = $('enableGraph').checked;

  $('allGraphs').style.display = all ? '' : 'none';
  $('singleGraph').style.display = all ? 'none' : '';

  // Keep the section visible so temperature values remain visible.
  $('graphs').style.display = '';

  if (all) {
    for (let i = 0; i < 10; i++) {
      const img = $('graph' + i);
      img.style.display = graphEnabled ? 'block' : 'none';

      if (graphEnabled) {
        img.src = graphUrl(i);
      } else {
        img.removeAttribute('src');
      }
    }
    return;
  }

  const single = $('singleGraph');
  let card = single.firstElementChild;

  // Create the selected channel's card even when graphs are disabled.
  if (!card || card.dataset.channel !== String(ch)) {
    card = makeCard(ch);
    single.replaceChildren(card);
  }

  const img = card.querySelector('img');
  img.style.display = graphEnabled ? 'block' : 'none';

  if (graphEnabled) {
    img.src = graphUrl(ch);
  } else {
    img.removeAttribute('src');
  }
}

  function readSettingsFromForm() {
    return {
      curChannel: Number(channelSelect.value),
      setPointT: Number($('setPointT').value),
      setPointM: Number($('setPointM').value),
      waterMark: Number($('waterMark').value),
      autoZoom: $('autoZoom').checked,
      curScale: Number($('curScale').value),
      enableGraph: $('enableGraph').checked,
      disableChan: [0,1,2,3].map(i => $('disable' + i).checked)
    };
  }

  function putSettingsInForm(s) {
    $('curChannel').value = String(s.curChannel ?? -1);
    $('setPointT').value = s.setPointT ?? -2.5;
    $('setPointM').value = s.setPointM ?? -5.0;
    $('waterMark').value = s.waterMark ?? 0.2;
    $('autoZoom').checked = s.autoZoom ?? true;
    $('curScale').value = s.curScale ?? 5;
    $('enableGraph').checked = s.enableGraph ?? true;

    (s.powerSetting || [true,true,true,true]).forEach((v, i) => {
      renderPowerSettings(s.powerSetting);
    });

    (s.disableChan || [false,false,false,false]).forEach((v, i) => {
      $('disable' + i).checked = Boolean(v);
    });

    updateGraphView();
  }

  async function loadSettings() {
    const r = await fetch('/api/config?t=' + Date.now(), {cache:'no-store'});
    if (!r.ok) throw new Error('Could not load settings');
    putSettingsInForm(await r.json());
    $('status').textContent = 'Settings loaded.';
  }

  async function saveSettings() {
    const r = await fetch('/api/config', {
      method: 'POST',
      headers: {'Content-Type':'application/json'},
      body: JSON.stringify(readSettingsFromForm())
    });
    if (!r.ok) throw new Error('Could not save settings');
    $('status').textContent = 'Settings saved.';
  }

  async function updateValues() {
    try {
      const r = await fetch('/values?t=' + Date.now(), {cache:'no-store'});
      if (!r.ok) return;

      const values = await r.json();

      values.forEach((value, ch) => {
        // Update both the all-graphs card and the single-graph card.
        document.querySelectorAll(`[id="value${ch}"]`).forEach(el => {
          el.textContent =
            Number.isFinite(value) ? `${value.toFixed(1)} \u2103` : '-- \u2103';
        });
      });
    } catch (_) {}
  }

  channelSelect.addEventListener('change', updateGraphView);
  $('enableGraph').addEventListener('change', updateGraphView);

  $('save').addEventListener('click', () =>
    saveSettings().catch(e => $('status').textContent = e.message)
  );

  $('reload').addEventListener('click', () =>
    loadSettings().catch(e => $('status').textContent = e.message)
  );

  loadSettings().catch(e => $('status').textContent = e.message);
  updateValues();
  setInterval(updateValues, 1000);
  function loadGraph(img, ch) {
  if (img.dataset.loading === '1') return;

  img.dataset.loading = '1';
  img.onload = img.onerror = () => {
    img.dataset.loading = '0';
  };
  img.src = graphUrl(ch);
}

function setGraph(img, ch, enabled) {
  img.style.display = enabled ? 'block' : 'none';

  if (!enabled) {
    img.removeAttribute('src');
    return;
  }

  // Don't restart an image that's already loaded or loading.
  if (!img.hasAttribute('src')) loadGraph(img, ch);
}

function updateGraphView() {
  const ch = Number(channelSelect.value);
  const all = ch === -1;
  const graphEnabled = $('enableGraph').checked;

  $('allGraphs').style.display = all ? '' : 'none';
  $('singleGraph').style.display = all ? 'none' : '';
  $('graphs').style.display = '';

  if (all) {
    for (let i = 0; i < 10; i++) {
      setGraph($('graph' + i), i, graphEnabled);
    }
    return;
  }

  const single = $('singleGraph');
  let card = single.firstElementChild;

  if (!card || card.dataset.channel !== String(ch)) {
    card = makeCard(ch);
    single.replaceChildren(card);
  }

  setGraph(card.querySelector('img'), ch, graphEnabled);
}

function refreshVisibleGraphs() {
  if (!$('enableGraph').checked) return;

  const ch = Number(channelSelect.value);

  if (ch === -1) {
    for (let i = 0; i < 10; i++) {
      const img = $('graph' + i);
      if (img.style.display !== 'none') loadGraph(img, i);
    }
  } else {
    const img = $('singleGraph').querySelector('img');
    if (img) loadGraph(img, ch);
  }
}

channelSelect.addEventListener('change', updateGraphView);
$('enableGraph').addEventListener('change', updateGraphView);

// Keep the existing calls to updateGraphView() on page load and after settings load.
// Remove: setInterval(updateGraphView, 2000);
setInterval(refreshVisibleGraphs, 8000);


  async function refreshPowerSettings() {
    try {
      const r = await fetch('/api/config?t=' + Date.now(), {cache: 'no-store'});
      if (r.ok) renderPowerSettings((await r.json()).powerSetting);
    } catch (_) {}
  }

  refreshPowerSettings();
  setInterval(refreshPowerSettings, 2000);
</script>
</body>
</html>
)rawliteral";

static void handlePortal() {
    rlog.println( "handlePortal" );
    server.send( 200, "text/html", portalHtml );
}

static uint32_t lastRetryMs = 0;
static uint32_t retryDelayMs = 5000;

void handleNotFound() { server.send( 404, "text/plain", "Not found" ); }

void setupWebServerRoutes() {
    loadSettings();

    server.onNotFound( handleNotFound );
    server.on( "/", HTTP_GET, handlePortal );
    server.on( "/graph", HTTP_GET, handleGraph );
    server.on( "/values", HTTP_GET, handleValues );
    server.on( "/api/config", HTTP_GET, handleGetConfig );
    server.on( "/api/config", HTTP_POST, handlePostConfig );
}

void serviceWiFiAndWebServer() {
    uint32_t now = millis();

    if( WiFi.status() == WL_CONNECTED ) {
        if( !httpServerStarted ) {
            server.begin();
            httpServerStarted = true;

            rlog.println( "Web interface: http://" );
            rlog.println( WiFi.localIP() );
        }

        server.handleClient();
    } else {
        if( httpServerStarted ) {
            server.stop();
            httpServerStarted = false;
            rlog.println( "Wi-Fi disconnected; web server stopped." );
        }

        if( now - lastWiFiAttemptMs >= WIFI_RETRY_MS ) {
            lastWiFiAttemptMs = now;
            rlog.println( "Retrying Wi-Fi connection..." );
            printStaMac();

            WiFi.disconnect();
            WiFi.begin( WIFI_SSID, WIFI_PASSWORD );
        }
    }
}

void printMem() {
    const size_t internalTotal = heap_caps_get_total_size( MALLOC_CAP_INTERNAL );
    const size_t internalFree = heap_caps_get_free_size( MALLOC_CAP_INTERNAL );
    const size_t psramTotal = heap_caps_get_total_size( MALLOC_CAP_SPIRAM );
    const size_t psramFree = heap_caps_get_free_size( MALLOC_CAP_SPIRAM );

    rlog.printf( "Internal used/total: %zu/%zu; largest free block: %zu\n", internalTotal - internalFree, internalTotal,
                 heap_caps_get_largest_free_block( MALLOC_CAP_INTERNAL ) );

    rlog.printf( "PSRAM used/total: %zu/%zu; largest free block: %zu\n", psramTotal - psramFree, psramTotal,
                 heap_caps_get_largest_free_block( MALLOC_CAP_SPIRAM ) );
}

void printStaMac() {
    uint8_t mac[6];

    esp_err_t err = esp_read_mac( mac, ESP_MAC_WIFI_STA );

    if( err == ESP_OK ) {
        rlog.printf( "STA MAC: %02X:%02X:%02X:%02X:%02X:%02X\n", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5] );
    } else {
        rlog.printf( "Failed to read STA MAC: 0x%X\n", err );
    }
}

#include <math.h>

static void handleValues() {
    // rlog.println("handleValues begin");
    String json;
    json.reserve( 128 );
    json += '[';

    for( int channel = 0; channel < 10; ++channel ) {
        if( channel > 0 )
            json += ',';

        float temperature = ntcTemperatureC( adcValues[channel] );
        if( isfinite( temperature ) ) {
            json += String( temperature, 1 );
        } else {
            json += "null";
        }
    }

    json += ']';

    // rlog.printf("json len %d\n",json.length());
    server.send( 200, "application/json", json );

    // rlog.println("handleValues end");
}

static void handleGetConfig() {
    StaticJsonDocument<512> doc;

    doc["setPointT"] = setPointT;
    doc["setPointM"] = setPointM;
    doc["waterMark"] = waterMark;
    doc["autoZoom"] = autoZoom;
    doc["curChannel"] = curChannel;
    doc["curScale"] = curScale;
    doc["enableGraph"] = enableGraph;

    JsonArray power = doc.createNestedArray( "powerSetting" );
    JsonArray disabled = doc.createNestedArray( "disableChan" );

    for( int i = 0; i < 4; i++ ) {
        power.add( powerSetting[i] );
        switch( i ) {
        case 0:
            disabled.add( disableChan1 );
            break;
        case 1:
            disabled.add( disableChan2 );
            break;
        case 2:
            disabled.add( disableChan3 );
            break;
        case 3:
            disabled.add( disableChan4 );
            break;
        }
    }

    char json[512];
    size_t len = serializeJson( doc, json, sizeof( json ) );

    if( len == 0 ) {
        server.send( 500, "text/plain", "Config JSON too large" );
        return;
    }
    server.send( 200, "application/json", json );

    // String json;
    // serializeJson(doc, json);
    // server.send(200, "application/json", json);
}

static void handlePostConfig() {
    StaticJsonDocument<512> doc;
    DeserializationError error = deserializeJson( doc, server.arg( "plain" ) );

    if( error ) {
        server.send( 400, "text/plain", "Invalid JSON" );
        return;
    }

    setPointT = doc["setPointT"] | setPointT;
    setPointM = doc["setPointM"] | setPointM;
    waterMark = doc["waterMark"] | waterMark;
    autoZoom = doc["autoZoom"] | autoZoom;
    curScale = doc["curScale"] | curScale;
    enableGraph = doc["enableGraph"] | enableGraph;

    int requestedChannel = doc["curChannel"] | curChannel;
    curChannel = ( requestedChannel >= -1 && requestedChannel < numChannels ) ? requestedChannel : -1;
    graphAll = ( curChannel == -1 );

    JsonArrayConst disabled = doc["disableChan"].as<JsonArrayConst>();

    for( int i = 0; i < 4; i++ ) {
        if( i < disabled.size() ) {
            bool value = disabled[i].as<bool>();
            switch( i ) {
            case 0:
                disableChan1 = value;
                break;
            case 1:
                disableChan2 = value;
                break;
            case 2:
                disableChan3 = value;
                break;
            case 3:
                disableChan4 = value;
                break;
            }
        }
    }

    saveSettings();
    server.send( 200, "application/json", "{\"ok\":true}" );
}

#define GRAPH_STORE_MAGIC UINT32_C( 0x52424731 ) /* "RBG1" */
#define GRAPH_STORE_VERSION UINT32_C( 1 )

static const char *GRAPH_FILE = "/graphs.bin";
static const char *GRAPH_TMP_FILE = "/graphs.tmp";
static const char *GRAPH_BAK_FILE = "/graphs.bak";

struct graph_store_header {
    uint32_t magic;
    uint32_t version;
    uint32_t graphCount;
};

struct graph_store_graph {
    int32_t maxScale;
    int32_t dataPoints;
    int32_t curScale;
    uint32_t counter;
};

struct graph_store_buffer {
    uint64_t size;
    uint64_t head;
    uint64_t count;
    int32_t sum;
    int16_t min;
    int16_t max;
    int32_t avg;
};

/*
 * Call once during setup, before calling storeGraphs() or restoreGraphs().
 * The partition label must match the "littlefs" label in your partition table.
 */
bool beginGraphStorage() {
    if( !LittleFS.begin( false, "/littlefs", 10, "littlefs" ) ) {
        rlog.println( "LittleFS mount failed" );
        return false;
    }

    return true;
}

static bool storeAddSize( size_t *total, size_t amount ) {
    if( amount > SIZE_MAX - *total ) {
        return false;
    }

    *total += amount;
    return true;
}

static bool storeBufferBytes( size_t bufferSize, size_t *bytes ) {
    if( bufferSize > SIZE_MAX / sizeof( int16_t ) ) {
        return false;
    }

    *bytes = bufferSize * sizeof( int16_t );
    return true;
}

static bool storeGraphIsUsable( const struct rbufGraph *graph ) {
    if( graph == NULL || graph->rb == NULL || graph->maxScale <= 0 || graph->dataPoints <= 0 ) {
        return false;
    }

    for( int i = 0; i < graph->maxScale; ++i ) {
        const struct rbuf *rb = graph->rb[i];

        if( rb == NULL || rb->data == NULL || rb->size == 0 || rb->head >= rb->size || rb->count > rb->size ) {
            return false;
        }
    }

    return true;
}

static bool writeExact( File &file, const void *data, size_t amount ) { return file.write( static_cast<const uint8_t *>( data ), amount ) == amount; }

static bool readExact( File &file, void *data, size_t amount ) { return file.read( static_cast<uint8_t *>( data ), amount ) == amount; }

/*
 * Write a complete temporary snapshot first, then rotate it into place.
 * The backup helps recover if power is lost during the rename sequence.
 */
static bool writeSnapshot( const uint8_t *blob, size_t blobSize ) {
    LittleFS.remove( GRAPH_TMP_FILE );

    File file = LittleFS.open( GRAPH_TMP_FILE, "w" );
    if( !file ) {
        rlog.println( "writeSnapshot: cannot open temporary file" );
        return false;
    }

    bool ok = writeExact( file, blob, blobSize );
    file.flush();
    file.close();

    if( !ok ) {
        rlog.println( "writeSnapshot: file write failed" );
        LittleFS.remove( GRAPH_TMP_FILE );
        return false;
    }

    File check = LittleFS.open( GRAPH_TMP_FILE, "r" );
    if( !check || check.size() != blobSize ) {
        rlog.println( "writeSnapshot: temporary file size mismatch" );
        if( check ) {
            check.close();
        }
        LittleFS.remove( GRAPH_TMP_FILE );
        return false;
    }
    check.close();

    LittleFS.remove( GRAPH_BAK_FILE );

    const bool hadCurrent = LittleFS.exists( GRAPH_FILE );
    if( hadCurrent && !LittleFS.rename( GRAPH_FILE, GRAPH_BAK_FILE ) ) {
        rlog.println( "writeSnapshot: could not rotate current file to backup" );
        return false;
    }

    if( !LittleFS.rename( GRAPH_TMP_FILE, GRAPH_FILE ) ) {
        rlog.println( "writeSnapshot: could not install new snapshot" );

        if( hadCurrent && LittleFS.exists( GRAPH_BAK_FILE ) ) {
            LittleFS.rename( GRAPH_BAK_FILE, GRAPH_FILE );
        }

        return false;
    }

    return true;
}

/*
 * Read the current snapshot, or a temporary/backup file left by an
 * interrupted save. The normal restore validation checks its contents.
 */
static bool readSnapshot( uint8_t **blob, size_t *blobSize ) {
    const char *paths[] = { GRAPH_FILE, GRAPH_BAK_FILE, GRAPH_TMP_FILE };

    for( const char *path : paths ) {
        if( !LittleFS.exists( path ) ) {
            continue;
        }

        File file = LittleFS.open( path, "r" );
        if( !file ) {
            continue;
        }

        const size_t size = file.size();
        if( size == 0 ) {
            file.close();
            continue;
        }

        uint8_t *data = static_cast<uint8_t *>( malloc( size ) );
        if( data == nullptr ) {
            file.close();
            rlog.println( "readSnapshot: malloc failed" );
            return false;
        }

        const bool ok = readExact( file, data, size );
        file.close();

        if( ok ) {
            *blob = data;
            *blobSize = size;
            return true;
        }

        free( data );
    }

    return false;
}

/*
 * Save one snapshot containing all graphs.
 * LittleFS must already have been mounted with beginGraphStorage().
 */
bool storeGraphs( struct rbufGraph *rbg[], int num ) {
    if( rbg == NULL || num <= 0 ) {
        rlog.println( "storeGraphs: rbg is null or num is invalid" );
        return false;
    }

    size_t total = sizeof( struct graph_store_header );

    /* Determine blob size and reject invalid graphs before allocating. */
    for( int i = 0; i < num; ++i ) {
        struct rbufGraph *graph = rbg[i];

        if( !storeGraphIsUsable( graph ) || !storeAddSize( &total, sizeof( struct graph_store_graph ) ) ) {
            rlog.println( "storeGraphs: graph not usable" );
            return false;
        }

        for( int j = 0; j < graph->maxScale; ++j ) {
            size_t dataBytes;

            if( !storeBufferBytes( graph->rb[j]->size, &dataBytes ) || !storeAddSize( &total, sizeof( struct graph_store_buffer ) ) ||
                !storeAddSize( &total, dataBytes ) ) {
                rlog.println( "storeGraphs: buffer size overflow" );
                return false;
            }
        }
    }

    uint8_t *blob = static_cast<uint8_t *>( calloc( 1, total ) );
    if( blob == nullptr ) {
        rlog.println( "storeGraphs: calloc failed" );
        return false;
    }

    size_t offset = 0;

    struct graph_store_header header = { GRAPH_STORE_MAGIC, GRAPH_STORE_VERSION, static_cast<uint32_t>( num ) };

    memcpy( blob + offset, &header, sizeof( header ) );
    offset += sizeof( header );

    bool ok = true;

    for( int i = 0; i < num && ok; ++i ) {
        struct rbufGraph *graph = rbg[i];

        if( !storeGraphIsUsable( graph ) || xSemaphoreTake( graph->cycleMutex, portMAX_DELAY ) != pdTRUE ) {
            ok = false;
            break;
        }

        struct graph_store_graph graphRecord = {};
        graphRecord.maxScale = graph->maxScale;
        graphRecord.dataPoints = graph->dataPoints;
        graphRecord.curScale = graph->curScale;
        graphRecord.counter = graph->counter;

        memcpy( blob + offset, &graphRecord, sizeof( graphRecord ) );
        offset += sizeof( graphRecord );

        for( int j = 0; j < graph->maxScale && ok; ++j ) {
            struct rbuf *rb = graph->rb[j];

            if( !rbufLock( rb ) ) {
                ok = false;
                break;
            }

            struct graph_store_buffer bufferRecord = {};
            bufferRecord.size = rb->size;
            bufferRecord.head = rb->head;
            bufferRecord.count = rb->count;
            bufferRecord.sum = rb->sum;
            bufferRecord.min = rb->min;
            bufferRecord.max = rb->max;
            bufferRecord.avg = rb->avg;

            size_t dataBytes;
            if( !storeBufferBytes( rb->size, &dataBytes ) ) {
                ok = false;
            } else {
                memcpy( blob + offset, &bufferRecord, sizeof( bufferRecord ) );
                offset += sizeof( bufferRecord );

                memcpy( blob + offset, rb->data, dataBytes );
                offset += dataBytes;
            }

            rbufUnlock( rb );
        }

        xSemaphoreGive( graph->cycleMutex );
    }

    if( !ok || offset != total ) {
        rlog.println( "storeGraphs: snapshot assembly failed" );
        free( blob );
        return false;
    }

    const bool saved = writeSnapshot( blob, total );
    free( blob );

    return saved;
}

/*
 * Bounds-checked reader for the in-memory snapshot blob.
 */
static bool storeRead( const uint8_t *blob, size_t blobSize, size_t *offset, void *destination, size_t amount ) {
    if( *offset > blobSize || amount > blobSize - *offset ) {
        return false;
    }

    memcpy( destination, blob + *offset, amount );
    *offset += amount;
    return true;
}

/*
 * Load the saved snapshot into already-allocated graphs.
 * Saved graph dimensions and buffer sizes must match the supplied graphs.
 * LittleFS must already have been mounted with beginGraphStorage().
 */
bool restoreGraphs( struct rbufGraph *rbg[], int num ) {
    if( rbg == NULL || num <= 0 ) {
        return false;
    }

    uint8_t *blob = nullptr;
    size_t blobSize = 0;

    if( !readSnapshot( &blob, &blobSize ) ) {
        rlog.println( "restoreGraphs: no readable snapshot file" );
        return false;
    }

    size_t offset = 0;
    struct graph_store_header header;

    bool ok = storeRead( blob, blobSize, &offset, &header, sizeof( header ) ) && header.magic == GRAPH_STORE_MAGIC && header.version == GRAPH_STORE_VERSION &&
              header.graphCount == static_cast<uint32_t>( num );

    /*
     * First pass: validate the entire blob and all dimensions before changing
     * any live graph.
     */
    for( int i = 0; i < num && ok; ++i ) {
        struct rbufGraph *graph = rbg[i];
        struct graph_store_graph graphRecord;

        if( !storeGraphIsUsable( graph ) || !storeRead( blob, blobSize, &offset, &graphRecord, sizeof( graphRecord ) ) ||
            graphRecord.maxScale != graph->maxScale || graphRecord.dataPoints != graph->dataPoints || graphRecord.curScale < 0 ||
            graphRecord.curScale >= graphRecord.maxScale ) {
            ok = false;
            break;
        }

        for( int j = 0; j < graph->maxScale && ok; ++j ) {
            struct graph_store_buffer bufferRecord;
            size_t dataBytes;

            if( !storeRead( blob, blobSize, &offset, &bufferRecord, sizeof( bufferRecord ) ) || bufferRecord.size != graph->rb[j]->size ||
                bufferRecord.head >= bufferRecord.size || bufferRecord.count > bufferRecord.size || !storeBufferBytes( graph->rb[j]->size, &dataBytes ) ||
                offset > blobSize || dataBytes > blobSize - offset ) {
                ok = false;
                break;
            }

            offset += dataBytes;
        }
    }

    if( !ok || offset != blobSize ) {
        rlog.println( "restoreGraphs: snapshot validation failed" );
        free( blob );
        return false;
    }

    /*
     * Second pass: apply the already-validated snapshot.
     */
    offset = sizeof( header );

    for( int i = 0; i < num && ok; ++i ) {
        struct rbufGraph *graph = rbg[i];

        if( xSemaphoreTake( graph->cycleMutex, portMAX_DELAY ) != pdTRUE ) {
            ok = false;
            break;
        }

        struct graph_store_graph graphRecord;

        if( !storeRead( blob, blobSize, &offset, &graphRecord, sizeof( graphRecord ) ) ) {
            xSemaphoreGive( graph->cycleMutex );
            ok = false;
            break;
        }

        graph->curScale = graphRecord.curScale;
        graph->counter = graphRecord.counter;

        for( int j = 0; j < graph->maxScale && ok; ++j ) {
            struct rbuf *rb = graph->rb[j];
            struct graph_store_buffer bufferRecord;
            size_t dataBytes;

            if( !rbufLock( rb ) ) {
                ok = false;
                break;
            }

            if( !storeRead( blob, blobSize, &offset, &bufferRecord, sizeof( bufferRecord ) ) || !storeBufferBytes( rb->size, &dataBytes ) ||
                offset > blobSize || dataBytes > blobSize - offset ) {
                rbufUnlock( rb );
                ok = false;
                break;
            }

            rb->head = static_cast<size_t>( bufferRecord.head );
            rb->count = static_cast<size_t>( bufferRecord.count );
            rb->sum = bufferRecord.sum;
            rb->min = bufferRecord.min;
            rb->max = bufferRecord.max;
            rb->avg = bufferRecord.avg;

            memcpy( rb->data, blob + offset, dataBytes );
            offset += dataBytes;

            rbufUnlock( rb );
        }

        xSemaphoreGive( graph->cycleMutex );
    }

    free( blob );

    if( !ok || offset != blobSize ) {
        rlog.println( "restoreGraphs: snapshot restore failed" );
        return false;
    }

    return true;
}

/**********/
/* Pop Up */
/**********/

static String popupText;
static bool popupActive = false;
static bool popupDirty = false;

static size_t popupFirstLine = 0;
static size_t popupHorizontalOffset = 0;

static const uint8_t POPUP_LINE_HEIGHT = 10;
static const uint8_t POPUP_TEXT_TOP = 12;
static const uint8_t POPUP_FOOTER_HEIGHT = 10;

static uint8_t popupVisibleLines() {
    const int available = u8g2.getDisplayHeight() - POPUP_TEXT_TOP - POPUP_FOOTER_HEIGHT - 2;

    if( available <= 0 ) {
        return 1;
    }

    const uint8_t rows = available / POPUP_LINE_HEIGHT;
    return rows ? rows : 1;
}

static size_t popupLineCount() {
    size_t count = 1;

    for( size_t i = 0; i < popupText.length(); i++ ) {
        if( popupText[i] == '\n' ) {
            count++;
        }
    }

    return count;
}

static String popupLineAt( size_t wantedLine ) {
    size_t start = 0;
    size_t currentLine = 0;

    for( size_t i = 0; i < popupText.length(); i++ ) {
        if( popupText[i] == '\n' ) {
            if( currentLine == wantedLine ) {
                return popupText.substring( start, i );
            }

            currentLine++;
            start = i + 1;
        }
    }

    if( currentLine == wantedLine ) {
        return popupText.substring( start );
    }

    return String( "" );
}

static size_t popupMaxHorizontalOffset() {
    size_t maxLineLength = 0;
    size_t currentLineLength = 0;

    for( size_t i = 0; i < popupText.length(); i++ ) {
        if( popupText[i] == '\n' ) {
            if( currentLineLength > maxLineLength ) {
                maxLineLength = currentLineLength;
            }
            currentLineLength = 0;
        } else {
            currentLineLength++;
        }
    }

    if( currentLineLength > maxLineLength ) {
        maxLineLength = currentLineLength;
    }

    // Approximate visible character count for the selected font.
    const size_t visibleColumns = ( u8g2.getDisplayWidth() > 8 ) ? ( u8g2.getDisplayWidth() - 8 ) / 6 : 1;

    return maxLineLength > visibleColumns ? maxLineLength - visibleColumns : 0;
}

static void closePopup() {
    popupActive = false;
    menu.drawMenu();
}
static void drawPopup() {
    const uint8_t visible = popupVisibleLines();
    const size_t total = popupLineCount();
    const size_t maxFirstLine = total > visible ? total - visible : 0;

    if( popupFirstLine > maxFirstLine ) {
        popupFirstLine = maxFirstLine;
    }

    // Clamp only for display; preserve popupHorizontalOffset so it can
    // be restored when a later popup has longer lines.
    const size_t maxHorizontal = popupMaxHorizontalOffset();
    const size_t displayHorizontalOffset = popupHorizontalOffset < maxHorizontal ? popupHorizontalOffset : maxHorizontal;

    u8g2.firstPage();
    do {
        u8g2.setFont( u8g2_font_6x10_tf );
        u8g2.drawFrame( 0, 0, u8g2.getDisplayWidth(), u8g2.getDisplayHeight() );

        for( uint8_t row = 0; row < visible; ++row ) {
            const size_t lineNumber = popupFirstLine + row;
            if( lineNumber >= total ) {
                break;
            }

            String line = popupLineAt( lineNumber );
            String shown;

            if( displayHorizontalOffset < line.length() ) {
                shown = line.substring( displayHorizontalOffset );
            }

            const int maxWidth = u8g2.getDisplayWidth() - 8;

            // Clip the displayed portion to the screen width.
            while( shown.length() > 0 && u8g2.getStrWidth( shown.c_str() ) > maxWidth ) {
                shown.remove( shown.length() - 1 );
            }

            const uint8_t y = POPUP_TEXT_TOP + row * POPUP_LINE_HEIGHT;
            u8g2.drawStr( 4, y, shown.c_str() );
        }

        u8g2.setFont( u8g2_font_5x7_tf );
        u8g2.drawStr( 4, u8g2.getDisplayHeight() - 2, "A: close  hold+B: side" );
    } while( u8g2.nextPage() );
}

void submitMenuKey( uint8_t key ) {
    if( popupActive ) {
        if( key == GEM_KEY_UP || key == GEM_KEY_DOWN ) {
            if( encoder.isButtonBHeld() ) {
                // Positive detents map to DOWN in pollInputs(), scrolling right.
                if( key == GEM_KEY_DOWN ) {
                    const size_t maxOffset = popupMaxHorizontalOffset();
                    if( popupHorizontalOffset < maxOffset ) {
                        popupHorizontalOffset++;
                        popupDirty = true;
                    }
                } else if( popupHorizontalOffset > 0 ) {
                    popupHorizontalOffset--;
                    popupDirty = true;
                }
            } else {
                // Normal encoder turns scroll through newline-separated lines.
                const size_t total = popupLineCount();
                const size_t visible = popupVisibleLines();
                const size_t maxFirstLine = total > visible ? total - visible : 0;

                if( key == GEM_KEY_DOWN && popupFirstLine < maxFirstLine ) {
                    popupFirstLine++;
                    popupDirty = true;
                } else if( key == GEM_KEY_UP && popupFirstLine > 0 ) {
                    popupFirstLine--;
                    popupDirty = true;
                }
            }
        }

        // GEM_KEY_RIGHT from button B is ignored while the popup is active.
        return;
    }

    if( menu.readyForKey() ) {
        menu.registerKeyPress( key );
    }
}

// starts at the the tail of the message
void popUpTail( const String &text, bool blocking ) {
    popupText = text;

    const size_t total = popupLineCount();
    const size_t visible = popupVisibleLines();
    popupFirstLine = total > visible ? total - visible : 0;

    // popupHorizontalOffset = 0;
    popupActive = true;
    popupDirty = false;

    drawPopup();

    if( blocking ) {
        while( popupActive ) {
            pollInputs();
            popUpHandle();
            delay( 1 );
        }
    }
}
// start at line 1
void popUp( const String &text, bool blocking ) {
    popupText = text;
    popupFirstLine = 0;
    popupHorizontalOffset = 0;
    popupActive = true;
    popupDirty = false;

    drawPopup();

    if( blocking ) {
        while( popupActive ) {
            pollInputs();
            popUpHandle();
            delay( 1 );
        }
    }
}

void popUpHandle() {
    if( !popupActive ) {
        return;
    }

    if( popupDirty ) {
        drawPopup();
        popupDirty = false;
    }
}

void pollInputs() {
    encoder.update();

    // Button A is GEM_KEY_OK and closes the popup.
    if( encoder.takeButtonAPressed() ) {
        if( popupActive ) {
            closePopup();
        } else {
            submitMenuKey( GEM_KEY_OK );
        }
    }

    // Button B is GEM_KEY_RIGHT outside the popup.
    // While the popup is open, holding B while turning scrolls sideways.
    if( encoder.takeButtonBPressed() && !popupActive ) {
        submitMenuKey( GEM_KEY_RIGHT );
    }

    const int detents = encoder.detents();

    // Most mechanical encoders produce four transitions per detent.
    if( detents >= 1 ) {
        submitMenuKey( GEM_KEY_DOWN );
        encoder.setDetents( detents - 1 );
    } else if( detents <= -1 ) {
        submitMenuKey( GEM_KEY_UP );
        encoder.setDetents( detents + 1 );
    }
}

/************************/
/* Control Mode Helpers */
/************************/

// must be reset to true if changing engines
// doesn't do much now that I've converted everything to software pwm
// leaveing it here because we might need it again in the future.

static bool needsSetup = true; // if true the logicEngine will re/set up anything it needs (pin mode, ledc, etc)

// set to true to auto-tune on startup
bool tuning = false;

uint32_t compensatedPwmOnTimeMs( uint32_t duty, uint32_t pwmPeriodMs ) {
    if( pwmPeriodMs == 0 || duty == 0 )
        return 0;

    // At full duty there is no off edge to compensate.
    if( duty >= maxDuty )
        return pwmPeriodMs;

    const uint32_t requestedOnTimeMs = pwmPeriodMs * duty / maxDuty;

    // Can't produce a positive pulse this short after compensation.
    if( requestedOnTimeMs <= switchOffDelayMs )
        return 0;

    return requestedOnTimeMs - switchOffDelayMs;
}

int softwarePwm( uint32_t duty, uint32_t pwmPeriodMs, uint32_t offsetMs ) {
    if( pwmPeriodMs == 0 || duty <= 0 )
        return 0;

    if( duty >= maxDuty )
        return 1;

    const uint32_t phaseMs = ( millis() % pwmPeriodMs + offsetMs % pwmPeriodMs ) % pwmPeriodMs;

    const uint32_t onTimeMs = compensatedPwmOnTimeMs( duty, pwmPeriodMs );

    return phaseMs < onTimeMs;
}

uint32_t msUntilNextPwmEdge( uint32_t duty ) {
    const uint32_t onTimeMs = compensatedPwmOnTimeMs( duty, periodMs );

    // No PWM edges when fully off or fully on.
    if( onTimeMs == 0 || onTimeMs >= periodMs )
        return UINT32_MAX;

    const uint32_t basePhase = millis() % periodMs;
    uint32_t earliestEdgeMs = UINT32_MAX;

    for( int i = 0; i < numSwitches; i++ ) {
        const uint32_t offsetMs = ( periodMs / numSwitches ) * i;
        const uint32_t phaseMs = ( basePhase + offsetMs ) % periodMs;

        const uint32_t untilEdgeMs = ( phaseMs < onTimeMs ) ? ( onTimeMs - phaseMs ) : ( periodMs - phaseMs );

        if( untilEdgeMs < earliestEdgeMs )
            earliestEdgeMs = untilEdgeMs;
    }

    return earliestEdgeMs;
}

// /////////////////////////////
// // This can be used to stagger the on/off cycle.
// // If you have x switches, set offsetMs = periodMs / x.
// // int softwarePwm( int duty, uint32_t periodMs, uint32_t offsetMs ) {
// // if( periodMs == 0 || duty <= 0 )
// // return 0;
// // if( duty >= maxDuty )
// // return 1;
// //
// // uint32_t phaseMs = ( millis() % periodMs + offsetMs % periodMs ) % periodMs;
// // uint32_t onTimeMs = periodMs * duty / maxDuty;
// //
// // return phaseMs < onTimeMs;
// // }

// Same thing, but period is in seconds and it doesn't stagger.
int softwarePwm( uint32_t duty, uint32_t periodSeconds ) { return softwarePwm( duty, periodSeconds * 1000, 0 ); }

bool settingsChanged() {
    static float _kP, _kI, _kD, _kBias, _waterMark;
    int changed = false;

    if( kP != _kP )
        changed = true;
    if( kI != _kI )
        changed = true;
    if( kD != _kD )
        changed = true;
    if( kBias != _kBias )
        changed = true;
    if( waterMark != _waterMark )
        changed = true;

    _kP = kP;
    _kI = kI;
    _kD = kD;
    _kBias = kBias;
    _waterMark = waterMark;

    return ( changed );
}
/***********************/
/* Some Engine Helpers */
/***********************/
const bool TURNOFF = false;
const bool TURNON = true;

const int dFalling = -1;
const int dRising = 1;
const int dHolding = 0;

#define DIRSTR( curDir ) ( ( curDir >= 1 ) ? "RISING" : ( curDir <= -1 ) ? "FALLING" : "HOLDING" )

// Returns direction/magnitude relative to the average of the ring buffer.
// Positive = current reading is above average (rising)
// Negative = current reading is below average (falling)
// Near zero = current reading is near the average

const int dTLen = 30;
float dTrackerData[dTLen] = {};

double dTracker( float val ) {
    static int index = 0;
    static int count = 0;

    dTrackerData[index] = val;
    index = ( index + 1 ) % dTLen;

    if( count < dTLen ) {
        count++;
    }

    // One value cannot be compared to itself meaningfully.
    if( count < 2 ) {
        return 0.0;
    }

    double sum = 0.0;

    // Before full, valid values begin at zero. Once full, index is oldest.

    const int oldest = ( count == dTLen ) ? index : 0;

    /*
    // we minus 1 because we don't want the current value to effect the averge
    for( int i = 0; i < count -1; i++ ) {
        sum += dTrackerData[( oldest + i ) % dTLen];
    }

    const double average = sum / (count-1);
    */

    double average = dTrackerData[oldest % dTLen];
    double result = (double)val - average;

    // if (fabs(result) <= 0.01) {
    //     result = 0.0;
    // }

    return result;
}

// typedef float ( *logicEngine )( float curTemp, float oldTemp, float error, double deltaT );

/*
All of this is code that I was puting into every engine.  Now the engines are
more or less tiny and the timing and logging are all uniform.
*/

void runEngine( logicEngine engine, char *engineName ) {
    unsigned long now = millis();
    static unsigned long last = 0;
    float curTemp;
    static float oldTemp, oldDutyPercent;

    // get temp first, setup will need it;

    curTemp = ntcTemperatureC( adcValues[8] );
    
    // rounding
	//    curTemp = roundf( curTemp * 100 ) / 100.0;

    if( needsSetup ) {
        rlog.printf( "%s Setup\n", engineName );

        oldTemp = curTemp;
        oldDutyPercent = curDutyPercent;
        last = 0;

        notifySwitchTask();
    }

    /* main tower temp checks */
    float error = curTemp - setPointT;

    // value determines direction of temperature
    double deltaT = dTracker( curTemp );

    /* Call the actual engine and update the global curDutyPercent */
    float duty = engine( curTemp, oldTemp, error, deltaT );
    curDutyPercent = constrain( duty, 0, 100 );

    // I'm not really sure this matters, The switchTask wakes up on it's own pretty often
    // if( curDutyPercent != oldDutyPercent )
    //    notifySwitchTask();

    char settingsStr[80];
    snprintf( settingsStr, sizeof( settingsStr ), "(kBias:%.1f kP:%.1f kI:%.4f kD:%.1f WaterMark: %.2f)", kBias, kP, kI, kD, waterMark );

    char tempStr[20];
    snprintf( tempStr, sizeof( tempStr ), "%6.3fC/%5.2fC", curTemp, setPointT );

    char dutyStr[60];
    snprintf( dutyStr, sizeof( dutyStr ), "duty: %6.2f%% (%6.2f%%) error: %f dT: %f", curDutyPercent, duty, error, deltaT );

    rlog.printf( "%s %s %s %s %s\n", tStr( now ), engineName, tempStr, dutyStr, (settingsChanged()) ? settingsStr:"" );

    oldTemp = curTemp;
    oldDutyPercent = curDutyPercent;

    // store time for next cycle, must be at bottom
    last = now;
}

/**************/
/* customLoop */
/**************/

float kDelay            = 30.0f;  // Sensor delay, seconds
float tempFilterAlpha   = 0.25f;  // Temp low-pass (~4 s tau at 1 s samples)
float rateFilterAlpha   = 0.05f;  // Rate low-pass
float maxSlewPctPerSec  = 3.0f;   // Output rate limit, %/s (0 = disabled)

/*
 * Returns cooling power 0.0 .. 100.0 percent.
 * Positive error = too warm = more cooling.
 * kBias is applied here (not in runEngine) so anti-windup sees the real output.
 * oldTemp, e, deltaT are unused (kept for logicEngine signature compatibility).
 */
float customEngine( float curTemp, float oldTemp, float e, double deltaT )
{
    static float iTerm        = 0.0f;   // integral contribution, in % output
    static float tFilt        = 0.0f;   // filtered temperature
    static float filteredRate = 0.0f;   // °C/s
    static float lastOutput   = 0.0f;
    static unsigned long previous_ms = 0;

    #define HIST_SIZE   16
    #define RATE_WINDOW 10              // samples (~10 s); must be < HIST_SIZE
    static float history[HIST_SIZE];
    static int   histIdx = 0, histCount = 0;

    unsigned long now_ms = millis();

    /* ---------- setup / reset ---------- */
    if( needsSetup ) {
        previous_ms  = now_ms;
        iTerm        = 0.0f;
        tFilt        = curTemp;
        filteredRate = 0.0f;
        histIdx      = 0;
        histCount    = 0;
        lastOutput   = 0.0f;
        needsSetup   = false;
        return 0.0f;
    }

    /* ---------- timing ---------- */
    unsigned long elapsed_ms = now_ms - previous_ms;
    if( elapsed_ms == 0 )
        return lastOutput;
    previous_ms = now_ms;
    float dt = elapsed_ms / 1000.0f;

    /* ---------- filtering ---------- */
    tFilt += tempFilterAlpha * ( curTemp - tFilt );

    history[histIdx] = tFilt;
    histIdx = ( histIdx + 1 ) % HIST_SIZE;
    if( histCount < HIST_SIZE ) histCount++;

    float rawRate = 0.0f;
    if( histCount > RATE_WINDOW ) {
        int oldIdx = ( histIdx - 1 - RATE_WINDOW + HIST_SIZE ) % HIST_SIZE;
        rawRate = ( tFilt - history[oldIdx] ) / ( RATE_WINDOW * dt );
    }
    filteredRate += rateFilterAlpha * ( rawRate - filteredRate );

    /* ---------- prediction & error ---------- */
    float predicted = tFilt + filteredRate * kDelay;
    float error     = predicted - setPointT;

    /* ---------- PID terms ---------- */
    float pTerm = kP * error;
    float dTerm = kD * filteredRate;              // D on measurement
    float iCand = constrain( iTerm + kI * error * dt, 0.0f, 100.0f );

    float out = kBias + pTerm + iCand + dTerm;

    /* ---------- clamp & slew limit ---------- */
    float limited = constrain( out, 0.0f, 100.0f );
    if( maxSlewPctPerSec > 0.0f ) {
        float maxStep = maxSlewPctPerSec * dt;
        limited = constrain( limited, lastOutput - maxStep, lastOutput + maxStep );
    }

    /* ---------- anti-windup (conditional integration) ---------- */
    bool limitedHigh = out > limited;
    bool limitedLow  = out < limited;
    if( ( !limitedHigh && !limitedLow ) ||
        ( limitedHigh && error < 0.0f ) ||
        ( limitedLow  && error > 0.0f ) ) {
        iTerm = iCand;
    }

    rlog.printf( "T:%.3f Tf:%.3f rate:%.5f pred:%.3f err:%.4f "
                 "P:%.1f I:%.1f D:%.1f B:%.1f out:%.1f lim:%.1f ",
                 curTemp, tFilt, filteredRate, predicted, error,
                 pTerm, iTerm, dTerm, kBias, out, limited );

    lastOutput = limited;
    return limited;
}



float directionEngine( float curTemp, float oldTemp, float error, double deltaT ) {
    float duty;
    static int curDir;
    static int lastDir;
    static unsigned long dirLastChanged;
    unsigned long now = millis();
    float deadBand = 0.002;

    if( needsSetup ) {
        Serial.printf( "customEngine setup...\n" );

        lastDir = curDir = dHolding;

        needsSetup = false;
    }

    // calc the direction that the temperature is moving
    // have it latch to a direction
    // deltaT can't be used to determine the direction on it's own
    // noise on the ADC can cause it it flip -1/1

    deltaT = curTemp - oldTemp;

    if( deltaT < -deadBand ) // Falling
        curDir--;

    if( deltaT > deadBand ) // Rising
        curDir++;

    // A recent flip is easy to unflip, but a long term state requires several
    // attempted flips before it flips

    // this limits the direction windup
    curDir = constrain( curDir, -15, 5 );

    // if direction has changed store the time
    if( ( curDir > 0 ) != ( lastDir > 0 ) ) {
        // new direction
        Serial.print( "NEW - " );
        lastDir = curDir;
        dirLastChanged = now;
    }

    // insert control logic here
    duty = error * kP; // just an example

    Serial.printf( "rDuty: %f Dir: %d (%s) (%lu secs) ", duty, curDir, DIRSTR( curDir ), ( now - dirLastChanged ) / 1000 );
    return ( duty );
}
/************************/
/* Binary Search Engine */
/************************/
/*
    Binary-search cooling controller for passive heating / active cooling.

    Starts at 100% cooling until the setpoint is reached. It then tests the
    midpoint of the current duty range for 30 seconds:
      deltaT > 0: temperature rising, duty is too low.
      deltaT < 0: temperature falling, duty is too high.
      deltaT == 0: duty maintains the setpoint.
*/
float binaryEngine( float curTemp, float oldTemp, float error, double deltaT ) {
    constexpr float tempDeadband = 0.01f;
    constexpr float testDeltaDeadband = 0.01f;
    constexpr unsigned long observeMs = 30000UL;
    constexpr float minSearchRange = 0.25f;

    enum State { INITIAL_COOL, TEST_DUTY, RECOVER_WARM, RECOVER_COLD, HOLD };

    static State state = INITIAL_COOL;
    static float lowDuty = 0.0f;
    static float highDuty = 100.0f;
    static float testDuty = 50.0f;
    static float testStartTemp = 0.0f;
    static unsigned long testStart = 0;

    if( needsSetup ) {
        state = INITIAL_COOL;
        lowDuty = 0.0f;
        highDuty = 100.0f;
        testDuty = 50.0f;
        testStartTemp = curTemp;
        testStart = 0;

        needsSetup = false;

        Serial.printf( "SEARCH reset: low=%.2f high=%.2f\n", lowDuty, highDuty );
    }

    switch( state ) {
    case INITIAL_COOL:
        // Start at 100% cooling until setpoint is reached.
        if( error > tempDeadband ) {
            return 100.0f;
        }

        // Setpoint reached: first trial is 50%.
        testDuty = ( lowDuty + highDuty ) * 0.5f;
        testStartTemp = curTemp;
        testStart = millis();
        state = TEST_DUTY;

        Serial.printf( "TEST start: %.2f%% range %.2f - %.2f temp %.4f\n", testDuty, lowDuty, highDuty, testStartTemp );

        return testDuty;

    case TEST_DUTY:
        // Hold this exact duty for the full test duration.
        if( millis() - testStart < observeMs ) {
            return testDuty;
        }

        {
            float testTempChange = curTemp - testStartTemp;

            if( testTempChange > testDeltaDeadband ) {
                // Temperature rose: insufficient cooling.
                lowDuty = testDuty;

                Serial.printf( "TEST WARM: %.2f%% dTemp=%+.4f range %.2f - %.2f\n", testDuty, testTempChange, lowDuty, highDuty );
            } else if( testTempChange < -testDeltaDeadband ) {
                // Temperature fell: excessive cooling.
                highDuty = testDuty;

                Serial.printf( "TEST COLD: %.2f%% dTemp=%+.4f range %.2f - %.2f\n", testDuty, testTempChange, lowDuty, highDuty );
            } else {
                // No meaningful net temperature change during the trial.
                state = HOLD;

                Serial.printf( "TEST STABLE: %.2f%% dTemp=%+.4f\n", testDuty, testTempChange );

                return testDuty;
            }

            // Search range is sufficiently narrow: retain its midpoint.
            if( ( highDuty - lowDuty ) <= minSearchRange ) {
                testDuty = ( lowDuty + highDuty ) * 0.5f;
                state = HOLD;

                Serial.printf( "SEARCH COMPLETE: %.2f%% final range %.2f - %.2f\n", testDuty, lowDuty, highDuty );

                return testDuty;
            }

            // Return to setpoint before attempting the next midpoint.
            if( testTempChange > 0.0f ) {
                state = RECOVER_WARM;
                return 100.0f;
            } else {
                state = RECOVER_COLD;
                return 0.0f;
            }
        }

    case RECOVER_WARM:
        // Previous trial was too low; cool down to setpoint.
        if( error > tempDeadband ) {
            return 100.0f;
        }

        // At setpoint from above: test the higher midpoint.
        testDuty = ( lowDuty + highDuty ) * 0.5f;
        testStartTemp = curTemp;
        testStart = millis();
        state = TEST_DUTY;

        Serial.printf( "NEXT test: %.2f%% range %.2f - %.2f\n", testDuty, lowDuty, highDuty );

        return testDuty;

    case RECOVER_COLD:
        // Previous trial was too high; let passive heating recover.
        if( error < -tempDeadband ) {
            return 0.0f;
        }

        // At setpoint from below: test the lower midpoint.
        testDuty = ( lowDuty + highDuty ) * 0.5f;
        testStartTemp = curTemp;
        testStart = millis();
        state = TEST_DUTY;

        Serial.printf( "NEXT test: %.2f%% range %.2f - %.2f\n", testDuty, lowDuty, highDuty );

        return testDuty;

    case HOLD:

        // A sustained warm drift means the held duty is now too low.
        if( error > tempDeadband ) {
            lowDuty = testDuty;
            highDuty = 100.0f;

            state = RECOVER_WARM;

            Serial.printf( "HOLD WARM: %.2f%% is too low; new range %.2f - %.2f\n", testDuty, lowDuty, highDuty );

            return 100.0f;
        }

        // A sustained cold drift means the held duty is now too high.
        if( error < -tempDeadband ) {
            lowDuty = 0.0f;
            highDuty = testDuty;

            state = RECOVER_COLD;

            Serial.printf( "HOLD COLD: %.2f%% is too high; new range %.2f - %.2f\n", testDuty, lowDuty, highDuty );

            return 0.0f;
        }

        return testDuty;

    default:
        // Binary search has found its selected duty.
        return testDuty;
    }
}

/* this is the simplest possible engine.  It just uses the duty from the GEM menu GUI */

float staticEngine( float curTemp, float oldTemp, float error, double deltaT ) {
    // every engine must do this
    if( needsSetup ) {
        needsSetup = false;
    }

    // just use the GEM menu setting
    return ( curDutyPercent );
}

/************/
/* PWM TEST */
/************/

/*
A dummy logic engine that just tests the mosfet switches.  Run this and
watch the power usage to see if your switches are working at the specified
switching speed (PWM frequency).

It will slowly, over 100 seconds, ramp up the power.  If you see the power
go from nothing to full, or stay at nothing or full, your switches are too
slow.

You should see the power ramp up, fall to zero, and ramp back up, etc...
*/

float pwmTestEngine( float curTemp, float oldTemp, float error, double deltaT ) {
    float duty;
    unsigned long now = millis();
    static unsigned long last = 0;
    static float percent = 0.0;

    // every engine must do this
    if( needsSetup ) {
        needsSetup = false;
    }

    if( now - last > 1000 ) {
        percent++;

        if( percent > 100.0 )
            percent = 0.0;

        duty = percent;
        last = now;
    }

    return ( duty );
}

/*******/
/* PID */
/*******/

float autoTuneStep( float temp, float target, float &outKp, float &outKi, float &outKd, bool &isTuning ) {
    enum { WAIT_FOR_WARM, COOLING, WARMING };
    static int phase = WAIT_FOR_WARM;

    static uint32_t cycleStartMs = 0;
    static float cycleMin = 0.0f;
    static float cycleMax = 0.0f;
    static float periodSum = 0.0f;
    static float amplitudeSum = 0.0f;
    static int validCycles = 0;

    const int tuneCycles = 4;

    const float band = 0.3f;
    const float upper = target + band;
    const float lower = target - band;
    const uint32_t now = millis();

    // Keep commanded output within the stated temperature safety range.
    if( temp <= -100.0f )
        return 0.0f;
    if( temp >= 40.0f )
        return 100.0f;

    if( phase == WAIT_FOR_WARM ) {
        if( temp >= upper ) {
            phase = COOLING;
            cycleStartMs = now;
            cycleMin = temp;
            cycleMax = temp;
            return 100.0f;
        }
        return 0.0f; // Let it warm passively.
    }

    if( temp < cycleMin )
        cycleMin = temp;
    if( temp > cycleMax )
        cycleMax = temp;

    if( phase == COOLING && temp <= lower ) {
        phase = WARMING;
        return 0.0f; // Stop cooling; let it warm passively.
    }

    if( phase == WARMING && temp >= upper ) {
        const float periodSec = ( now - cycleStartMs ) / 1000.0f;
        const float amplitude = ( cycleMax - cycleMin ) * 0.5f;

        if( periodSec > 1.0f && amplitude > 0.05f ) {
            periodSum += periodSec;
            amplitudeSum += amplitude;
            validCycles++;

            rlog.printf( "ValidCycles: %d\n", (int)validCycles );
        }

        if( validCycles >= tuneCycles ) {
            const float avgPeriod = periodSum / validCycles;
            const float avgAmplitude = amplitudeSum / validCycles;

            // Relay output switches between 0% and 100%, so its amplitude is
            // 50%.
            const float ku = ( (float)tuneCycles * 50.0f ) / ( 3.14159265f * avgAmplitude );

            // Conservative, half-strength Ziegler–Nichols PID gains.
            outKp = 0.30f * ku;
            outKi = 0.60f * ku / avgPeriod;
            outKd = 0.0375f * ku * avgPeriod;

            isTuning = false;
            return 0.0f;
        }

        // Start measuring the next cycle.
        cycleStartMs = now;
        cycleMin = temp;
        cycleMax = temp;
        phase = COOLING;
        return 100.0f;
    }

    return ( phase == COOLING ) ? 100.0f : 0.0f;
}

float temperature_pid( float curTemp, float targetTemp, float kp, float ki, float kd ) {
    static float integral = 0.0f;
    static float previousTemp = 0.0f;
    static uint32_t previousMs = 0;
    static bool initialized = false;
    const uint32_t now = millis();
    static float output;

    if( !initialized ) {
        previousTemp = curTemp;
        previousMs = now;
        initialized = true;
        return 0.0f;
    }

    float dt = ( now - previousMs ) / 1000.0f;
    if( dt <= 0.0f )
        return 0.0f;

    const float error = curTemp - targetTemp; // Too warm => more cooling.
    const float derivative = ( curTemp - previousTemp ) / dt;

    previousTemp = curTemp;
    previousMs = now;

    const float candidateIntegral = integral + error * dt;
    const float candidateOutput = kBias + kp * error + ki * candidateIntegral + kd * derivative;

    // Anti-windup: don't integrate farther into output saturation.
    if( ( candidateOutput >= 0.0f && candidateOutput <= 100.0f ) || ( candidateOutput > 100.0f && error < 0.0f ) ||
        ( candidateOutput < 0.0f && error > 0.0f ) ) {
        integral = candidateIntegral;
    }

    output = kBias + kp * error + ki * integral + kd * derivative;

    constrain( output, 0, 100 );

    return output;
}

float pidEngine( float curTemp, float oldTemp, float error, double deltaT ) {
    float duty;

    // every engine must do this
    if( needsSetup ) {
        needsSetup = false;
    }

    if( tuning ) {
        duty = autoTuneStep( curTemp, setPointT, kP, kI, kD, tuning );
    } else {
        duty = temperature_pid( curTemp, setPointT, kP, kI, kD );
    }

    return ( duty );
}

/************/
/* BangBang */
/************/

float bangBangEngine( float curTemp, float oldTemp, float error, double deltaT ) {
    float duty;
    static bool state = TURNOFF;

    // every engine must do this
    if( needsSetup ) {
        needsSetup = false;
    }

    if( error > 0.0 )
        state = TURNON;

    if( error < -waterMark )
        state = TURNOFF;

    // Preserve the tower's hysteresis state, including in the deadband.
    // FIXME: testing setting a min duty
    duty = state ? 100.0f : 70.0f;

    return ( duty );
}

// main logic handler called from loop()

void handleControl() {
    if( curEngine != oldEngine ) {
        // We just changed engines, so reset the engine state.
        needsSetup = true;
        oldEngine = curEngine;
    }

    // we pause the software pmw so that a control engine can't turn on power before safetyCheck turns it off

    if( xSemaphoreTake( switchMutex, portMAX_DELAY ) ) {
        switch( curEngine ) {
        case 0:
            runEngine( customEngine, "customEngine" );
            break; // my custom-made algorithm
        case 1:
            runEngine( bangBangEngine, "bangBangEngine" );
            break; // simple on if temp high, off if temp low
        case 2:
            runEngine( pidEngine, "pidEngine" );
            break; // full-blown PID controller
        case 3:
            runEngine( pwmTestEngine, "pwmTestEngine" );
            break; // a dummy test controller
        case 4:
            runEngine( staticEngine, "staticEngine" );
            break; // set a static pwm duty and hold it forever - used for testing
        default:
            rlog.printf( "invalid engine: %d\n", curEngine );
            curDutyPercent = 0;
            break;
        }

        // Process safety checks on all engines.
        safetyCheck();

        xSemaphoreGive( switchMutex );
    }
}

// unused now - won't go slow enough.  hardwarePWM can't go below 4Hz
// returns the maxDuty value

int setupHardwarePWM( int pin, int freq ) {
    uint8_t pwmResolutionBits = 0;

    if( pin < 0 || freq <= 0 ) {
        return 0; // Failure
    }

    for( int bits = SOC_LEDC_TIMER_BIT_WIDTH; bits >= 1; --bits ) {

        if( ledcAttach( pin, (uint32_t)freq, (uint8_t)bits ) ) {
            // store the resolution bits
            pwmResolutionBits = (uint8_t)bits;

            // there is a bug / design tradeoff with PWM at 14 bits
            // when at 14bits you can not set a duty to the normal 2^14-1
            // it overflows and becomes a duty of 0
            // the fix is just use 2^14-2 as the max duty when at 14 bit

            return ( 1UL << bits ) - ( ( bits == 14 ) ? 2UL : 1UL );
        }
    }

    return 0; // No supported resolution could be attached
}

/*****************/
/* Safety Checks */
/*****************/

void safetyCheck() {
    const float maxTemp = 40.0;
    const float minTemp = setPointM; // configured in the gem menu

    static unsigned long disableTimeout[4];
    static unsigned long lastLog[numChannels];

    unsigned long now = millis();
    const unsigned long timeoutLength = 60 * 1000; // 60 seconds defrost/cooloff period

    for( int i = 0; i < numChannels; i++ ) {
        const float temp = ntcTemperatureC( adcValues[i] );

        // if too hot or too cold (frozen water block) turn off that channel or all if it's a CT or HT manifold
        if( !std::isfinite( temp ) || temp >= maxTemp || temp <= minTemp ) {
            if( !lastLog[i] || now - lastLog[i] > 30000 ) {
            	static char buf[200];
                snprintf( buf,sizeof(buf),"sensor %d (%s) fault/overheating/frozen water block: %5.2f\n", i, channelName( i ), temp );
                rlog.println(buf);
                popUp(buf,false);  // can't be blocking or channel will not be turned off
                
                lastLog[i] = now;
            }

            if( i < 4 ) {
                disableChannel[i] = true;
                disableTimeout[i] = now;
            } else if( i < 8 ) {
                disableChannel[i - 4] = true;
                disableTimeout[i - 4] = now;
            } else {
                disableChannel[0] = disableChannel[1] = disableChannel[2] = disableChannel[3] = true;
                disableTimeout[0] = disableTimeout[1] = disableTimeout[2] = disableTimeout[3] = now;
            }
        } // end error check
    }

    for( int i = 0; i < 4; i++ ) {
        // if the disable is old turn it off
        if( disableChannel[i] && now - disableTimeout[i] > timeoutLength ) {
            disableChannel[i] = false;
            disableTimeout[i] = 0;
        }
    }
}

// all the mutex's except the internal rbufGraphs.

void setupMutex() {
    switchMutex = xSemaphoreCreateMutex();
    if( switchMutex == nullptr ) {
        rlog.println( "Failed to create switch mutex" );
        abort();
    }

    displayMutex = xSemaphoreCreateMutex();
    if( displayMutex == nullptr ) {
        rlog.println( "Failed to create display mutex" );
        abort();
    }

    for( int i = 0; i < numChannels; i++ ) {
        imageMutex[i] = xSemaphoreCreateMutex();
        if( imageMutex[i] == nullptr ) {
            rlog.printf( "Failed to create imageMutex[%d]\n", i );
            abort();
        }
    }

    powerMutex = xSemaphoreCreateMutex();
    if( powerMutex == nullptr ) {
        rlog.println( "Failed to create power mutex" );
        abort();
    }
}
void setup() {
    int i, rc;

    Serial.begin( 115200 );

    setupMutex();

    rlog.begin( 100 );
    rlog.println( "Starting up..." );

    // I2C for SH1106.
    Wire.begin( I2C_SDA, I2C_SCL );

    encoder.begin( ENCODER_PIN_A, ENCODER_PIN_B, ENCODER_BUTTON, CONFIRM_BUTTON ); // can add three more buttons if needed


    // Initialize SH1106.
    u8g2.begin();
    u8g2.setContrast( 255 );

    // Initialize ST7789.
    //
    // ESP32_ST7789_Fast/MaskedTFT configures SPI using the pins supplied
    // to its constructor.

    tft.init();
    rlog.println( "init() returned" );

    // testing
    if( 0 ) {
        tft.fillScreen( 0xF800 ); // red
        delay( 500 );
        tft.fillScreen( 0x07E0 ); // green
        delay( 500 );
        tft.fillScreen( 0x001F ); // blue
    }

    tft.setTextWrap( false );
    tft.setBrightness( 255 );
    tft.setRotation( 0 );
    tft.fillScreen( BLACK );

    rlog.printf( "PSRAM found: %s, total: %u, free: %u\n", psramFound() ? "yes" : "no", (unsigned)ESP.getPsramSize(), (unsigned)ESP.getFreePsram() );

    if( !psramFound() || !canvasHTML.begin() ) {
        rlog.println( "CanvasHTML PSRAM allocation failed" );
        return;
    }

    loadSettings(); // load settings from non-volatile memory

    // Configure GEM.

    menuPageMain.addMenuItem( menuItemSetPointT );

    menuPageMain.addMenuItem( menuItemChannelSelect );
    menuPageMain.addMenuItem( menuItemEnableGraph );
    menuPageMain.addMenuItem( menuItemAutoZoom );
    menuPageMain.addMenuItem( menuItemScale );

    menuPageMain.addMenuItem( menuItemEngineSelect );
    menuPageMain.addMenuItem( menuItemKP );
    menuPageMain.addMenuItem( menuItemKI );
    menuPageMain.addMenuItem( menuItemKD );
    menuPageMain.addMenuItem( menuItemKBias );
    menuPageMain.addMenuItem( menuItemCurDutyPercent );

    menuPageMain.addMenuItem( menuItemDisableChan1 );
    menuPageMain.addMenuItem( menuItemDisableChan2 );
    menuPageMain.addMenuItem( menuItemDisableChan3 );
    menuPageMain.addMenuItem( menuItemDisableChan4 );

    menuPageMain.addMenuItem( menuItemSetPointM );
    menuPageMain.addMenuItem( menuItemWindowLength );
    menuPageMain.addMenuItem( menuItemOverSampling );
    menuPageMain.addMenuItem( menuItemWaterMark );

    menuPageMain.addMenuItem( menuItemShowLogs );
    menuPageMain.addMenuItem( menuItemShowMem );
    menuPageMain.addMenuItem( menuItemClearGraphs );
    menuPageMain.addMenuItem( menuItemSaveGraphs );
    menuPageMain.addMenuItem( menuItemLoadGraphs );

    menu.setMenuPageCurrent( menuPageMain );

    menuItemSetPointT.setPrecision( 1 );
    menuItemSetPointM.setPrecision( 1 );
    menuItemWaterMark.setPrecision( 2 ); // A single mV count is about ~0.035C

    menu.invertKeysDuringEdit();
    menu.init();
    menu.drawMenu();

    // Allocate the ring buffers for the graphs
    for( int i = 0; i < numChannels; i++ ) {
        // rlog.printf("Allocating ring buffer %d\n",i);
        // TFT_WIDTH
        if( ( rbg[i] = rbufGraphInit( maxScale /* maxScale */, DATAPOINTS /* int dataPoints */ ) ) == NULL )
            rlog.println( "failed to allocate ring buffer" );
    }

    // setup NV storage for storing graph data

    if( !LittleFS.begin( false, "/littlefs", 10, "littlefs" ) ) {
        rlog.println( "Initial mount failed; attempting one-time format" );

        if( !LittleFS.format() ) {
            rlog.println( "LittleFS format failed" );
            return;
        }

        if( !LittleFS.begin( false, "/littlefs", 10, "littlefs" ) ) {
            rlog.println( "LittleFS mount still failed after format" );
            return;
        }
    }

    rlog.printf( "LittleFS mounted: total=%u used=%u free=%u bytes\n", (unsigned)LittleFS.totalBytes(), (unsigned)LittleFS.usedBytes(),
                 (unsigned)( LittleFS.totalBytes() - LittleFS.usedBytes() ) );

    // enable/disable restoring graph data on startup
    if( 0 ) {
        rlog.println( "restoreGraphs started..." );
        bool restored = restoreGraphs( rbg, numChannels );
        rlog.println( "restoreGraphs finished." );

        // fill ring buffer with initial data otherwise we will get 0's when
        // graphing at first
        if( restored ) {
            rlog.println( "Using non volatile memory backup of graph data." );
        }
    }
    
    // Configure ADC inputs.
    configureAdcs();

    // startup ADC collection of temperature data
    setupADCTask();

    // wait for adc buffers to be filled before moving on.
    while( ADCReady == false )
        updatePleaseWait( tft, true, WAIT_BACKGROUND );

    tft.cls();

    if( !psramFound() ) {
        rlog.println( "PSRAM not found or not enabled" );
        return;
    }

    for( int i = 0; i < numChannels; i++ ) {
        pngBuffer[i] = (uint8_t *)( ps_malloc( PNG_BUFFER_SIZE ) );
        pngSize[i] = 0;

        if( pngBuffer[i] == nullptr ) {
            rlog.printf( "Could not allocate PNG buffer from PSRAM on channel %d\n", i );
            return;
        }
    }

    // graphs to the TFT display
    setupGraphTask();

    // graphs to PNG image blobs in psram
    setupGraphImageTask();

    // setup the power indicator header
    setupHeaderTask();

    // wifi / networking stuff for the web portal
    setupWebServerRoutes();

    // setup the taks that controls the power output (software PWM)
    setupSwitchTask();

    WiFi.mode( WIFI_STA );
    WiFi.setAutoReconnect( true );
    WiFi.begin( WIFI_SSID, WIFI_PASSWORD );
    lastWiFiAttemptMs = millis();

    rlog.println( "Connecting to Wi-Fi: " );
    rlog.println( WIFI_SSID );
    rlog.println( "MAC address: " );
    rlog.println( WiFi.macAddress() );

    printStaMac();

    // loop/setup runs at priority 1 on my system
    // you can check it by uncommenting this line
    // rlog.printf( "setup/loop task priority: %u\n", (unsigned)uxTaskPriorityGet( nullptr ) );

    rlog.println( "Dual-display system initialized" );
}

// ==================================================
// Main loop
// ==================================================

void timer( char *name, bool start, int min = 500 ) {
    static unsigned long start_t;

    if( start ) {
        start_t = millis();
    } else {
        unsigned long t = millis() - start_t;

        if( t > min )
            Serial.printf( "%s %6dms %s\n", tStr( millis() ), t, name );
    }
}

void loop() {
    unsigned long now = millis();
    bool allOff = false;
    unsigned long loopTime = now - lastLoop;
    static int graphCreate = 0;
    static float oldDutyPercent;

    lastLoop = now;
    cntLoop++;
    sumLoop += loopTime;
    avgLoop = sumLoop / cntLoop;

    if( loopTime >= 50 ) {
        // rlog.printf("loop took %lumS avg: %lumS\n", loopTime, avgLoop);
    }

    timer( "pollInputs", true );
    pollInputs();
    timer( "pollInputs", false );

    if( curDutyPercent != oldDutyPercent ) {
        timer( "drawMenu", true );
        menu.drawMenu();
        timer( "drawMenu", false );
        oldDutyPercent = curDutyPercent;
    }

    if( popupActive )
        popUpHandle();

    /* done it a task now
    // Read the ten ADC inputs.
    if(now - lastAdcUpdate >= 1000) {
        // rlog.printf("adcUpdate loop time: %lu\n", now - lastAdcUpdate);

        timer("readAdcs", true);
        readAdcs();
        timer("readAdcs", false);

        // rlog.printf("adc8 test: %d - %lumS\n",(int)adcValues[8],now - lastAdcUpdate);

        lastAdcUpdate = now;
    }
    */

    // control/pid/logic update
    // this timer controls how often handleControl and thus safetyCheck() runs
    // the engines run on their own timer, but they can' run any fater than this...

    if( now - lastControlUpdate >= 1000 ) {
        // all the pid/control logic is handled in here

        timer( "handleControl", true );
        handleControl();
        timer( "handleControl", false, 50 );

        lastControlUpdate = now;
    }

    // extra debug logging
    if( !lastLogUpdate || now - lastLogUpdate >= 20000 ) {
        lastLogUpdate = now;
        // enable to check running free memory during debuging
        // printMem();
    }

    // store graph data every few mins
    // this is a lot of data we can't do it too often or we will burn out the flash chips

    if( now - lastGraphStore >= 1000 * 60 * 20 ) {
        rlog.println( "Saving graph data to NV memory" );
        lastGraphStore = now;

        bool ok = storeGraphs( rbg, numChannels );

        if( ok )
            rlog.println( "Saving finished ok" );
        else
            rlog.println( "Error saving graph data to nv memory" );
    }

    timer( "serviceWifi", true );
    serviceWiFiAndWebServer();
    timer( "serviceWifi", false );
}

/*
Design notes:
I used an ESP32-s3 N8R2 dev board. It barely had enough pins. If you use a
R8 board you would loose pin 38 because of the OPI psram. I used cheep 10k
NTC thermistors connected directly to the ESP32-S3 pins. Use a resistor in
the 33-37kohm range for the best sensitivity around 0C/-2C and adjust the
R_FIXED used in the ntcTempurature() function. I used what I had in front of
me at the time (9k, I think) and I wish I hadn't.

It used an i2c encoder / display board and the GEM menu library for the GUI.
The qEncoder library takes care of the rotary encoder and buttons. It uses
interrupts to detect the changes and queues the button presses and knob
movements. Most of the heavy lifting stuff is done in it's own task. This
project uses a lot of CPU.  The software PWM is done in it's own high
priority task.  The background generation of the html graph images is done
in it's own low priority task. The TFT display is a normal priority task.

The graphs are send to a TFT display. I originally used the
ESP32_ST7789_Fast library, but found the flicker unbearable when writing
direct to the display. Writing to canvas buffer and sending the canvas to
the tft display solved the flicker problem, but created a speed problem. It
took 400-500ms to update directly to the TFT and about 2500 ms to update the
display from a canvas. There was also the issue of html graphs needed to be
written to a canvas buffer as well as to the display for the html
portal/images. I wanted to use one graph function to write to both the
hardware display and the html jpeg file. The third issue is a memory one.
All of these large buffers use memory thankfully the esp32 has something
called psram. It's slower than normal ram, but you get MB instead of KB.
Perfect for storing the large gfx buffers.

The memory problem:

When the available free memory on an esp32 falls too low weird things start
happening. I've found I need to keep at least 30kb of free ram. If you start
seeing weird messages about the wifi couldn't be de-inited that's a low
memory problem.

The GFXcanvas16 library doesn't directly support psram. I had to create a
new class called PsramCanvas16 that allocates the canvas buffer from psram
instead of normal ram.

The graphics problem: Writing to the tft directly (no canvas) works well
enough, but since it draws so slow things flicker. You can't speed up the
drawing, you can only reduce the amount drawn and minimize the amount of
time between erasing a region and redrawing it. Even printing 10 lines of
text will make horrible flicker if you just clearDisplay() and for(1-10)
printLine(). I created a function clearPrint() that does a fillRect the
size of each character and then prints the character. This made the time
between erase and draw much shorter than clearing the whole display and/or
line. That solved the text display flicker...

The graphs are drawn in a similar manner. They are drawn one data point at a
time from left to right. Something like this: for(x=0 to screenWidth)
eraseCol(x) drawCol(x) This reduces the flicker greatly. The graph appears
to be moving from right to left as more data comes in. There is still room
for improvement here as' there is no need to erase the entire col, we only
need to erase the parts that were written last cycle. I plan on implementing
that in the future. It would be a memory vs flicker trade off and I'm not
really sure it would be worth it.

What was worth it, was replaceing the standard drawLine().  I reduced the
draw time by 100-150ms by writing a more efficient drawLine replacement.
Since the graphs are drawn one column at a time the lines are never more
than 1 pixel apart on the x axis.  A line like that can be made with two
drawFastVLine()'s.

Now the problem I ran into is that the high/low/current textlabels that I
add to the graphs. If I add them before the graph is drawn they get over
written as the graph draws. If I add them after the graph is drawn they get
erased at the start of the next graph cycle. Either way they didn't stay on
the screen long enough and just flickered when writing directly to the TFT.

The solution was to draw the labels first and don't overwrite them when
drawing the graph. This allowed the labels to remain viable long enough to
not flicker. This required a display driver that supported masking areas. I
created MaskedTFT class that allows rect areas to be marked off and no
drawing will happen inside those areas. My drawLabel() draws the labels and
then sets a masks equal to the size of the label.

The PsramCanvas16 class is used by the html portal to create graphs that are
exported as PNG files. I originally used JPEG, but found that PNG graph
files are much smaller and better quality. A high quality JPEG graph would
be around 64kb and it's quality would be inferior to a 2kb PNG. To be able
to use one graphing function for both PsramCanvas16 and MaskedTFT objects I
added the same graphics and masking methods used in MaskedTFT to
PsramCanvas16.

The MaskedTFT class has support for writing into a canvas. I was originally
planning on using that, but the problem was if I passed the tft object to
drawGraph it would have to be locked.  The TFT display can only be used by
one core at a time, otherwise the SPI bus starts receiveing commands out of
order and the system will crash.

Locking the TFT when building HTML graph images would defeat the whole point
of using dual cores. So the canvas support in MasketTFT is unused. I could
remove it from MaskedTFT, but I thought it might be useful for other projects
so I left it in even if is duplicate code.

The display and graphics drawing are the main memory uses. The PNG encoder
used 45kb of ram not counting the buffers alone. This project would be hard
to do without psram. If you removed the html portal you could do it without
psram. But I like being able to see (bigger) graphs from my PC's monitor.

The graph data doesn't really use that much memory. It stores one 16bit word
for each data point. It needs a number of data points equal to the display
or canvas width. So on a 240 pixel width display it needs 480 bytes of
memory plus a few data structure pointers and counters for each scale/zoom
level. Each scale/zoom level holds that same number of data points but
records only half the number of the scale level before it. In other words
the scale level=0 records every data sample, level=1 records every other
data sample, level=2 records every 4th data sample, and so on. If your data
rate is one sample per second and your display is 240 pixels wide you will
hold 240 seconds of graph data at scale level 0, 480 seconds at level 1, 960
seconds at level 2, and so on. As you can see it is (1<<scale *
numDataPoints) / dataRate. It doesn't take very many scale levels to hold the
data a long term graph. This means You can build long term graphs using
very little memory. By choosing what scale level you wish to graph you
control the time span you wish to see. Choose a low scale to see very
accurate short term graph or a high scale to see the long term history.

The graphCreatorTask is a low priority task that builds each graph and
stores them inside the pngBuffer[channel] psram buffer. When the http server
receives a request for a graph it just returns what ever is stored in the
pngBuffer. It doesn't try to build the graphs on demand. The first ~10-15
seconds after power up the graphs will not be available, but after that a
requests for a graphs is nearly instant and graphs are guaranteed to be
available. When the http server gets a request for a graph it calls
handleGraph(channel) which just sends the pre-made image file to the http
client. The client doesn't have to wait for the image to be created. I
originally had the handleGraph() building the graphs on demand, but it was
too easy for the little esp32 to get overwhelmed when displaying all 10
graphs at once. The graphs are built using the cpus spare time and it builds
them in order so no graph will become stale. It builds about 2 graphs per
second so each each graph is being update every 5-6 seconds.

10.4v is what my power supply is providing right now and it seems like a
good point. Increasing the voltage will make the peliters colder, but it
also generates more heat and that heat leaks back into the cold system.
Sometimes less is more. My cold side C1-4 water blocks are going down to
around -5C. My cooling tower is near -3C. My hot side H1-4 water blocks are
around 25C.

Without ethanol in the cooling tower's water my system would be frozen. I
had it freeze up on me once before I added the ethanol. It was pretty
interesting. The system seemed completely normal and then in the blink of an
eye the whole system turned into frozen sludge, the coolant pump locked up
and started humming. Thankfully I was there to turn the power off and let it
thaw. I now have about 1L of 190 proof (95%) ethanol in my cooler tower and
it's gone down to -5C without issues.  There are two set point controls in
the GEM menu GUI. One is the cold tower set point (setPointT) the other is
the peliter module set point (setPointM).  You set setPointM to something
above the frezzing point of your coolant.  Say 1C if you are using plain
water.  The saftyCheck() will make sure none of you peliters go below that
temperature.  The setPointT controls with main cooling tower (and your
beverage temperature).  Set that to anything you like.  I like around -2C,
but I'm using about 40% ethonol / water for my coolant.

I'm thinking I should keep a change log, I've made 10 major software changes
to the system so far and I haven't documented them.

V10's major changes:
I'm changing the logic engine so it's easy to create and use different
logic/control engines to control the system.

My first engine is a simple bangBang control with water marks. If the
temperature falls below setPointT - watermark it will turn off the peliters.
If it rises above setPointT + watermark it will turn them on. It also has
some protection checks to shutdown the system in the case something breaks.
It works quite well at keeping the temperature at the set point, but it
makes huge power swings (10+ amps).

My second engine is a PID with autotune.  The goal was to smooth out the
energy swings.  It's a work in progress.  Getting PID numbers that work on
this system isn't easy.  Even with auto tuning

One of the many side projects was a PWM 4 channel power switcher. It puts
each the the four peliters on a mosfet switch so they can be PWM controlled
It has active cooling and I stuck little 10x10mm heat sinks on each mosfet.
Without the active cooling they wouldn't be able to handle the 3-4 amps
each. A note on the mosfet switches, they turn on fast, and they turn off
slow. It takes around 50ms for one to fully turn off. Which means you can't
use fast PWM to control them. The slowest PWM you can configure a esp32 to
is 4HZ. With a 250ms cycle time and 50ms to turn off means at a duty cycle
less that 20-25 isn't going to be useful. The mosfets also generate a lot of
heat when they switch off. I originally wanted everything inside one box,
but I moved the mosfet switch's to their own box to keep the heat away of
the peliters and so they could be actively cooled. The peliter box is
insulated to keep heat out and putting a major heat source inside that box
was just bad planing on my part.

Another side project was a power meter box. It uses a little wemos d1 mini
r2 board (esp8266 based), a i2c sh1106 oled display and a ina228 i2c power
monitor. It shows amps, volts, watts and watt/hours on the oled display and
it uses the wifi to create a portal page that graphs the data with chart.js.
This little box made the voltage drop caused by my undersized power wires
quite viable. Each time the peliters power off you can see the 12 amp drop
and the voltage swing from 9.6v to 10.4v.  I'm using 16ga silicone zip cord
for the main power between the power supply and the various boxes (power
meter, peliter box, mosfet box). I'm not worried about it melting the
silicone insulation, but there is nearly a full volt lost in heating the
wire.

The ina228 modules you get off Amazon can't handle the current this
project uses without modifications.  You have to change out the shunt
resistor with a 0.002 ohm.  It's not hard but you need an air reworking
soldering station, otherwise known a hot air gun that can go to 350C and
heat a tiny area (3/16").  Once you swap out the shunt resistor you have to
lay a solder bridge between the shunt and your in and out positive wires.
The circuit board traces won't handle the the 20 amps without doing this.
Then you put a jumper between the in+ (left side screw terminal) and the
vbus (center screw terminal).  That allows it to read the voltage and
amperage. I used an ina228 because that's what I had available.  You could
also use the ina226. I put a mini650 voltage regulator in the power meter
box to provide v3.3 to the wemos board.  That means the max voltage is
around 20volts.  You could use a different voltage regulator if you wanted a
general purpose power monitor for higher voltages. The ina226 has a voltage
limit of 36v and the ina228 can go to 85v. The voltage regulator will most
likely be you limiting factor.

Yet another side project was a four channel fan speed controller.  I had a
bunch of 4 wire dc fans from old servers laying around and I wanted to use
them.  The problem was they were made for servers and that means they are
high output, high static pressure and very, very loud.  I had to create a
fan controller to reduce the noise.  To control the speed of a 4 wire dc fan
you just have to create a PWM signal at 25K Hz. The duty cycle will set the
speed. The other control wire is the Tach to measure the RPMS.  I used a
esp32-s3 to generate 4 PWM signals, read the RPMs by counting the pulses on
the 4 Tach wires and to control the i2c sh1106 display and a couple buttons
to set the speed on a per channel basis. Since the esp32 has wifi I added a
control portal to see the current status and control the system remotely.  I
liked this fan controller so much I made another one using a wemos d1 mini
that handles two fans.

All of these sub-projects have wifi and can be controlled separately
remotely. This gives me to option to have a central controller of the entire
system.  In the future I would like to setup experiments to automate finding
the best combination of settings.  The ability to control fan speeds,
peliter power, cold side and hot side coolant flows (coming) combined with
the 10 temperature probes should provide a good experiment platform.

Feature List-

The software keeps growing so I'll try to keep a list of added features here.

Added a pop up text message window that allows scrolling up/down and
left/right.

Added ring buffer based logger that uses the new pop up text windows so you
can now see the logs without having a serial connection.  Anything logged to
the ring buffer also goes out the serial port. It's line based so it only
supports println and printf.  It uses mutex locking on a per line basis so
it will work on multi-core MCU's like the esp32-s3.

The temperature sensor reading is now done into a ring buffer and the buffer's
average is returned for the current reading.  The size of the ring buffer can
be configured from the GEM menus under "adc rb".  On each cycle (currently 100ms)
a number of new ADC reading will be taken and pushed into the ring buffer.  You
can configure the number of new reading per cycle in the GEM menus under "adc ex".
currently it's set to 8.  That's 8 new reading per 100ms cycle being pushed into
the 800 ring buffer slots which means a 10 second rolling window is being averaged
to determin the current temperature.

I added an option to clear/zero the graph history from non-volitile memory.

The graph history is now stored on a littlefs file system and it currently flushed
to storage every 20 mins.

I added support for any number of control/logic engines.  I've created three so far
to test different methods. The current engine is ran every 100ms and stores it's
decisions for the peliter power, then a safetyCheck() is ran and has the option
to overide the control engines, then the main loop turns the power on/off.  The
safetyCheck() takes care of all the safety stuff so each engine doesn't have to
recreate and test the safety rules.  It checks for things like over heating and
frozen water blocks, bad sensors, etc and turns off the power if something goes
wrong.

The gem menu has configurable options for any settings an engine would need.  It
also shows the current duty percentage.  Currently the gem menu system allows
setting CT (cold tower) set point, the HT (hot tank) set point, the cold water
block set point, kP, kI, kD (the standard pid configuration numbers), kBias (to
pre-bias the output), the water mark (dead zone).

The three engines so far:
    bangBang - simple on/off with a water mark / dead zone to keep the output
    switches from flopping around.  It's simple and it just works.

    pid - is a full blown pid controler.  You have 3 main configurable settings
    that you have to get right for it to work (kP,kI,kD).  It's not easy to get
    working and takes time, but it's very flexible.

    custom - this is an alogrthim I made just for this project.  It's like pid,
    but uses only kP and kBias.  It's a lot easier to get running well.  It's
    keeping my cold tower +/- ~0.03C.  Which btw is +/- 1 raw mvolt count.

The engine system has support for direct on/off control, hardware PWM and
software PWM.  Direct on/off is what bangBang uses.  The pid engine can use either
software or hardware PWM.  The custom engine use software PWM, but it would be
easy to switch it to hardware PWM.

The mosfet switch modules I'm using can not switch fast enough to use hardware
PWM.  So my only PWM option is software.  My software PWM works well and even
staggers the the on/off signals across the four peliters / mosfet switches.  Each
of the four switches turn on/off 1/4 of a period from each other.  Having four
switches turn on at once make a huge (~16 amp) power surge.  Having one turn
on at a time limits the surges to only ~4 amp.

Before I added the 800 slot ring buffer and averaged the temperature data to get
stable reading, there was too much noise for me to see the real pattern in the
data.  Better processing the ADC data was a huge help in seeing bigger picture.

I first thought that my ntc temperature readings we're off because all the cold
water blocks connect to the same water reservor.  They should all measure close
to the same temperature, or so I thought.  They were measureing different
temperatures and certain channels were consistantly high and some consitantly low. At
first I blamed the ADC ports on the esp32-s3 and tried to manually correct for this
by nudging the numbers.  I nudged the high channels down, and the low channels up
to force the temperature reading to match.  But it kept bothering me so I keep
digging.

If you look at the ADC readings below you will see that the cold side
channels C1-C4 go from warm->cold and the hot side channels go from cold->warm
on H1-H4.  These channels are layed out in a row like this:

|| || || ||
C1 C2 C3 C4
== == == ==
H1 H2 H3 H4
|| || || ||

Each peliter (==) has a waterblock (C & H) and each water block has an in and out
port (||).

All the C's input ports go into a 5 port manafold and all the C's output ports go
into another 5 port manafold.  The hot side (H's) do the same.  The four manafolds
are stacked on top of each other with foam and perlite insulation between them. I'm
sure some heat is transfering between the manafolds as well as the outside of the
box.

That means one cold manafold and hot hot manafold are next to each other.  The two
cold are at the top of the box, and the two hot are at the bottom of the box.

Here are some temperature readings that show the pattern:

====== ADC Readings =======

C1 -2.102C -0.008C  27.333
C2 -2.201C -0.009C  27.051
C3 -2.770C -0.006C  27.184
C4 -2.871C -0.006C  27.203
H1 24.333C  0.026C   0.000
H2 24.414C  0.025C   0.000
H3 24.822C  0.029C   0.000
H4 25.232C  0.027C   0.000
CT -0.924C -0.004C   0.000
HT 23.358C  0.040C   0.000
=====

The last column of numbers is the temperature differences between the pairs H4-C1,
H3-C2, etc...  Now I have matching temperature readings to a few hundreads of a C.

I don't think my temperature readings are wrong any more.  My thinking was wrong
expecting them to all read, more or less, the same temperature. The gradient in
temperature, I believe, is just the path the heat is moving through the system.

I have a 27.193C average temperature differance between the hot side and cold side,
in other words, a +/- ~0.14C.  That makes a lot more sence to me.  I'm using cheep
10k NTC's and the built-in ADC of an esp32-s3.  I didn't expect 5 digits of
percesion.

I turned off all peliter power and let the system stablize for a while with both the
water pumps running.  The temperature should even out, with the exception of losses
due to differences in insulation and heat transfer between the hot side and cold
manafolds. There are no other real heat sources inside that box other than a esp32-s3,
a couple of displays and a mini560 voltage regulator.  It's using maybe 120mA @ 3.3v,
so 0.4 watts of heat.  That heat and the sensors are several inches apart with
insulation between them.

room temp: ~22C

C1:  6.481 -  6.074 average =  0.406
C2:  6.082 -  6.074 average =  0.008
C3:  5.767 -  6.074 average = -0.307
C4:  5.968 -  6.074 average = -0.107

H1: 17.227 - 17.565 average = -0.338
H2: 17.280 - 17.565 average = -0.285
H3: 17.518 - 17.565 average = -0.046
H4: 18.234 - 17.565 average =  0.669

The outliners are C1 and H4.  They are both on the left / right ends of the box.  H4
should cool off the fastest, but it's cooling the slowest.  C1 should be warming the
fastest and it is.  Maybe there are voids in the perlite insulation, or maybe a hot
silicone tube is touching a cold tube.

I can't really explain why H4 is holding it's heat better than H1-3.

I turned off the pumps and let it set for a while and now I have this:

C1: 12.000 - 11.717 average =  0.284
C2: 11.703 - 11.717 average = -0.013
C3: 11.460 - 11.717 average = -0.257
C4: 11.703 - 11.717 average = -0.013
H1: 13.477 - 13.737 average = -0.260
H2: 13.370 - 13.737 average = -0.367
H3: 13.664 - 13.737 average = -0.073
H4: 14.438 - 13.737 average =  0.701

The pattern hasn't really changed.  H4 still is still 0.7C warmer.  If it stays higher
after it hits room temperature I'll blame the ntc/adc again. I powered up the coolant
pumps again and I'm going to let it reach room temperature.

I just remembered something.  The last 3 NTC channes are on the second ADC port of the
esp32.  Pins 1-10 are on ADC1 and pins 11+ are on ADC2.  The H4 is on pin 14.  There may
be a differance between ADC1 and ADC2 even though I'm using the analogReadMilliVolts().

It's getting very close to room temperature and H4 is still showing 0.650C above the hot
side average:

C1: 15.741 - 15.609 average =  0.133
C2: 15.556 - 15.609 average = -0.053
C3: 15.449 - 15.609 average = -0.159
C4: 15.688 - 15.609 average =  0.080
H1: 17.996 - 18.354 average = -0.358
H2: 18.128 - 18.354 average = -0.225
H3: 18.261 - 18.354 average = -0.093
H4: 19.003 - 18.354 average =  0.650

I removed H4 from the average and the other three are +/- 0.133, with H4 being a full
0.849 over the average.

H1: 18.049 - 18.181 average = -0.133
H2: 18.181 - 18.181 average =  0.000
H3: 18.314 - 18.181 average =  0.133
H4: 19.030 - 18.181 average =  0.849

I'm now thinking the ADC1 and ADC2 are using different "volts".  I setup a simple test
using a esp32-S3.  I connected pin 7 (ADC1) and pin 15 (ADC2) to the same 1V wire.  I
then filled a 800 sample ring buffer for each channel and added 8 new samples per 100ms
into each buffer.  Then displayed the results.  The ADC1 said it's was 981mv and ADC2
said it was 998mv (16mv) difference.

16mv at around 0C will make a 0.55C difference in temperature, at 20C it's 0.43C.  This
board (esp32-s3N16r8) is off by 16mv, I have no idea how much the board that is in the
machine (esp32-s3n8r2) is off.  I have three sensors that say 18.181v and one that says
19.030. Getting to these sensor wires to measure with a meter isn't easy. The box is
sealed and filled with insulation....

At little side note, I noticed that the temperature of the water in the cold tower
determines if a vortex will form.  Warm water forms a vortex / whirlpool, but once
the water gets cold the vortex will not form.

I added a 1mv dead band to the ADC reading to keep it from flip/flopping.  It's helped a
lot at reducing chatter, but now my temperature reading change by about 0.07C.  It's hard
to get a stable +/- 0.1C output like this...

v11 - changes
The big change here is I completely redid the control/logic and pwm code.  It's a lot
cleaner.  I removed the hardware PWM support and turned the softwarePWM into a RTOS task.
This allows much faster processing speeds on the software PWM.  The old code ran the
software PWM every 100ms and sometimes it took 200-300ms.  With a 1000ms period and
a 100ms cycle time you only get 10 real signal changes per second which means only 10 duty
levels.  The new code uses a RTOS high priority task and I'm running it at a 2ms cycle
time, and the same 1000ms period which means it can have 500 duty levels.  Now when the pid
engine changes the duty from 78% to 78.5% it actually changes the power level.

I also added a couple more control engines.  One called PWMTest which just ramps the duty
from 0-100% slowly so you can test the system.  The other is called staticPWM.  It just
sends a static PWM duty cycle to the mosfets.  You control the duty percent via the GEM
menu system.  I used it to figure out what temperature a PWM duty percentage would create
in a static system. You just set the PWM percentage and let the system run until it
stabilizes.  If you know what pwm percentage will hold your desired temperature it's a
lot easier to turn the PID settings.

I changed how the engines are called so that all engines go through the same setup and
logging code.  This greatly reduced the amount of duplicated code and size of the actual
engine code.  It also give standardizes the log message and fewer chances for bugs to remain
hidden.

I converted the readADC() function into a RTOS task.  Now it reads the temperature data
in the background.  Reading one channel then takes less than 30ms normally and then it
does a 70ms pause before starting the next channel.  That gives at least one good reading on
every channel per second.

I also reworked readStableMilliVolts() to use and return a float average so the mutli-sampling
works correctly.  I'm muti-sampling 64 new samples at a time and storing into a 2048 sample
ring buffer.  The returned value is the average of the ring buffer.  The smallest change the
old method could detect was about 0.035C.  The new code can return stable values down to 0.001C.
It's helped greatly the pid engine hold stable temperatures down to a few thousands of a C
(+/- ~0.006C).
*/