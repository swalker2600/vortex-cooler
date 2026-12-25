/*
votex cooler firmware
(c) s. walker
released under GNU v3

see the bottom of this file for design notes
*/

#include "health.h"
#include <Arduino.h>
#include <ArduinoOTA.h>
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
#include <HTTPClient.h>
#include <PNGenc.h>
#include <Preferences.h>
#include <algorithm>
#include <cstring>
#include <esp_heap_caps.h>
#include <new> // placement new for the PNG encoder
#include <stdlib.h>
#include <type_traits>
// my private libraries
#include "rbufLog.h"
#include <MaskedTFT.h>             // TFT graphics driver with support for masks
#include <PsramCanvas16.h>         // canvas libary that supports psram and masks
#include <qEncoder.h>              // rotary encoder and button library
#include <ringBufferGraph-float.h> // ring buffers for storing graph data

bool pidLog = false; // PID log lines to rlog; "PID Log" in the GEM menu, saved in Preferences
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
PsramCanvas16 canvasHTML( 240, 240 );

// number of data points to store in the ring buffers
#define DATAPOINTS max( (int)canvasHTML.width(), (int)TFT_WIDTH )

// Wi-Fi network: WIFI_SSID and WIFI_PASSWORD live in secrets.h, which git
// ignores. Copy secrets.h.example to secrets.h and fill them in.
#include "secrets.h"

// Updates over Wi-Fi: define OTA_PASSWORD in secrets.h, upload once over USB,
// then pick this network port in the Arduino IDE. With updates on the portal
// is also at http://vortex-cooler.local
const char *HOSTNAME = "vortex-cooler";

// Static IP. Set USE_STATIC_IP to 0 for DHCP.
// Project address plan (192.168.8.x): main controller .50, thermistor reader .51,
// pwm-switcher .52, fan controller .53, power meter .54, supply regulator .55,
// buck-switcher .56. Since 2026-12-24 the buck-switcher replaces both the
// pwm-switcher and the regulator.
#define USE_STATIC_IP 1
IPAddress STATIC_IP( 192, 168, 8, 50 );
IPAddress STATIC_GATEWAY( 192, 168, 8, 1 );
IPAddress STATIC_SUBNET( 255, 255, 255, 0 );
IPAddress STATIC_DNS( 192, 168, 8, 1 );

uint32_t lastWiFiAttemptMs = 0;
bool httpServerStarted = false;
constexpr uint32_t WIFI_RETRY_MS = 10000;

// Network path watchdog. The link can die while the ESP32 still shows as
// connected with a good RSSI: every board times out at once, and the
// controller doesn't even answer ARP from the LAN, until the Wi-Fi is
// reconnected. So when no board has answered for NET_DEAD_MS while Wi-Fi
// is "connected", checkNetworkPath() reconnects. Every second try in a row
// also turns the radio off and on, and the wait between tries grows. Any HTTP reply (even an error status)
// counts as the network working, so one board being down doesn't trigger it.
constexpr uint32_t NET_DEAD_MS = 10000;
// time to wait after a reconnect before judging the path again
constexpr uint32_t NET_RECOVER_MS = 15000;
constexpr uint32_t NET_MAX_WAIT_MS = 5 * 60 * 1000;
volatile uint32_t netLastOkMs = 0; // millis() of the last HTTP reply from any board
uint32_t netConnectedMs = 0;       // millis() when the web server last (re)started
uint32_t netResetCount = 0;        // reconnects done by the watchdog
uint32_t netResetsInRow = 0;       // since the last board answered

// used to serve the html portal
WebServer server( 80 );

/*
Just me tring to keep a running list of pins in use.  A esp-32 N8R2 uses psram
mode QSPI so we can use pin 38, but on a R8 board the psram uses OPI mode and
pin 38 is not available

I was really tight on pins and was planing on using 43 if I had to, but
thankfully I had an R2 board.  Sometimes it better to be lucky than good.

FIXME: old outdated list.  We no longer use 10 x NTC temp sensors
1, 2, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 21, 38=>43, 39, 40,
41, 42, 43, 47, 48
*/
// number of peltier coolers. Everything that is per cooler is sized from this.
// The coolers are switched by the 5 channel Wi-Fi pwm-switcher
// (https://github.com/swalker2600/pwm-switcher), see "Remote power switch" below.
// SWITCHER_CH says which switcher channel drives each cooler, so add/remove
// entries there to match.
const int NUM_COOLERS = 5;
// buck-switcher channels count from 1 (pwm-switcher's from 0): cooler C1-C5 ->
// CH1-CH5. CH6 is spare and is always sent 0 (SWITCHER_SPARE_CH).
const int SWITCHER_CH[NUM_COOLERS] = { 1, 2, 3, 4, 5 };
const int SWITCHER_SPARE_CH[] = { 6 };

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
// TFT_MOSI 11
// TFT_SCK 12
// pin 38 conflects with psram on esp32-s3 R8 boaard, R2 board is ok
// TFT_DC 38
// TFT_RST 39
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
// Temperature channels
// ==================================================
//
// T0-T7 are the eight channels of the thermistor-reader board, read over
// Wi-Fi, see "Remote temperatures" below. There are two coolant loops:
//
//   Cold loop: cold tower bottom -> cold pump -> T2 -> Peltier cold blocks
//              -> T1 -> top of the cold tower -> down the tower
//   Hot loop:  hot tank -> hot pump -> T4 -> Peltier hot blocks -> T5
//              -> radiator 1 -> T6 -> radiator 2 -> T7 -> back into the hot tank
//
// T0 sits inside the tower and T3 inside the hot tank, so neither is in a tee:
// they're the loops' references for the heat-leak test. The room temperature
// comes from the reader's case sensor, see roomTempC(). The others are inline tees in the hose between two parts, so each one reads
// the water flowing between them. 2026-12-21: rewired so the cold side (T0-T2)
// is on 10k NTCs, the best match for the reader's 39k dividers near 0 C, and
// the hot side (T4, T5, T7) on 100k; T3 and T6 are 10k. T3 moved from the
// room air to the hot tank the same day. The short names are what the TFT and OLED show (two characters).

const int numChannels = 8;

const int CH_TOWER = 0;    // T0 "CT" inside the cold tower, the control/PID input
const int CH_COLD_OUT = 1; // T1 "CO" Peltier cold blocks -> top of the tower
const int CH_COLD_IN = 2;  // T2 "CI" cold pump -> Peltier cold blocks
const int CH_HOT_TANK = 3; // T3 "HT" inside the hot tank
const int CH_HOT_IN = 4;   // T4 "HI" hot pump -> Peltier hot blocks
const int CH_HOT_OUT = 5;  // T5 "HO" Peltier hot blocks -> radiator 1
const int CH_RAD_MID = 6;  // T6 "RM" between radiator 1 and radiator 2
const int CH_RAD_OUT = 7;  // T7 "RO" radiator 2 -> hot tank
// Only T0 drives the control. safetyCheck() watches the tower, cold out, hot
// out and radiator out. The room temperature (roomTempC()) is used to correct
// the tee sensors for heat leaking in from the room.

// safetyCheck() turns every cooler off when a watched sensor reaches this.
// It applies to all of them.
const float SAFETY_MAX_TEMP_C = 40.0;
// For this long after boot a missing (NAN) reading is only logged, not shown as
// a fault popup: the readers haven't answered yet. Coolers still stay off.
const unsigned long BOOT_NAN_POPUP_GRACE_MS = 15000;
const int maxScale = 10;

// main handles into graph data
struct rbufGraph *rbg[numChannels];

// we are storing into psram so there is no need to make this small
// most images are less than 2.1kB

constexpr size_t PNG_BUFFER_SIZE = 16 * 1024;

// buffers to hold the graph images that are served via http
// The PNG encoder object holds its zlib state, about 47 KB. As a global it
// sat in internal RAM, which left the Wi-Fi driver too little: internal free
// RAM started near 35 KB, dropped another ~20 KB in the first two minutes
// from TCP connection churn, and then the Wi-Fi couldn't get transmit
// buffers ("could not send data: 12"), so every board timed out while the
// link still showed as connected. So it lives in PSRAM. pngEnc() (next to
// the PNG code below) is set up once in setup(), before any task uses it.
static PNGENC *pngEncoderPtr = nullptr;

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

/*
cypher table for the names:
    C -> cold
    H -> hot
    R -> radiator
    I -> INPUT
    O -> OUPUT
    M -> middle (radiator middle)
*/

SelectOptionInt channelOptions[] = {
    { "All", -1 }, { "CT", 0 }, { "CO", 1 }, { "CI", 2 }, { "HT", 3 }, { "HI", 4 }, { "HO", 5 }, { "RM", 6 }, { "RO", 7 },
};

SelectOptionInt engineOptions[] = {
    { "Custom", 0 }, { "BangBang", 1 }, { "PID", 2 }, { "PWM Test", 3 }, { "Static", 4 },
};

// current temperature of each channel in degrees C, NAN if missing or stale
volatile float tempC[numChannels] = { NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN };

// set once every channel has had a reading. Used by setup() to know when
// the tasks that depend on temperature data can be started.

volatile bool tempsReady = false;

// switchTask keeps these set to what the pwm-switcher last confirmed:
// powerSetting[] is true when a cooler is running (duty > 0) and
// dutySetting[] is its duty in percent. switcherOk is false while the
// switcher isn't answering, so the shown state may be out of date.
volatile bool powerSetting[NUM_COOLERS] = {};
volatile float dutySetting[NUM_COOLERS] = {};
volatile bool switcherOk = false;

// Temperature inside the switcher's case (its AHT sensor, box_temp_c in its
// replies), NAN if it has none. The MOSFETs carry the whole Peltier current, so
// safetyCheck() turns the coolers off at SWITCHER_MAX_TEMP_C (2026-12-18: a
// wire jammed the switcher's fan and it got hot enough to smell). This is the
// air in the case, which runs well below the MOSFETs themselves.
const float SWITCHER_MAX_TEMP_C = 55.0f;
volatile float switcherTempC = NAN;
volatile uint32_t switcherTempMs = 0; // millis() of the last reading

/***************************/
/* menu editable variables */
/***************************/

float setPointT = -1.4; // desired beverage temp
float setPointM = -5.0; // freezing point of system coolant (water or ethonol/water mixture)
float waterMark = 0.1;  // dead band control on bang bang
bool autoZoom = true;   // show the longest term graph that is complete

// channel -1 == all channels / used by graph
int curChannel = -1;

// controlled by gem library / only used of auto zoom is off
int curScale = 5;

bool enableGraph = true; // TFT will show graph if true and text status if false
bool graphAll = true;    // When enableGraph is true determins if 10 mini graphs are shown or 1 big graph (false)

// if true, that mosfet channel is turned off
bool disableChan[NUM_COOLERS] = {};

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
// Remote temperatures (thermistor-reader)
// ==================================================
//
// The temperatures come from one or more thermistor-reader boards on the
// network (https://github.com/swalker2600/thermistor-reader). Each board reads
// 8 NTC thermistors with an ADS1256, does its own oversampling and converts to
// degrees C, and serves the result as JSON at http://<reader>/api/temps.
// remoteTempTask() polls every reader once a second and fills tempC[].
//
// A channel whose reading is missing, open, shorted or older than
// TEMP_STALE_MS becomes NAN. safetyCheck() treats NAN as a fault and turns the
// coolers off, so losing a reader or the Wi-Fi fails safe.

// Readers, by IP address. Index into this list in SENSOR_MAP below.
const char *READER_HOSTS[] = { "192.168.8.51" };
const int numReaders = sizeof( READER_HOSTS ) / sizeof( READER_HOSTS[0] );

// Where each controller channel comes from: { reader index, reader channel 0-7 }.
// Use { -1, 0 } for a channel with no sensor.
struct TempSource {
    int8_t reader;
    int8_t channel;
};

const TempSource SENSOR_MAP[numChannels] = {
    { 0, 0 }, { 0, 1 }, { 0, 2 }, { 0, 3 }, // T0-T3
    { 0, 4 }, { 0, 5 }, { 0, 6 }, { 0, 7 }, // T4-T7
};

// A reading older than this is treated as missing. It has to cover a poll
// that times out and is retried (2 x READER_TIMEOUT_MS plus the gap, about
// 10 s: seen at 9.6 s on 2026-12-19) plus the reader's own scan time (about
// 2 s) plus the 1 s poll interval, or one lost packet turns the coolers off.
// The tanks change far too slowly for 20 s to matter.
const uint32_t TEMP_STALE_MS = 20000;

// Heat-leak correction for the inline tee sensors.
// The thermistors sit in the dead-end third leg of brass barb tees. Heat from
// the room leaks in through the brass, so each one reads a fixed fraction of
// the gap to room temperature too warm:
//     reading = water + k * (ROOM_TEMP_C - water)
// which is undone here as
//     water = (reading - k * ROOM_TEMP_C) / (1 - k)
// k was measured on 2026-12-14 by switching the Peltiers off with the pumps
// running (whole cold loop at one temperature) and letting it warm from -3 to
// +13 C, with a spare thermistor in the room air: T4 3.3 %, T5 4.9 % (a second
// run gave 3.4 % and 5.1 %), with no fixed offset. The hot-side tees run close
// to room temperature, so their error is tiny and they are left at 0.
// Being 3 C off on the room temperature moves T4/T5 by only about 0.1-0.15 C.
// The room temperature is the reader's case sensor (AHT10) less CASE_OFFSET_C,
// else ROOM_TEMP_C.
// Set a channel's k to 0 to see its raw reading.
const float ROOM_TEMP_C = 22.0;
// The reader's case sensor reads warm from the electronics in the case. On
// 2026-12-21 it read 24.3 C with a thermometer at 22.9 C inside the case and
// 20.5 C in the room outside it.
const float CASE_OFFSET_C = 3.8f;
volatile float caseTempC = NAN;
volatile uint32_t caseUpdatedMs = 0;
float roomTempC() {
    if( std::isfinite( caseTempC ) && millis() - caseUpdatedMs < TEMP_STALE_MS )
        return caseTempC - CASE_OFFSET_C;
    return ROOM_TEMP_C;
}
// 2026-12-21: all 0 while recalibrating after the sensors were changed and
// rewired. The values measured for the old 10k sensors were cold in 0.033,
// cold out 0.049 and radiator out 0.07.
const float TEE_LEAK_K[numChannels] = {
    0.0, 0.0, 0.0, 0.0, // T0 CT, T1 CO, T2 CI, T3 HT
    0.0, 0.0, 0.0, 0.0, // T4 HI, T5 HO, T6 RM, T7 RO
};
// The factors in use: TEE_LEAK_K unless the heat leak test (coolerTests.h)
// has measured and saved new ones.
float leakK[numChannels] = {};

// NTC calibration from the NTC cal test (coolerTests.h), saved in
// Preferences: ln(true R25 / the reader's R25) per channel, 0 = none. The
// reader converts with B 3950, so scaling R25 by f moves a reading to
// 1 / (1 / T - ln(f) / B).
const float NTC_B = 3950.0f;
float ntcLnF[numChannels] = {};
inline float ntcCorrect( int ch, float t ) {
    if( ntcLnF[ch] == 0.0f || !isfinite( t ) )
        return t;
    return 1.0f / ( 1.0f / ( t + 273.15f ) - ntcLnF[ch] / NTC_B ) - 273.15f;
}
// the reader's own reading, and that after the NTC calibration but before the
// heat-leak correction; tempC[] is after both. For the tests.
volatile float rawTempC[numChannels] = { NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN };
volatile float calTempC[numChannels] = { NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN };

// HTTP connect and read timeout per reader. A slow answer just stretches that
// poll; readings stay valid for TEMP_STALE_MS. The ESP32 resends a lost
// connection request (SYN) after 3 s, so this is a bit longer than that.
const uint16_t READER_TIMEOUT_MS = 3500;

// time in millis() of each channel's last good reading, 0 = never
volatile uint32_t tempUpdatedMs[numChannels] = {};

// remoteTempTask() heartbeat and the step it's on. On 2026-12-18 the task hung
// and tempC[] froze at its last values, so the control kept cooling on a tower
// reading 1.2 C too warm (the stale check lived in the hung task). Now
// safetyCheck() checks the reading ages itself, and if the task hasn't finished
// a pass in TEMP_TASK_STUCK_MS the controller logs the step and restarts. The
// step is kept in RTC memory, which survives the restart, and logged at boot.
const uint32_t TEMP_TASK_STUCK_MS = 60 * 1000;
volatile uint32_t remoteTempBeatMs = 0;
volatile const char *remoteTempStep = "not started";
RTC_NOINIT_ATTR char stuckNote[96];
RTC_NOINIT_ATTR uint32_t stuckMagic;
const uint32_t STUCK_MAGIC = 0x57A11ED5;

// last good reading of each channel, used to keep the graphs continuous
float lastGoodTempC[numChannels];

// why each channel is NAN right now, for the log and the safety popup
char tempWhy[numChannels][40];

// Rate of change of each channel for the web page: a least-squares line through
// the readings of the last SLOPE_WINDOW_MS, in C per minute. remoteTempTask()
// adds each new reading with the time the reader took it; the web server reads
// it from the other core, hence the spinlock.
const uint32_t SLOPE_WINDOW_MS = 60 * 1000;
const int SLOPE_SLOTS = 80; // more than one window of 1 s readings
struct SlopeRing {
    uint32_t ms[SLOPE_SLOTS];
    float v[SLOPE_SLOTS];
    int head, count;
    uint32_t lastMs;
};
SlopeRing slopeRing[numChannels];
portMUX_TYPE slopeMux = portMUX_INITIALIZER_UNLOCKED;

void slopeAdd( int ch, uint32_t ms, float v ) {
    SlopeRing &r = slopeRing[ch];
    if( ms == r.lastMs || !std::isfinite( v ) )
        return; // no new reading
    portENTER_CRITICAL( &slopeMux );
    r.lastMs = ms;
    r.ms[r.head] = ms;
    r.v[r.head] = v;
    r.head = ( r.head + 1 ) % SLOPE_SLOTS;
    if( r.count < SLOPE_SLOTS )
        r.count++;
    portEXIT_CRITICAL( &slopeMux );
}

// C per minute over the last minute, NAN without at least 20 s of readings
// or when the channel has no reading now.
float slopePerMin( int ch ) {
    if( !std::isfinite( tempC[ch] ) )
        return NAN;
    static uint32_t ms[SLOPE_SLOTS];
    static float v[SLOPE_SLOTS];
    int n = 0;
    const uint32_t now = millis();
    const SlopeRing &r = slopeRing[ch];
    // copy the readings in the window, newest first
    portENTER_CRITICAL( &slopeMux );
    for( int k = 0; k < r.count; k++ ) {
        const int j = ( r.head + SLOPE_SLOTS - 1 - k ) % SLOPE_SLOTS;
        if( now - r.ms[j] > SLOPE_WINDOW_MS )
            break;
        ms[n] = r.ms[j];
        v[n] = r.v[j];
        n++;
    }
    portEXIT_CRITICAL( &slopeMux );

    if( n < 5 || ms[0] - ms[n - 1] < 20000 )
        return NAN;
    // x in seconds and y relative to the newest reading keep floats precise
    double sx = 0, sy = 0;
    for( int k = 0; k < n; k++ ) {
        sx += (int32_t)( ms[k] - ms[0] ) / 1000.0;
        sy += v[k] - v[0];
    }
    const double mx = sx / n, my = sy / n;
    double sxx = 0, sxy = 0;
    for( int k = 0; k < n; k++ ) {
        const double dx = (int32_t)( ms[k] - ms[0] ) / 1000.0 - mx;
        const double dy = ( v[k] - v[0] ) - my;
        sxx += dx * dx;
        sxy += dx * dy;
    }
    return sxx > 0 ? (float)( sxy / sxx * 60.0 ) : NAN;
}

// per-reader status for logging
uint32_t readerFailCount[numReaders] = {};

// True for the first few failures in a row, then for every 30th, so a board
// that stays off doesn't fill the log.
bool shouldLogFailure( uint32_t failCount ) {
    if( failCount < 3 )
        return true;

    return failCount % 30 == 0;
}

// True when a reading taken at updatedMs (0 = never) is newer than maxAgeMs.
bool isFresh( uint32_t updatedMs, uint32_t maxAgeMs ) {
    if( updatedMs == 0 )
        return false;

    const uint32_t ageMs = millis() - updatedMs;
    return ageMs < maxAgeMs;
}

// ==================================================
// HTTP GET helper for the polling tasks
// ==================================================
//
// HTTPClient reports every failed connect as -1 "connection refused", also a
// connect that simply timed out. httpGetRetry() retries a request that failed
// quickly (well inside the timeout) once, right away. One that used up the
// timeout is not retried, so a poll never takes much more than timeoutMs.

const int HTTP_BAD_URL = -100; // http.begin() rejected the URL

// Returns the HTTP status, or a negative HTTPClient error (or HTTP_BAD_URL).
// On 200, body holds the reply. elapsedMs is the total time, retries included.
int httpGetRetry( const String &url, uint16_t timeoutMs, String &body, uint32_t &elapsedMs, bool &retried ) {
    const uint32_t t0 = millis();
    int code = HTTP_BAD_URL;
    retried = false;

    for( int attempt = 0; attempt < 2; attempt++ ) {
        WiFiClient client;
        HTTPClient http;
        const uint32_t tryStart = millis();

        http.setConnectTimeout( timeoutMs );
        http.setTimeout( timeoutMs );
        http.setReuse( false ); // one request per connection

        if( !http.begin( client, url ) ) {
            code = HTTP_BAD_URL;
            break;
        }

        code = http.GET();
        if( code > 0 )
            body = http.getString(); // on an HTTP error this is the reply text, for the log
        http.end();
        if( code > 0 )
            netLastOkMs = millis(); // a board answered, the network path works

        // any error that came back well inside the timeout (a refused or
        // dropped connection) is worth one more try; a timeout is not
        if( code >= 0 )
            break; // the board answered
        if( attempt > 0 )
            break; // this was already the retry

        const uint32_t tryMs = millis() - tryStart;
        if( tryMs >= timeoutMs / 2 )
            break; // a timeout, not a quick failure
        retried = true;
    }

    elapsedMs = millis() - t0;
    return code;
}

// Text for a failed httpGetRetry() result, for the log.
String httpErrorText( int code, uint32_t elapsedMs, uint16_t timeoutMs ) {
    if( code == HTTP_BAD_URL )
        return "bad URL";
    if( code == HTTPC_ERROR_CONNECTION_REFUSED )
        return elapsedMs + 100 >= timeoutMs ? "connect timeout" : "connect failed";
    if( code < 0 )
        return HTTPClient::errorToString( code );
    return String( "HTTP status " ) + code;
}

// Fetch one reader's /api/temps and copy its channels into tempC[].
// Returns false if the reader could not be reached or parsed.
bool pollReader( int reader ) {
    const uint32_t t0 = millis();
    // log the first few failures in a row, then every 30th
    const bool logIt = shouldLogFailure( readerFailCount[reader] );

    String url = String( "http://" ) + READER_HOSTS[reader] + "/api/temps";
    String body;
    uint32_t ms;
    bool retried;

    const int code = httpGetRetry( url, READER_TIMEOUT_MS, body, ms, retried );
    if( code != HTTP_CODE_OK ) {
        if( logIt ) {
            rlog.printf( "reader %s: GET failed after %lums%s: %d %s (my IP %s, gw %s, RSSI %d)\n", READER_HOSTS[reader], (unsigned long)ms,
                         retried ? " and a retry" : "", code, httpErrorText( code, ms, READER_TIMEOUT_MS ).c_str(), WiFi.localIP().toString().c_str(),
                         WiFi.gatewayIP().toString().c_str(), WiFi.RSSI() );
            // an HTTP error means some web server answered: show what it said, so a
            // different device that took the reader's IP address can be recognised
            if( code > 0 ) {
                String reply = body.substring( 0, 80 );
                reply.replace( '\n', ' ' );
                reply.replace( '\r', ' ' );
                rlog.printf( "reader %s: reply was \"%s\"\n", READER_HOSTS[reader], reply.c_str() );
            }
        }
        return false;
    }

    // only keep the fields we use
    StaticJsonDocument<256> filter;
    filter["channels"][0]["ch"] = true;
    filter["channels"][0]["temp_c"] = true;
    filter["channels"][0]["status"] = true;
    filter["channels"][0]["age_ms"] = true;
    filter["box_temp_c"] = true;

    StaticJsonDocument<1500> doc; // 2x bigger than expected size
    DeserializationError err = deserializeJson( doc, body, DeserializationOption::Filter( filter ) );

    if( err ) {
        if( logIt )
            rlog.printf( "reader %s: bad JSON after %lums (%u bytes): %s\n", READER_HOSTS[reader], (unsigned long)( millis() - t0 ), body.length(),
                         err.c_str() );
        return false;
    }

    if( doc["channels"].as<JsonArray>().size() == 0 ) {
        if( logIt )
            rlog.printf( "reader %s: no channels in reply (%u bytes)\n", READER_HOSTS[reader], body.length() );
        return false;
    }

    const uint32_t now = millis();

    // the reader's case sensor gives the room temperature (reader 0 only)
    if( reader == 0 && doc["box_temp_c"].is<float>() ) {
        caseTempC = doc["box_temp_c"].as<float>();
        caseUpdatedMs = now;
    }

    for( JsonObject c : doc["channels"].as<JsonArray>() ) {
        const int ch = c["ch"] | -1;
        const char *status = c["status"] | "";
        const uint32_t age = c["age_ms"] | UINT32_MAX;

        // a usable reading has status "ok", a temperature, and is recent
        bool ok = true;
        if( strcmp( status, "ok" ) != 0 )
            ok = false;
        if( c["temp_c"].isNull() )
            ok = false;
        if( age >= TEMP_STALE_MS )
            ok = false;

        for( int i = 0; i < numChannels; i++ ) {
            if( SENSOR_MAP[i].reader != reader || SENSOR_MAP[i].channel != ch )
                continue;

            if( ok ) {
                const float raw = c["temp_c"].as<float>();
                const float cal = ntcCorrect( i, raw );
                rawTempC[i] = raw;
                calTempC[i] = cal;
                const float k = leakK[i];
                const float room = roomTempC();
                const float t = ( cal - k * room ) / ( 1.0f - k );
                tempC[i] = t;
                lastGoodTempC[i] = t;
                tempUpdatedMs[i] = now - age;
            } else {
                long shownAge = (long)age;
                if( age == UINT32_MAX )
                    shownAge = -1; // the reader didn't send an age
                snprintf( tempWhy[i], sizeof( tempWhy[i] ), "reader: %s, age %ld ms", status, shownAge );

                // An ADC error is the reader restarting its ADC after a missed
                // conversion, which clears within a scan or two. Ride through it on
                // the last good reading, the same as a lost packet: remoteTempTask()
                // still turns it into NAN once that reading is TEMP_STALE_MS old.
                // An open or shorted thermistor is a real fault and goes NAN at once.
                bool keepLastReading = false;
                if( strcmp( status, "adc_error" ) == 0 )
                    keepLastReading = true;
                if( strcmp( status, "nodata" ) == 0 )
                    keepLastReading = true;

                // there has to be a last reading, and it can't be too old
                if( tempUpdatedMs[i] == 0 )
                    keepLastReading = false;
                if( now - tempUpdatedMs[i] > TEMP_STALE_MS )
                    keepLastReading = false;

                if( !keepLastReading )
                    tempC[i] = NAN;
            }
        }
    }

    return true;
}

// true when every mapped channel has had at least one good reading
bool allTempsSeen() {
    for( int i = 0; i < numChannels; i++ )
        if( SENSOR_MAP[i].reader >= 0 && tempUpdatedMs[i] == 0 )
            return false;
    return true;
}

/******************/
/* FreeRTOS tasks */
/******************/

// ==================================================
// Radiator fans (fan-controller-4ch)
// ==================================================
//
// The four radiator fans are run by the 4 channel fan-controller
// (https://github.com/swalker2600/fan-controller-4ch). It has its own web page
// and serves {"fans":[{"rpm":..,"duty":..},..]} at http://<fan controller>/status.
// fanTask() polls it every FAN_POLL_MS so the web portal's diagram can show
// the fan speeds. This is display only; nothing here sets the fan speeds.
//
// Fans 1 and 2 (channels 0, 1) are on radiator 1, fans 3 and 4 (2, 3) on
// radiator 2.
//
// The fan controller's static IP address. Leave it "" to turn the polling off.

const char *FAN_HOST = "192.168.8.53";

const int NUM_FANS = 4;
const uint32_t FAN_POLL_MS = 2000;
const uint16_t FAN_TIMEOUT_MS = 3500; // > the ESP32's 3 s SYN resend
// a reading older than this is shown as missing
const uint32_t FAN_STALE_MS = 10000;

volatile int32_t fanRpm[NUM_FANS] = { -1, -1, -1, -1 }; // -1 = unknown
volatile int16_t fanDuty[NUM_FANS] = { -1, -1, -1, -1 };
volatile uint32_t fanUpdatedMs = 0; // millis() of the last good poll, 0 = never
uint32_t fanFailCount = 0;

// Fetch the fan controller's /status into fanRpm[] and fanDuty[].
bool pollFans() {
    const bool logIt = shouldLogFailure( fanFailCount );

    String url = String( "http://" ) + FAN_HOST + "/status";
    String body;
    uint32_t ms;
    bool retried;

    const int code = httpGetRetry( url, FAN_TIMEOUT_MS, body, ms, retried );
    if( code != HTTP_CODE_OK ) {
        if( logIt )
            rlog.printf( "fans %s: GET failed after %lums%s: %d %s\n", FAN_HOST, (unsigned long)ms, retried ? " and a retry" : "", code,
                         httpErrorText( code, ms, FAN_TIMEOUT_MS ).c_str() );
        return false;
    }

    StaticJsonDocument<128> filter;
    filter["fans"][0]["rpm"] = true;
    filter["fans"][0]["duty"] = true;

    StaticJsonDocument<512> doc;
    DeserializationError err = deserializeJson( doc, body, DeserializationOption::Filter( filter ) );
    JsonArray fans = doc["fans"].as<JsonArray>();

    if( err || fans.size() == 0 ) {
        if( logIt )
            rlog.printf( "fans %s: bad reply (%u bytes): %s\n", FAN_HOST, body.length(), err ? err.c_str() : "no fans" );
        return false;
    }

    int i = 0;
    for( JsonObject f : fans ) {
        if( i >= NUM_FANS )
            break;
        fanRpm[i] = f["rpm"] | -1L;
        fanDuty[i] = f["duty"] | -1;
        i++;
    }
    fanUpdatedMs = millis();

    return true;
}

void testFanRestoreService(); // coolerTests.h

void fanTask( void *param ) {
    (void)param;

    for( ;; ) {
        if( WiFi.status() == WL_CONNECTED ) {
            if( pollFans() ) {
                if( fanFailCount >= 3 )
                    rlog.printf( "fans %s is back\n", FAN_HOST );
                fanFailCount = 0;
                testFanRestoreService();
            } else if( ++fanFailCount == 3 ) {
                rlog.printf( "fans %s is not answering\n", FAN_HOST );
            }
        }
        vTaskDelay( pdMS_TO_TICKS( FAN_POLL_MS ) );
    }
}

void setupFanTask() {
    if( FAN_HOST[0] == '\0' ) {
        rlog.println( "FAN_HOST not set, not polling the fan controller" );
        return;
    }

    if( xTaskCreate( fanTask, "fanTask", 6144, nullptr, 1, nullptr ) != pdPASS )
        rlog.println( "Could not create fan task" );
}

// ==================================================
// Power meter (power-meter)
// ==================================================
//
// The Peltier supply goes through the Wi-Fi power meter
// (https://github.com/swalker2600/power-meter), which serves
// {"voltage":..,"current":..,"power":..,..} at http://<meter>/api/power.
// powerTask() polls it every POWER_POLL_MS for the web portal's diagram.
// Display only. Leave POWER_HOST "" to turn the polling off.

const char *POWER_HOST = "192.168.8.54";

const uint32_t POWER_POLL_MS = 2000;
const uint16_t POWER_TIMEOUT_MS = 3500; // > the ESP32's 3 s SYN resend
// a reading older than this is shown as missing
const uint32_t POWER_STALE_MS = 10000;

volatile float powerVolts = NAN;
volatile float powerAmps = NAN;
volatile float powerWatts = NAN;
volatile uint32_t powerUpdatedMs = 0; // millis() of the last good poll, 0 = never
uint32_t powerFailCount = 0;
// why the last poll failed, shown on the web page ("" after a good poll)
char powerError[48] = "";

// Fetch the power meter's /api/power into powerVolts, powerAmps and powerWatts.
bool pollPower() {
    const bool logIt = shouldLogFailure( powerFailCount );

    String url = String( "http://" ) + POWER_HOST + "/api/power";
    String body;
    uint32_t ms;
    bool retried;

    const int code = httpGetRetry( url, POWER_TIMEOUT_MS, body, ms, retried );
    if( code != HTTP_CODE_OK ) {
        const String why = httpErrorText( code, ms, POWER_TIMEOUT_MS );
        if( logIt )
            rlog.printf( "power %s: GET failed after %lums%s: %d %s\n", POWER_HOST, (unsigned long)ms, retried ? " and a retry" : "", code, why.c_str() );
        if( code == 404 )
            snprintf( powerError, sizeof( powerError ), "no /api/power (reflash meter)" );
        else
            snprintf( powerError, sizeof( powerError ), "%s", why.c_str() );
        return false;
    }

    StaticJsonDocument<256> doc;
    DeserializationError err = deserializeJson( doc, body );

    if( err || doc["voltage"].isNull() || doc["current"].isNull() ) {
        if( logIt )
            rlog.printf( "power %s: bad reply (%u bytes): %s\n", POWER_HOST, body.length(), err ? err.c_str() : "no readings" );
        snprintf( powerError, sizeof( powerError ), "bad reply" );
        return false;
    }

    powerVolts = doc["voltage"].as<float>();
    powerAmps = doc["current"].as<float>();
    powerWatts = doc["power"] | ( powerVolts * powerAmps );
    powerUpdatedMs = millis();
    powerError[0] = '\0';

    return true;
}

void powerTask( void *param ) {
    (void)param;

    for( ;; ) {
        if( WiFi.status() == WL_CONNECTED ) {
            if( pollPower() ) {
                if( powerFailCount >= 3 )
                    rlog.printf( "power %s is back\n", POWER_HOST );
                powerFailCount = 0;
            } else if( ++powerFailCount == 3 ) {
                rlog.printf( "power %s is not answering\n", POWER_HOST );
            }
        }
        vTaskDelay( pdMS_TO_TICKS( POWER_POLL_MS ) );
    }
}

void setupPowerTask() {
    if( POWER_HOST[0] == '\0' ) {
        rlog.println( "POWER_HOST not set, not polling the power meter" );
        return;
    }

    if( xTaskCreate( powerTask, "powerTask", 6144, nullptr, 1, nullptr ) != pdPASS )
        rlog.println( "Could not create power task" );
}

// ==================================================
// Remote power switch (pwm-switcher)
// ==================================================
//
// The coolers are switched by a pwm-switcher board on the network
// (https://github.com/swalker2600/pwm-switcher): a D1 mini with five
// IRLB8721 MOSFETs that does its own hardware PWM at 1 kHz. This firmware
// no longer switches any pins itself. switchTask() works out the duty for
// each cooler (curDutyPercent, or 0 if the cooler is disabled) and sends it
// with one request, http://<switcher>/api/set?d0=..&d1=..
//
// The settings are sent again whenever they change, and every
// SWITCHER_REFRESH_MS even when they don't. Set FAILSAFE_TIMEOUT_S on the
// switcher to a few times that (10 s is good), so the switcher turns the
// coolers off by itself if this controller crashes or the Wi-Fi drops. The
// controller can't turn anything off when it can't reach the switcher.

// buck-switcher (https://github.com/swalker2600/buck-switcher): the same API
// as pwm-switcher, but each output is smooth DC at about duty x supply, so the
// duty sets the Peltier voltage and the regulator isn't needed.
const char *SWITCHER_HOST = "192.168.8.56";

// resend the settings at least this often, as a keepalive for the switcher's failsafe
const uint32_t SWITCHER_REFRESH_MS = 2000;

// HTTP connect and read timeout. The switcher answers in a few ms on a good link.
const uint16_t SWITCHER_TIMEOUT_MS = 1500;

// how long to wait before trying again after a failed request
const uint32_t SWITCHER_RETRY_MS = 1000;

// Maximum time between checks of isDisabled(). Choose this to suit your safety needs.
const uint32_t maxSafetyPollMs = 500;

// set by handleControl() once the engines and safetyCheck() have run. Until
// then switchTask() sends 0 % to every cooler.
volatile bool controlStarted = false;

bool disableChannel[NUM_COOLERS] = {};

bool isDisabled( int chan ) {

    // check for saftyCheck disable
    // these will timeout and self reset
    if( disableChannel[chan] )
        return true;

    // check for manual disable (gem menu disable options)
    // manual disables do not timeout and persist across power cycles

    if( chan >= 0 && chan < NUM_COOLERS && disableChan[chan] )
        return true;

    return false;
}

uint32_t switcherFailCount = 0;

// Send one duty per cooler to the switcher. On success, copies what the
// switcher reports back into dutySetting[] and powerSetting[] and returns true.
bool sendSwitcher( const float *duty ) {
    // log the first few failures in a row, then every 30th
    const bool logIt = shouldLogFailure( switcherFailCount );

    String url = String( "http://" ) + SWITCHER_HOST + "/api/set?";
    for( int i = 0; i < NUM_COOLERS; i++ ) {
        char part[20];
        snprintf( part, sizeof( part ), "%sd%d=%.2f", i ? "&" : "", SWITCHER_CH[i], duty[i] );
        url += part;
    }
    for( const int ch : SWITCHER_SPARE_CH ) {
        char part[20];
        snprintf( part, sizeof( part ), "&d%d=0", ch );
        url += part;
    }

    // A dropped connection fails fast and is retried at once; a timeout is
    // retried by switchTask() SWITCHER_RETRY_MS later. Setting the same duties
    // twice is harmless.
    String body;
    uint32_t ms;
    bool retried;
    const int code = httpGetRetry( url, SWITCHER_TIMEOUT_MS, body, ms, retried );
    if( code != HTTP_CODE_OK ) {
        if( logIt )
            rlog.printf( "switcher %s: set failed after %lums%s: %d %s\n", SWITCHER_HOST, (unsigned long)ms, retried ? " and a retry" : "", code,
                         httpErrorText( code, ms, SWITCHER_TIMEOUT_MS ).c_str() );
        return false;
    }

    // the reply is the same JSON as /api/state, only keep the duties
    StaticJsonDocument<128> filter;
    filter["channels"][0]["ch"] = true;
    filter["channels"][0]["duty"] = true;
    filter["box_temp_c"] = true;

    StaticJsonDocument<768> doc;
    DeserializationError err = deserializeJson( doc, body, DeserializationOption::Filter( filter ) );

    if( err || doc["channels"].as<JsonArray>().size() == 0 ) {
        if( logIt )
            rlog.printf( "switcher %s: bad reply (%u bytes): %s\n", SWITCHER_HOST, body.length(), err ? err.c_str() : "no channels" );
        return false;
    }

    bool changed = false;

    if( doc["box_temp_c"].is<float>() ) {
        switcherTempC = doc["box_temp_c"].as<float>();
        switcherTempMs = millis();
    } else {
        switcherTempC = NAN;
    }

    for( JsonObject c : doc["channels"].as<JsonArray>() ) {
        const int ch = c["ch"] | -1;
        const float d = c["duty"] | -1.0f;

        for( int i = 0; i < NUM_COOLERS; i++ ) {
            if( SWITCHER_CH[i] != ch || d < 0.0f )
                continue;

            if( fabsf( d - duty[i] ) > 0.01f )
                rlog.printf( "switcher %s: C%d asked for %.2f%%, switcher has %.2f%%\n", SWITCHER_HOST, i + 1, duty[i], d );

            if( ( d > 0.0f ) != powerSetting[i] || d != dutySetting[i] )
                changed = true;

            dutySetting[i] = d;
            powerSetting[i] = d > 0.0f;
        }
    }

    if( changed )
        notifyHeaderTask();

    return true;
}

float switcherDuty( float duty ); // voltage control, see the supply voltage regulator section
void notifySwitchTask();

/*
switchTask sends the cooler duties to the pwm-switcher.
Relies on external variables:
    curDutyPercent, controlStarted, switchMutex, isDisabled(), and rlog.
*/
void switchTask( void *parameter ) {
    float target[NUM_COOLERS] = {};
    float lastSent[NUM_COOLERS];
    uint32_t lastSendMs = 0;
    bool haveSent = false;

    for( ;; ) {
        uint32_t waitMs = maxSafetyPollMs;

        if( xSemaphoreTake( switchMutex, pdMS_TO_TICKS( 20 ) ) == pdTRUE ) {
            for( int i = 0; i < NUM_COOLERS; i++ ) {
                target[i] = 0.0f; // off, unless every check below passes

                if( !controlStarted )
                    continue;
                if( isDisabled( i ) )
                    continue;
                if( !isfinite( curDutyPercent ) )
                    continue;

                const float duty = constrain( curDutyPercent, 0.0f, 100.0f );
                target[i] = switcherDuty( duty );
            }
            xSemaphoreGive( switchMutex );

            bool differs = !haveSent;
            for( int i = 0; i < NUM_COOLERS && !differs; i++ )
                differs = fabsf( target[i] - lastSent[i] ) >= 0.005f;

            if( differs || !switcherOk || millis() - lastSendMs >= SWITCHER_REFRESH_MS ) {
                if( WiFi.status() != WL_CONNECTED ) {
                    if( switcherOk )
                        rlog.println( "switcher: Wi-Fi down, can't reach the switcher" );
                    switcherOk = false;
                    waitMs = SWITCHER_RETRY_MS;
                } else if( sendSwitcher( target ) ) {
                    if( switcherFailCount >= 3 )
                        rlog.printf( "switcher %s is back\n", SWITCHER_HOST );
                    switcherFailCount = 0;
                    if( !switcherOk )
                        notifyHeaderTask();
                    switcherOk = true;
                    memcpy( lastSent, target, sizeof( lastSent ) );
                    haveSent = true;
                    lastSendMs = millis();
                } else {
                    if( ++switcherFailCount == 3 )
                        rlog.printf( "switcher %s is not answering\n", SWITCHER_HOST );
                    if( switcherOk )
                        notifyHeaderTask();
                    switcherOk = false;
                    waitMs = SWITCHER_RETRY_MS;
                }
            }
        } else {
            rlog.println( "switchTask: took too long to get switchMutex" );
        }

        // Wakes on timeout or when notifySwitchTask() is called.
        ulTaskNotifyTake( pdTRUE, pdMS_TO_TICKS( waitMs ) );
    }
}

// The task handle lets code that changes duty or disabled state wake the task early.
TaskHandle_t switchTaskHandle = nullptr;

void setupSwitchTask() {
    BaseType_t result = xTaskCreate( switchTask, "switchTask",
                                     8192, // stack size, HTTPClient and JSON need room
                                     nullptr,
                                     2, // task priority
                                     &switchTaskHandle );

    if( result != pdPASS ) {
        switchTaskHandle = nullptr;
        rlog.println( "Failed to create switchTask" );
    }
}

// Call this after changing curDutyPercent or a switch's disabled state.
void notifySwitchTask() {
    if( switchTaskHandle != nullptr )
        xTaskNotifyGive( switchTaskHandle );
}

// ==================================================
// Supply voltage regulator (vreg-modbus)
// ==================================================
//
// Optional. The Peltier supply can go through a ZK-6522 buck regulator,
// reached over Wi-Fi through the vreg-modbus bridge
// (https://github.com/swalker2600/vreg-modbus), which serves the readings at
// http://<bridge>/api/state and takes /api/set?v=<volts>.
//
// Why: a Peltier pumps heat in proportion to its current but heats itself
// with the square of it. PWM at duty d from a supply V gives the same average
// current as a steady d*V, but with more self heating. So for the same
// cooling it's better to run a lower voltage at nearly 100 % duty than a high
// voltage at partial duty.
//
// What vregTask() does, every VREG_POLL_MS:
//  - reads the regulator, and keeps a slow average of the engine's duty
//    (curDutyPercent, time constant VREG_DUTY_TAU_S)
//  - boost: the tower is more than VREG_BOOST_ERR_C over the set point and
//    the duty is pinned at 100 %: raise the voltage VREG_BOOST_V_PER_S
//  - every VREG_STEP_MS otherwise:
//      average duty >= VREG_DUTY_HIGH and the tower is warm: up VREG_UP_STEP_V
//      average duty <  VREG_DUTY_LOW, the coolers are working (above
//      VREG_DUTY_ACTIVE) and the tower isn't warm: down VREG_DOWN_STEP_V
//      in between: hold
//  - always between VREG_V_MIN and vregVMax, and VREG_HEADROOM_V under the
//    regulator's input voltage
// As the voltage drops, the engine raises the duty to keep the temperature,
// so the duty settles between VREG_DUTY_LOW and VREG_DUTY_HIGH.
//
// It only adjusts while "Auto supply voltage" is ticked on the web page (or "Auto Volt" in the GEM menu), the
// custom or PID engine is running (not while auto-tuning), the tower reading is
// good, and the regulator answers with its output on and no protection trip.
// Otherwise it leaves the voltage alone. It has no safety role: if the bridge
// or regulator doesn't answer, the controller carries on at whatever voltage
// the regulator has. There are no popups or faults for it, only log lines.
// Leave VREG_HOST "" to turn it off.

// "" since 2026-12-24: the buck-switcher sets the voltage with its duty.
// The vreg-modbus bridge was "192.168.8.55".
const char *VREG_HOST = "";

const uint32_t VREG_POLL_MS = 2000;
const uint16_t VREG_TIMEOUT_MS = 1500; // short: the task only waits on itself
const uint32_t VREG_STALE_MS = 10000;  // older readings are shown as missing

// voltage range for the automatic adjustment and voltage control. The top is
// vregVMax, "Max supply voltage" on the web page and in /api/config, saved in
// Preferences; VREG_V_MAX is its default and VREG_V_LIMIT the most it accepts.
const float VREG_V_MIN = 6.0f;
const float VREG_V_MAX = 12.0f;
const float VREG_V_LIMIT = 14.0f;
float vregVMax = VREG_V_MAX;
const float VREG_HEADROOM_V = 1.0f; // stay this far under the input voltage

const float VREG_DUTY_TAU_S = 60.0f;  // duty averaging
const float VREG_DUTY_HIGH = 97.0f;   // average duty above this: needs more volts
const float VREG_DUTY_LOW = 88.0f;    // average duty below this: can do with fewer
const float VREG_DUTY_ACTIVE = 5.0f;  // below this the coolers are idle, don't lower
const float VREG_STEADY_ERR_C = 0.2f; // tower more than this over the set point = warm
const float VREG_BOOST_ERR_C = 1.0f;  // tower this far over, at 100 %: boost
const uint32_t VREG_STEP_MS = 60000;  // time between normal steps (each one is a write to the regulator's memory)
const float VREG_UP_STEP_V = 0.20f;
const float VREG_DOWN_STEP_V = 0.20f;
const float VREG_BOOST_V_PER_S = 0.25f;

extern bool tuning; // set while the PID auto-tune runs

bool vregAuto = true; // "Auto supply voltage" on the web page and "Auto Volt" in the GEM menu, saved in Preferences

// Voltage control: an A/B alternative to PWM. The switcher runs the coolers at
// 100 % and the engine's duty sets the regulator's voltage instead, for the
// same power: d % at vregVMax (or the input headroom limit, if lower) becomes
// vregVMax * sqrt(d / 100) of steady DC. Below VREG_V_MIN the voltage stays
// at VREG_V_MIN and the switcher makes up the rest with PWM. The switcher duty
// is worked out from the regulator's actual setting, so while the voltage is
// still moving the power is never more than the engine asked for.
// Works with every engine except PWM Test, and not while auto-tuning. If the
// regulator stops answering, the switcher goes back to plain PWM.
// "Voltage control" on the web page, "Volt Ctl" in the GEM menu,
// "vregVctl" in /api/config, saved in Preferences. Off by default.
bool vregVctl = false;

// The ZK-6522 saves every voltage setting to its own non-volatile memory
// (checked 2026-12-17: power-cycled with the head unplugged, it came back at
// the last setting), and that memory only takes so many writes. So voltage
// control moves the regulator in coarse steps, on a VREG_VCTL_GRID_V grid at
// or above the voltage the duty needs, and the switcher's PWM trims the rest.
// Up as soon as the duty needs more than the setting gives (at most every
// VREG_VCTL_UP_MS); down only after the duty has needed at least one grid
// step less for VREG_VCTL_DOWN_MS. At a steady duty nothing is written.
const float VREG_VCTL_GRID_V = 0.5f;
const uint32_t VREG_VCTL_UP_MS = 10000;
const uint32_t VREG_VCTL_DOWN_MS = 120000;
uint32_t vregWrites = 0; // voltage settings sent since boot, on /api/vreg
// lifetime writes to the regulator, as counted by the vreg-modbus bridge
volatile long vregFlashWrites = -1;

volatile bool vregSeen = false;      // got at least one good reading
volatile uint32_t vregUpdatedMs = 0; // millis() of the last good poll
volatile float vregVset = NAN, vregIset = NAN, vregVout = NAN, vregIout = NAN;
volatile float vregPower = NAN, vregVin = NAN, vregTemp = NAN;
volatile bool vregOutput = false, vregCC = false;
volatile int vregProtect = 0;
char vregProtectText[24] = "";
char vregError[48] = "";          // why the last poll or set failed
char vregState[48] = "starting";  // what the adjustment is doing, for the web page
volatile float vregDutyAvg = NAN; // averaged engine duty, %
volatile float vregTargetV = NAN; // voltage the adjustment wants
uint32_t vregFailCount = 0;
bool vregNoReply = false;      // the last request got no HTTP reply at all
uint32_t vregNoReplyCount = 0; // requests in a row with no HTTP reply
uint32_t vregNextTryMs = 0;    // millis() of the next poll while backing off
const uint32_t VREG_ABSENT_MIN_MS = 60000;
const uint32_t VREG_ABSENT_MAX_MS = 5 * 60 * 1000;

bool vregFresh() { return isFresh( vregUpdatedMs, VREG_STALE_MS ); }

// Parse a /api/state or /api/set reply into the vreg* readings.
bool vregParse( const String &body ) {
    StaticJsonDocument<1024> doc;
    DeserializationError err = deserializeJson( doc, body );

    if( err ) {
        snprintf( vregError, sizeof( vregError ), "bad reply" );
        return false;
    }
    if( !( doc["ok"] | false ) || doc["vset"].isNull() ) {
        // the bridge answers, the regulator doesn't
        const char *why = doc["error"] | "";
        snprintf( vregError, sizeof( vregError ), "%s", why[0] ? why : "regulator not answering" );
        return false;
    }

    vregVset = doc["vset"] | NAN;
    vregIset = doc["iset"] | NAN;
    vregVout = doc["vout"] | NAN;
    vregIout = doc["iout"] | NAN;
    vregPower = doc["power"] | NAN;
    vregVin = doc["vin"] | NAN;
    vregTemp = doc["temp"] | NAN;
    vregOutput = doc["output"] | false;
    vregCC = doc["cc"] | false;
    vregFlashWrites = doc["flash_writes"] | -1L;
    vregProtect = doc["protect"] | 0;
    snprintf( vregProtectText, sizeof( vregProtectText ), "%s", (const char *)( doc["protect_text"] | "" ) );
    vregUpdatedMs = millis();
    vregSeen = true;
    vregError[0] = '\0';
    return true;
}

// GET a vreg-modbus URL and parse the reply. path starts with "/".
bool vregRequest( const String &path, bool logIt ) {
    String url = String( "http://" ) + VREG_HOST + path;
    String body;
    uint32_t ms;
    bool retried;

    const int code = httpGetRetry( url, VREG_TIMEOUT_MS, body, ms, retried );
    vregNoReply = code < 0;
    // /api/set answers 502 with the state JSON when the regulator didn't take it
    if( code != HTTP_CODE_OK && !( code == 502 && body.length() ) ) {
        const String why = httpErrorText( code, ms, VREG_TIMEOUT_MS );
        if( logIt )
            rlog.printf( "vreg %s: GET %s failed after %lums%s: %d %s\n", VREG_HOST, path.c_str(), (unsigned long)ms, retried ? " and a retry" : "", code,
                         why.c_str() );
        snprintf( vregError, sizeof( vregError ), "%s", why.c_str() );
        return false;
    }

    const bool ok = vregParse( body );
    if( !ok && logIt )
        rlog.printf( "vreg %s: %s: %s\n", VREG_HOST, path.c_str(), vregError );
    if( code == 502 ) {
        snprintf( vregError, sizeof( vregError ), "regulator didn't take the setting" );
        return false;
    }
    return ok;
}

// Highest voltage the automatic adjustments may set.
float vregMaxV() {
    float vmax = constrain( vregVMax, VREG_V_MIN, VREG_V_LIMIT );
    if( isfinite( vregVin ) && vregVin > 0 )
        vmax = min( vmax, vregVin - VREG_HEADROOM_V );
    return max( vmax, VREG_V_MIN );
}

// Why voltage control can't run now, or nullptr when it can.
const char *vctlIdleReason() {
    if( !vregVctl )
        return "off";
    if( VREG_HOST[0] == '\0' )
        return "no regulator set up";
    if( !vregFresh() )
        return "no regulator";
    if( !vregOutput )
        return "regulator output off";
    if( vregProtect != 0 )
        return "regulator protection tripped";
    if( !controlStarted )
        return "control not started";
    if( curEngine == 3 )
        return "not with PWM Test";
    if( tuning )
        return "auto-tuning";
    return nullptr;
}

bool vctlActive() { return vctlIdleReason() == nullptr; }

// Voltage control: the regulator voltage for an engine duty (percent).
float vctlVoltage( float duty ) {
    const float v = vregMaxV() * sqrtf( constrain( duty, 0.0f, 100.0f ) / 100.0f );
    return roundf( constrain( v, VREG_V_MIN, vregMaxV() ) * 100.0f ) / 100.0f;
}

// The duty to send to the switcher for an engine duty. Plain PWM unless
// voltage control is running; then whatever PWM is still needed on top of the
// regulator's present setting for the same power, usually 100 %.
float switcherDuty( float duty ) {
    if( duty <= 0.0f || !vctlActive() )
        return duty;
    const float vset = vregVset;
    if( !isfinite( vset ) || vset <= 0.1f )
        return duty;
    const float vref = vregMaxV();
    const float d = duty * ( vref * vref ) / ( vset * vset );
    return d >= 99.5f ? 100.0f : roundf( constrain( d, 0.0f, 100.0f ) * 100.0f ) / 100.0f;
}

// Why the adjustment can't run now, or nullptr when it can.
const char *vregIdleReason( float err ) {
    if( !vregAuto )
        return "auto off";
    if( !vregFresh() )
        return "no regulator";
    if( !vregOutput )
        return "regulator output off";
    if( vregProtect != 0 )
        return "regulator protection tripped";
    if( !controlStarted )
        return "control not started";
    if( curEngine != 0 && curEngine != 2 )
        return "only with the custom or PID engine";
    if( tuning )
        return "auto-tuning";
    if( !isfinite( err ) )
        return "no tower temperature";
    return nullptr;
}

void vregTask( void *param ) {
    (void)param;
    uint32_t lastStepMs = millis();
    uint32_t lastPollMs = millis();
    const char *lastReason = "";
    const char *lastVctlReason = "off";
    uint32_t vctlLastWriteMs = 0;
    uint32_t vctlLowSinceMs = 0; // since when the duty has needed less than the setting
    uint32_t autoLastWriteMs = 0;

    for( ;; ) {
        vTaskDelay( pdMS_TO_TICKS( VREG_POLL_MS ) );
        const uint32_t now = millis();
        const float dt = ( now - lastPollMs ) / 1000.0f;
        lastPollMs = now;

        // average the duty whether or not the regulator answers
        float duty = 0.0f;
        if( controlStarted )
            duty = curDutyPercent;
        if( !isfinite( duty ) )
            duty = 0.0f;

        const float a = constrain( dt / VREG_DUTY_TAU_S, 0.0f, 1.0f );
        if( isfinite( vregDutyAvg ) )
            vregDutyAvg = vregDutyAvg + a * ( duty - vregDutyAvg );
        else
            vregDutyAvg = duty; // first pass

        if( WiFi.status() != WL_CONNECTED )
            continue;

        // Polling an address nobody answers makes the controller's Wi-Fi
        // drop out about once a minute (every board times out until the
        // network watchdog reconnects). So once the bridge has stopped
        // answering, try it only every VREG_ABSENT_MIN_MS, doubling up to
        // VREG_ABSENT_MAX_MS, until it answers again.
        if( (int32_t)( now - vregNextTryMs ) >= 0 ) {
            const bool logIt = shouldLogFailure( vregFailCount );
            if( vregRequest( "/api/state", logIt ) ) {
                if( vregFailCount >= 3 )
                    rlog.printf( "vreg %s is back\n", VREG_HOST );
                vregFailCount = 0;
                vregNoReplyCount = 0;
                vregNextTryMs = now;
            } else {
                if( ++vregFailCount == 3 )
                    rlog.printf( "vreg %s is not answering\n", VREG_HOST );
                if( vregNoReply ) {
                    vregNoReplyCount++;
                    if( vregNoReplyCount >= 3 ) {
                        // double the wait for each miss after the third, at most 3 times
                        uint32_t doublings = vregNoReplyCount - 3;
                        if( doublings > 3 )
                            doublings = 3;

                        uint32_t backoff = VREG_ABSENT_MIN_MS << doublings;
                        if( backoff > VREG_ABSENT_MAX_MS )
                            backoff = VREG_ABSENT_MAX_MS;

                        if( vregNoReplyCount == 3 )
                            rlog.printf( "vreg %s: no reply, trying again every %lus or more\n", VREG_HOST, (unsigned long)( backoff / 1000 ) );
                        vregNextTryMs = now + backoff;
                    }
                } else {
                    vregNoReplyCount = 0; // the bridge answered, only the regulator didn't
                }
            }
        }

        // voltage control replaces the duty-based adjustment while it runs
        const char *vctlWhy = vctlIdleReason();
        if( vregVctl && vctlWhy != lastVctlReason ) {
            if( vctlWhy )
                rlog.printf( "vreg: voltage control waiting: %s\n", vctlWhy );
            else
                rlog.println( "vreg: voltage control running" );
            lastVctlReason = vctlWhy;
            notifySwitchTask(); // switch between plain PWM and 100 %
        } else if( !vregVctl && lastVctlReason == nullptr ) {
            rlog.println( "vreg: voltage control off" );
            lastVctlReason = "off";
            notifySwitchTask();
        }
        if( !vctlWhy ) {
            const float need = vctlVoltage( duty ); // exact voltage for this duty at 100 %
            const float vset = vregVset;
            // next grid point at or above what's needed, never over the limit
            float target = min( ceilf( need / VREG_VCTL_GRID_V - 0.001f ) * VREG_VCTL_GRID_V, vregMaxV() );
            target = roundf( max( target, VREG_V_MIN ) * 100.0f ) / 100.0f;
            vregTargetV = target;

            bool write = false;
            if( duty <= 0.0f || fabsf( target - vset ) < 0.01f ) {
                vctlLowSinceMs = 0;
            } else if( target > vset ) {
                vctlLowSinceMs = 0;
                if( vctlLastWriteMs == 0 )
                    write = true; // nothing sent yet
                if( now - vctlLastWriteMs >= VREG_VCTL_UP_MS )
                    write = true;
            } else {
                if( vctlLowSinceMs == 0 )
                    vctlLowSinceMs = now;
                write = now - vctlLowSinceMs >= VREG_VCTL_DOWN_MS;
            }
            if( write ) {
                char path[32];
                snprintf( path, sizeof( path ), "/api/set?v=%.2f", target );
                if( vregRequest( path, false ) ) {
                    vregWrites++;
                    rlog.printf( "vreg: voltage control %.2f V (duty %.1f%% needs %.2f V)\n", target, duty, need );
                    notifySwitchTask(); // the switcher duty follows the new setting
                }
                vctlLastWriteMs = now;
                vctlLowSinceMs = 0;
            }
            snprintf( vregState, sizeof( vregState ), "voltage control %.2f V", (float)vregVset );
            lastReason = "voltage control";
            lastStepMs = now;
            continue;
        }

        const float tower = tempC[CH_TOWER];
        const float err = tower - setPointT;
        const char *why = vregIdleReason( err );

        if( why ) {
            if( strcmp( why, lastReason ) != 0 )
                rlog.printf( "vreg: not adjusting: %s\n", why );
            lastReason = why;
            snprintf( vregState, sizeof( vregState ), "idle: %s", why );
            vregTargetV = NAN; // start again from the regulator's setting
            lastStepMs = now;
            continue;
        }
        if( lastReason[0] ) {
            rlog.printf( "vreg: adjusting, regulator at %.2f V\n", (float)vregVset );
            lastReason = "";
        }

        const float vmax = vregMaxV();

        if( strncmp( vregState, "idle", 4 ) == 0 || strcmp( vregState, "starting" ) == 0 )
            snprintf( vregState, sizeof( vregState ), "holding" );

        float target = isfinite( vregTargetV ) ? vregTargetV : vregVset;
        const char *step = nullptr; // set when this pass decides something
        bool boosting = false;
        bool raising = false;
        bool lowering = false;

        if( err > VREG_BOOST_ERR_C && duty >= 99.0f ) {
            target += VREG_BOOST_V_PER_S * dt;
            step = "boost";
            boosting = true;
            lastStepMs = now;
        } else if( now - lastStepMs >= VREG_STEP_MS ) {
            lastStepMs = now;
            const float avg = vregDutyAvg;
            if( avg >= VREG_DUTY_HIGH && err > VREG_STEADY_ERR_C ) {
                target += VREG_UP_STEP_V;
                step = "raising";
                raising = true;
            } else if( avg < VREG_DUTY_LOW && avg > VREG_DUTY_ACTIVE && err < VREG_STEADY_ERR_C ) {
                target -= VREG_DOWN_STEP_V;
                step = "lowering";
                lowering = true;
            } else {
                step = "holding";
            }
        }

        target = roundf( constrain( target, VREG_V_MIN, vmax ) * 100.0f ) / 100.0f;
        vregTargetV = target;

        if( step ) {
            snprintf( vregState, sizeof( vregState ), "%s", step );

            const bool goingUp = boosting || raising;
            if( goingUp && target >= vmax )
                snprintf( vregState, sizeof( vregState ), "at max %.2f V", vmax );
            if( lowering && target <= VREG_V_MIN )
                snprintf( vregState, sizeof( vregState ), "at min %.2f V", VREG_V_MIN );
        }

        // a boost moves the target every poll; send it at most every VREG_STEP_MS
        bool boostWait = false;
        if( boosting ) {
            const uint32_t sinceWriteMs = now - autoLastWriteMs;
            if( sinceWriteMs < VREG_STEP_MS )
                boostWait = true;
        }

        if( fabsf( target - vregVset ) >= 0.01f && !boostWait ) {
            char path[32];
            snprintf( path, sizeof( path ), "/api/set?v=%.2f", target );
            autoLastWriteMs = now;
            if( vregRequest( path, true ) ) {
                vregWrites++;
                rlog.printf( "vreg: %s to %.2f V (duty avg %.1f%%, tower %+.2f C from set point)\n", vregState, target, (float)vregDutyAvg, err );
            }
        }
    }
}

void setupVregTask() {
    if( VREG_HOST[0] == '\0' ) {
        rlog.println( "VREG_HOST not set, no supply voltage regulator" );
        snprintf( vregState, sizeof( vregState ), "not set up" );
        return;
    }

    if( xTaskCreate( vregTask, "vregTask", 6144, nullptr, 1, nullptr ) != pdPASS )
        rlog.println( "Could not create vreg task" );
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
// Polls the thermistor readers once a second, then feeds the graphs.
void remoteTempTask( void *param ) {
    (void)param;

    for( ;; ) {
        const unsigned long start = millis();
        remoteTempBeatMs = start;

        if( WiFi.status() == WL_CONNECTED ) {
            for( int r = 0; r < numReaders; r++ ) {
                remoteTempStep = "polling a reader";
                if( pollReader( r ) ) {
                    if( readerFailCount[r] >= 3 )
                        rlog.printf( "reader %s is back\n", READER_HOSTS[r] );
                    readerFailCount[r] = 0;
                } else if( ++readerFailCount[r] == 3 ) {
                    rlog.printf( "reader %s is not answering\n", READER_HOSTS[r] );
                }
            }
        }

        // anything we haven't heard about recently is invalid
        remoteTempStep = "stale check";
        const uint32_t now = millis();
        static bool wasNan[numChannels];
        for( int i = 0; i < numChannels; i++ ) {
            if( SENSOR_MAP[i].reader < 0 ) {
                tempC[i] = NAN;
                snprintf( tempWhy[i], sizeof( tempWhy[i] ), "no sensor" );
            } else if( tempUpdatedMs[i] == 0 ) {
                tempC[i] = NAN;
                snprintf( tempWhy[i], sizeof( tempWhy[i] ), "no reading yet" );
            } else if( now - tempUpdatedMs[i] > TEMP_STALE_MS ) {
                tempC[i] = NAN;
                snprintf( tempWhy[i], sizeof( tempWhy[i] ), "stale, %lu ms old", (unsigned long)( now - tempUpdatedMs[i] ) );
            }

            // log each change between a reading and NAN, so the log shows when and why
            const bool isNan = !std::isfinite( tempC[i] );
            if( isNan && !wasNan[i] && tempUpdatedMs[i] != 0 )
                rlog.printf( "T%d %s is NAN: %s\n", i, channelName( i ), tempWhy[i] );
            else if( !isNan && wasNan[i] && tempUpdatedMs[i] != 0 )
                rlog.printf( "T%d %s is back: %.2f\n", i, channelName( i ), tempC[i] );
            wasNan[i] = isNan;
        }

        remoteTempStep = "slopes";
        for( int i = 0; i < numChannels; i++ )
            slopeAdd( i, tempUpdatedMs[i], tempC[i] );

        // The graphs can't hold NAN, so a missing reading repeats the last good
        // one there. The control and safety code still see NAN in tempC[].
        if( !tempsReady && allTempsSeen() )
            tempsReady = true;

        remoteTempStep = "graph buffers";
        if( tempsReady ) {
            for( int i = 0; i < numChannels; i++ ) {
                if( tempUpdatedMs[i] != 0 )
                    rbufCycle( rbg[i], lastGoodTempC[i] );
            }
        }

        // keep a steady 1 second update
        const unsigned long usedMs = millis() - start;
        if( usedMs >= 1000 )
            rlog.printf( "remoteTempTask: took %lums to poll the readers (RSSI %d, internal RAM free %u, min %u, largest %u)\n", usedMs, WiFi.RSSI(),
                         (unsigned)heap_caps_get_free_size( MALLOC_CAP_INTERNAL ), (unsigned)heap_caps_get_minimum_free_size( MALLOC_CAP_INTERNAL ),
                         (unsigned)heap_caps_get_largest_free_block( MALLOC_CAP_INTERNAL ) );

        remoteTempStep = "waiting";
        vTaskDelay( pdMS_TO_TICKS( constrain( 1000 - (long)usedMs, 1L, 1000L ) ) );
    }
}

TaskHandle_t remoteTempTaskHandle = nullptr;

void setupRemoteTempTask() {
    BaseType_t ok = xTaskCreate( remoteTempTask, "Remote temps",
                                 8192,                 // stack size
                                 nullptr,              // Task parameter
                                 1,                    // lowest priority
                                 &remoteTempTaskHandle // Task handle
    );

    if( ok != pdPASS ) {
        rlog.println( "Could not create remote temperature task" );
    }
}
// handles the TFT display output

bool testScreenOn();           // coolerTests.h
void drawTestScreen();         // coolerTests.h
uint32_t testScreenPeriodMs(); // coolerTests.h

void graphTask( void *parameter ) {
    for( ;; ) {
        unsigned long start = millis();

        // a calibration test's status and results replace the graphs
        if( testScreenOn() ) {
            if( xSemaphoreTake( displayMutex, pdMS_TO_TICKS( 200 ) ) == pdTRUE ) {
                drawTestScreen();
                xSemaphoreGive( displayMutex );
            }
            needClear = true;
            vTaskDelay( pdMS_TO_TICKS( testScreenPeriodMs() ) );
            continue;
        }

        if( enableGraph ) {
            const int16_t headerHeight = 20;
            const int16_t xSpacing = 120;
            const int16_t ySpacing = ( TFT_HEIGHT - headerHeight ) / 4;
            const int16_t graphHeight = ySpacing - 2;
            const int16_t graphWidth = xSpacing - 4;

            // -1 == all channels
            if( curChannel == -1 ) {
                if( xSemaphoreTake( displayMutex, pdMS_TO_TICKS( 200 ) ) == pdTRUE ) {
                    // T0-T3 in the left column, T4-T7 in the right
                    for( int chan = 0; chan < 4; chan++ )
                        drawGraph( tft, chan, 1, ySpacing * chan + headerHeight, graphWidth, graphHeight, channelColor( chan ) );

                    for( int chan = 0; chan < 4; chan++ )
                        drawGraph( tft, chan + 4, 1 + xSpacing, ySpacing * chan + headerHeight, graphWidth, graphHeight, channelColor( chan + 4 ) );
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
    int x, y, chan;
    char buf[64];
    float temp;
    static unsigned long lastLog;
    unsigned long now = millis();

    const bool logNow = now - lastLog > 10000;

    if( logNow )
        Serial.println( "====== Temperatures =======\n" );

    for( chan = 0; chan < numChannels; chan++ ) {
        x = 0;
        y = chan * 22;

        temp = tempC[chan];

        // C per minute over the last minute, the same as the web page shows
        const float chanSlope = slopePerMin( chan );

        if( isfinite( temp ) && isfinite( chanSlope ) )
            snprintf( buf, 64, "%-2s %6.3fC %6.3fC ", channelName( chan ), temp, chanSlope );
        else if( isfinite( temp ) )
            snprintf( buf, 64, "%-2s %6.3fC  --     ", channelName( chan ), temp );
        else
            snprintf( buf, 64, "%-2s  ---.---C          ", channelName( chan ) );

        clearPrint( tft,
                    buf, // text string
                    10 + x, 20 + y,
                    channelColor( chan ), // fg color
                    BLACK,                // bg color
                    2,                    // text size
                    2                     // padding
        );

        if( logNow )
            Serial.printf( "%s Slope: %9.6fC/M\n", buf, chanSlope );
    }

    if( logNow ) {
        Serial.println();
        Serial.printf( "Peltier cold out - hot out (T1 - T5): %7.3f\n", tempC[CH_COLD_OUT] - tempC[CH_HOT_OUT] );
        Serial.printf( "\nTower 60 Second Slope: %0.6f C/M  duty: %6.3f%%\n", slopePerMin( CH_TOWER ), curDutyPercent );
        Serial.println( "=====\n" );

        lastLog = now;
    }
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

Updates over Wi-Fi need two app slots, so on 2026-12-25 the 3 MB factory
partition was split into app0 and app1, 1.5 MB each. Everything else stayed
where it was, so the settings and saved graphs survive the change.

# Name,     Type, SubType, Offset,   Size,      Flags
nvs,        data, nvs,     0x9000,   0x5000,
otadata,    data, ota,     0xE000,   0x2000,
app0,       app,  ota_0,   0x10000,  0x180000,
app1,       app,  ota_1,   0x190000, 0x180000,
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

    setPointT = readFloat( "setPointT", setPointT );
    setPointM = readFloat( "setPointM", setPointM );
    waterMark = readFloat( "waterMark", waterMark );

    kP = readFloat( "kP", kP );
    kI = readFloat( "kI", kI );
    kD = readFloat( "kD", kD );
    kBias = readFloat( "kBias", kBias );
    curDutyPercent = readFloat( "curDutyPercent", curDutyPercent );
    if( !isfinite( curDutyPercent ) )
        curDutyPercent = 0; // never start from a saved NAN

    curEngine = readFloat( "Engine", curEngine );

    autoZoom = readBool( "autoZoom", autoZoom );
    curChannel = readInt( "curChannel", curChannel );
    curScale = readInt( "curScale", curScale );
    enableGraph = readBool( "enableGraph", enableGraph );
    vregAuto = readBool( "vregAuto", vregAuto );
    vregVctl = readBool( "vregVctl", vregVctl );
    vregVMax = readFloat( "vregVMax", vregVMax );
    if( !isfinite( vregVMax ) )
        vregVMax = VREG_V_MAX;
    vregVMax = constrain( vregVMax, VREG_V_MIN, VREG_V_LIMIT );
    pidLog = readBool( "pidLog", pidLog );

    if( curChannel < -1 || curChannel >= numChannels )
        curChannel = -1;
    graphAll = ( curChannel == -1 );

    for( int i = 0; i < NUM_COOLERS; i++ ) {
        char key[12];

        //       snprintf(key, sizeof(key), "power%d", i);
        //       powerSetting[i] = readBool(key, powerSetting[i]);

        snprintf( key, sizeof( key ), "disable%d", i );
        disableChan[i] = readBool( key, false );
    }

    prefs.end();
}

// coolerTests.h: the user's own settings while a test holds the controls
bool testHeldSettings( int &engine, float &duty, bool &vAuto, bool &vVctl, bool *disable );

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

    // while a test runs, save the settings it will put back, not its own
    int sEngine = curEngine;
    float sDuty = curDutyPercent;
    bool sVregAuto = vregAuto, sVregVctl = vregVctl;
    bool sDisable[NUM_COOLERS];
    for( int i = 0; i < NUM_COOLERS; i++ )
        sDisable[i] = disableChan[i];
    testHeldSettings( sEngine, sDuty, sVregAuto, sVregVctl, sDisable );

    writeFloat( "setPointT", setPointT );
    writeFloat( "setPointM", setPointM );
    writeFloat( "waterMark", waterMark );

    writeFloat( "kP", kP );
    writeFloat( "kI", kI );
    writeFloat( "kD", kD );
    writeFloat( "kBias", kBias );
    writeFloat( "curDutyPercent", sDuty );
    writeFloat( "Engine", sEngine );

    writeBool( "autoZoom", autoZoom );
    writeInt( "curChannel", curChannel );
    writeInt( "curScale", curScale );
    writeBool( "enableGraph", enableGraph );
    writeBool( "vregAuto", sVregAuto );
    writeBool( "vregVctl", sVregVctl );
    writeFloat( "vregVMax", vregVMax );
    writeBool( "pidLog", pidLog );

    for( int i = 0; i < NUM_COOLERS; i++ ) {
        char key[12];

        // powersettings are now
        //       snprintf(key, sizeof(key), "power%d", i);
        //        writeBool(key, powerSetting[i]);

        snprintf( key, sizeof( key ), "disable%d", i );
        writeBool( key, sDisable[i] );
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

// Supply regulator (vreg-modbus) status, for the GEM menu's "Show Vreg"
void showVreg() {
    char buf[320];

    if( VREG_HOST[0] == '\0' ) {
        popUp( "Supply regulator\nnot set up\n(VREG_HOST is empty)", false );
        return;
    }

    const bool ok = vregFresh();
    int n = snprintf( buf, sizeof( buf ), "Supply regulator\n%s\nAuto: %s  VCtl: %s\n%s\n", VREG_HOST, vregAuto ? "on" : "off", vregVctl ? "on" : "off",
                      vregState );

    if( ok )
        snprintf( buf + n, sizeof( buf ) - n, "Output: %s %s\nSet: %.2fV\nOut: %.2fV %.2fA\nPower: %.1fW\nIn: %.2fV\nTemp: %.1f\nProtect: %s\nAvg duty: %.1f%%",
                  vregOutput ? "on" : "off", vregCC ? "CC" : "CV", (float)vregVset, (float)vregVout, (float)vregIout, (float)vregPower, (float)vregVin,
                  (float)vregTemp, vregProtectText, (float)vregDutyAvg );
    else
        snprintf( buf + n, sizeof( buf ) - n, "Not answering\n%s", vregError );

    popUp( buf, false );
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

void clearGraphs() {
    for( int i = 0; i < numChannels; i++ )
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

// TFT color for a channel: blue for the cold loop, red for the hot loop
uint16_t channelColor( int chan ) {
    if( chan == CH_TOWER || chan == CH_COLD_IN || chan == CH_COLD_OUT )
        return BLUE;
    if( chan >= 0 && chan < numChannels )
        return RED;
    return WHITE;
}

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

GEMSpinner setPointTSpinner( setPointBounds );
GEMSpinner setPointMSpinner( setPointBounds );
GEMSpinner waterMarkSpinner( waterMarkBounds );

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
// regulator output voltage, read-only, shown under Duty. 0 while the regulator
// isn't answering. loop() copies vregVout into it and redraws when it changes.
float menuVolts = 0;
GEMItem menuItemVolts( "Volts", menuVolts, GEM_READONLY );
// Max supply voltage (vregVMax), editable; kept in its range, then saved.
void menuVMaxChanged() {
    vregVMax = isfinite( vregVMax ) ? constrain( vregVMax, VREG_V_MIN, VREG_V_LIMIT ) : VREG_V_MAX;
    vregVMax = roundf( vregVMax * 10.0f ) / 10.0f;
    saveSettings();
}
GEMItem menuItemVMax( "Max Volts", vregVMax, menuVMaxChanged );
GEMItem menuItemKP( "kP", kP, saveSettings );
GEMItem menuItemKI( "kI", kI, saveSettings );
GEMItem menuItemKD( "kD", kD, saveSettings );
GEMItem menuItemKBias( "kBias", kBias, saveSettings );
GEMItem menuItemWaterMark( "Watermark:", waterMark, waterMarkSpinner, saveSettings );
GEMItem menuItemEngineSelect( "Engine:", curEngine, engineSelect, saveSettings );

// one "DisableC<n>:" item per cooler, created in setupMenu()
char menuDisableChanLabel[NUM_COOLERS][16];
GEMItem *menuItemDisableChan[NUM_COOLERS];

GEMItem menuItemShowMem( "Show Mem", showMem );
GEMItem menuItemShowLogs( "Show Log", showLogs );
GEMItem menuItemVregAuto( "Auto Volt:", vregAuto, saveSettings ); // supply regulator auto voltage
GEMItem menuItemVregVctl( "Volt Ctl:", vregVctl, saveSettings );  // voltage control instead of PWM
GEMItem menuItemPidLog( "PID Log:", pidLog, saveSettings );       // PID logging on/off
GEMItem menuItemShowVreg( "Show Vreg", showVreg );
GEMItem menuItemClearGraphs( "Clear Graph", clearGraphs );
GEMItem menuItemSaveGraphs( "Save Graph", saveGraphs );
GEMItem menuItemLoadGraphs( "Load Graph", loadGraphs );

// Peltier comparison, heat leak and NTC calibration tests: the "Tests" page
#include "coolerTests.h"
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

static PNGENC &pngEnc() {
    if( pngEncoderPtr == nullptr ) {
        void *mem = heap_caps_malloc( sizeof( PNGENC ), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT );
        pngEncoderPtr = mem ? new( mem ) PNGENC() : new PNGENC(); // internal RAM if there's no PSRAM
    }
    return *pngEncoderPtr;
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

    int rc = pngEnc().open( pngBuffer[channel], PNG_BUFFER_SIZE );
    if( rc != PNG_SUCCESS ) {
        free( rgbLine );
        rlog.println( "Could not open PNG encoder" );
        xSemaphoreGive( imageMutex[channel] );
        return;
    }

    rc = pngEnc().encodeBegin( width, height, PNG_PIXEL_TRUECOLOR, 24, nullptr,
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

            rc = pngEnc().addLine( rgbLine );

            if( ( y & 7 ) == 7 )
                taskYIELD();
        }
    }

    pngSize[channel] = pngEnc().close();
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

    /* coolant loop diagram */
    #loops { margin: 1rem 0; padding: 8px; }
    #loops svg { display: block; width: 100%; height: auto; }
    #loops .pipe { fill: none; stroke-width: 7; stroke-linejoin: round; stroke-linecap: round; }
    #loops .flow { fill: none; stroke-width: 3; stroke-dasharray: 4 16; stroke: #ffffffaa;
                   animation: flow 1.2s linear infinite; }
    @keyframes flow { to { stroke-dashoffset: -20; } }
    #loops .cold { stroke: #3d8bfd; }
    #loops .hot  { stroke: #e5484d; }
    #loops .part { fill: #24313f; stroke: #5b6b7d; stroke-width: 2; }
    #loops .partLabel { fill: #a9b7c6; font-size: 15px; text-anchor: middle; }
    #loops .tag rect { fill: #10151c; stroke-width: 2; }
    #loops .tag.cold rect { stroke: #3d8bfd; }
    #loops .tag.hot rect  { stroke: #e5484d; }
    #loops .tag.room rect { stroke: #a9b7c6; }
    #loops .tag text { fill: #edf2f7; font-size: 15px; text-anchor: middle; dominant-baseline: middle; }
    #loops .tag .id { fill: #a9b7c6; font-size: 12px; }
    #loops .tag.stale text { fill: #f0a020; }
    #loops .tee { stroke: #10151c; stroke-width: 2; }
    #loops .tee.cold { fill: #3d8bfd; } #loops .tee.hot { fill: #e5484d; }
    #loops .fan circle { fill: #10151c; stroke: #5b6b7d; stroke-width: 2; }
    #loops .fan .blade { fill: #5b6b7d; transform-box: fill-box; transform-origin: center; }
    #loops .fan.spin .blade { animation: spin 1s linear infinite; }
    @keyframes spin { to { transform: rotate(360deg); } }
    #loops .fan text { fill: #edf2f7; font-size: 14px; text-anchor: middle; dominant-baseline: middle; }
    #loops .fan .small { fill: #a9b7c6; font-size: 11px; }
    #boards { display: flex; flex-wrap: wrap; gap: .5rem; margin: .4rem 0 .8rem; }
    #boards a { color: #edf2f7; text-decoration: none; padding: .35rem .7rem;
                background: #1b2530; border: 1px solid #344252; border-radius: .4rem; }
    #boards a:hover { border-color: #5b8bd0; }
    #loops a { cursor: pointer; }
    #loops .powerVal { fill: #edf2f7; font-size: 20px; text-anchor: middle; }
    #loops .powerVal.big { font-size: 24px; font-weight: 600; fill: #f0c040; }
    #loops .powerVal.stale { fill: #f0a020; font-size: 15px; }
    #loopStats { display: flex; flex-wrap: wrap; gap: .4rem 1.4rem; justify-content: center; margin-top: .4rem; }
    #loopStats b { font-weight: 600; }
    #vregStats { display: flex; flex-wrap: wrap; gap: .4rem 1.4rem; justify-content: center; margin-top: .4rem; color: #9fb3c8; }
    #vregStats b { font-weight: 600; color: #edf2f7; }
    #vregStats .warn { color: #f0a020; }
    .slope { color: #9fb3c8; font-size: .9em; margin-top: .2rem; }
  </style>
</head>
<body>
  <h1>Vortex Cooler</h1>
  <nav id="boards"></nav>

  <section id="loops" class="card">
    <svg viewBox="0 0 1000 600" role="img" aria-label="Coolant loops with live temperatures">
      <!-- pipes: drawn first so parts and tags sit on top -->
      <!-- cold: tower bottom -> cold pump -> T2 -> Peltier cold in -->
      <path id="pColdIn" class="pipe cold" d="M100 470 V530 H440 V420"/>
      <!-- cold: Peltier cold out -> T1 -> tower top -->
      <path id="pColdOut" class="pipe cold" d="M440 170 V40 H100 V90"/>
      <!-- hot: Peltier hot out -> T5 -> radiator 1 top -->
      <path id="pHotOut" class="pipe hot" d="M520 170 V40 H660 V90"/>
      <!-- hot: radiator 1 bottom -> T6 -> radiator 2 bottom -->
      <path id="pRadMid" class="pipe hot" d="M660 450 V490 H820 V450"/>
      <!-- hot: radiator 2 top -> T7 -> hot tank -->
      <path id="pRadOut" class="pipe hot" d="M820 90 V40 H940 V320"/>
      <!-- hot: tank -> hot pump -> T4 -> Peltier hot in -->
      <path id="pHotIn" class="pipe hot" d="M940 470 V560 H520 V420"/>
      <g>
        <use href="#pColdIn" class="flow"/><use href="#pColdOut" class="flow"/>
        <use href="#pHotOut" class="flow"/><use href="#pRadMid" class="flow"/>
        <use href="#pRadOut" class="flow"/><use href="#pHotIn" class="flow"/>
      </g>

      <!-- cold tower -->
      <rect class="part" x="40" y="90" width="120" height="380" rx="14"/>
      <text class="partLabel" x="100" y="120">Cold tower</text>

      <!-- Peltier blocks -->
      <g id="peltier">
      <title>Peltier coolers (PWM switcher)</title>
      <rect class="part" x="400" y="170" width="160" height="250" rx="8"/>
      <rect x="404" y="174" width="76" height="242" rx="5" fill="#3d8bfd33"/>
      <rect x="480" y="174" width="76" height="242" rx="5" fill="#e5484d33"/>
      <text class="partLabel" x="480" y="282">Peltier</text>
      <text class="partLabel" x="480" y="302">blocks</text>
      <text class="partLabel" x="442" y="400" style="font-size:13px">cold</text>
      <text class="partLabel" x="518" y="400" style="font-size:13px">hot</text>
      </g>

      <!-- radiators -->
      <rect class="part" x="610" y="90" width="100" height="360" rx="6"/>
      <text class="partLabel" x="660" y="118">Radiator 1</text>
      <rect class="part" x="770" y="90" width="100" height="360" rx="6"/>
      <text class="partLabel" x="820" y="118">Radiator 2</text>

      <!-- hot tank -->
      <rect class="part" x="890" y="320" width="100" height="150" rx="10"/>
      <text class="partLabel" x="940" y="345">Hot tank</text>

      <!-- room air (the reader's case sensor) -->
      <text class="partLabel" x="740" y="30" style="font-size:13px">Room</text>

      <!-- pumps -->
      <g><circle class="part" cx="210" cy="530" r="22"/><text class="partLabel" x="210" y="535">P</text>
         <text class="partLabel" x="210" y="590">Cold pump</text></g>
      <g><circle class="part" cx="820" cy="560" r="22"/><text class="partLabel" x="820" y="565">P</text>
         <text class="partLabel" x="820" y="598">Hot pump</text></g>

      <!-- Peltier supply from the power meter -->
      <g id="power">
        <title>Peltier supply (power meter)</title>
        <rect class="part" x="215" y="200" width="160" height="190" rx="8"/>
        <text class="partLabel" x="295" y="227">Peltier power</text>
        <text id="pwrV" class="powerVal" x="295" y="260">--</text>
        <text id="pwrA" class="powerVal" x="295" y="292">--</text>
        <text id="pwrW" class="powerVal big" x="295" y="328">--</text>
        <text id="pwrDuty" class="powerVal" x="295" y="368" style="font-size:16px">--</text>
        <text id="pwrErr" class="partLabel" x="295" y="410" style="font-size:12px;fill:#f0a020"></text>
        <path d="M375 290 H398" stroke="#5b6b7d" stroke-width="2" stroke-dasharray="4 4"/>
      </g>

      <!-- fans, filled in by script -->
      <g id="fans"></g>
      <!-- sensor tags, filled in by script -->
      <g id="tags"></g>
    </svg>
    <div id="loopStats"></div>
    <div id="vregStats"></div>
  </section>

  <section class="settings">
    <label>Displayed channel
      <select id="curChannel"></select>
    </label>
    <label>Engine
      <select id="curEngine">
        <option value="0">Custom</option>
        <option value="1">BangBang</option>
        <option value="2">PID</option>
        <option value="3">PWM Test</option>
        <option value="4">Static</option>
      </select>
    </label>
    <label title="The fixed duty the Static engine runs at. Ignored by the other engines.">Static duty (%)
      <input id="staticDuty" type="number" step="any" min="0" max="100">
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
    <label title="Lower the Peltier supply voltage at steady state so the duty sits near 100 %, raise it when more cooling is needed (needs the vreg-modbus regulator)"><input id="vregAuto" type="checkbox"> Auto supply voltage</label>
    <label title="Run the switcher at 100 % and set the power with the regulator voltage instead of PWM (needs the vreg-modbus regulator). For A/B comparisons with PWM."><input id="vregVctl" type="checkbox"> Voltage control</label>
    <label title="Highest voltage auto supply voltage and voltage control may set (6 to 14 V)">Max supply voltage (V)
      <input id="vregVMax" type="number" step="0.1" min="6" max="14">
    </label>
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
      <h2>Cold tower and hot tank</h2>
      <div class="group">
        <div id="towerGraph"></div>
        <div id="tankGraph"></div>
      </div>
      <h2>Radiators</h2>
      <div class="group">
        <div id="radGraphsA"></div>
        <div id="radGraphsB"></div>
      </div>
    </div>
    <div id="singleGraph"></div>
  </section>

<script>
  const names = [
    'T0 Cold tower',
    'T1 Cold out (Peltier \u2192 tower)',
    'T2 Cold in (pump \u2192 Peltier)',
    'T3 Hot tank',
    'T4 Hot in (pump \u2192 Peltier)',
    'T5 Hot out (Peltier \u2192 radiator 1)',
    'T6 Between radiators',
    'T7 Radiator out (\u2192 tank)'
  ];
  const $ = id => document.getElementById(id);

  const channelSelect = $('curChannel');
  channelSelect.add(new Option('All channels', '-1'));
  names.forEach((name, ch) =>
    channelSelect.add(new Option(name, String(ch)))
  );

  // number of coolers comes from the firmware (length of powerSetting[] in /api/config)
  let numCoolers = 0;

  function buildCoolerControls(n) {
    if (n === numCoolers) return;
    numCoolers = n;
    $('powerSettings').innerHTML = '';
    $('disabledChannels').innerHTML = '';
  for (let i = 0; i < n; i++) {
    $('powerSettings').insertAdjacentHTML(
      'beforeend',
      `<div id="power${i}" class="power-indicator">Channel C${i + 1}: --</div>`
    );

    $('disabledChannels').insertAdjacentHTML(
      'beforeend',
      `<label><input type="checkbox" id="disable${i}"> Disable C${i + 1}</label>`
    );
  }
  }

  // values = powerSetting[], duties = dutySetting[], ok = switcherOk
  function renderPowerSettings(values, duties, ok) {
    renderDuty(duties, ok);
    if (!Array.isArray(values)) return;

    values.forEach((value, i) => {
      const on = Boolean(value);
      const el = $('power' + i);
      if (!el) return;
      el.classList.toggle('on', on);
      el.classList.toggle('off', !on);
      const duty = Array.isArray(duties) && typeof duties[i] === 'number'
        ? ` ${duties[i].toFixed(1)}%` : '';
      el.textContent = `Power C${i + 1}: ${on ? 'on' : 'off'}${duty}` +
        (ok === false ? ' (switcher not answering)' : '');
    });
  }

  // duty in the diagram's Peltier power box: one value when every cooler
  // runs at the same duty, otherwise the average
  function renderDuty(duties, ok) {
    const el = $('pwrDuty');
    if (!el) return;
    const d = Array.isArray(duties) ? duties.filter(x => typeof x === 'number') : [];
    if (!d.length || ok === false) {
      el.textContent = 'Duty --';
      return;
    }
    const same = d.every(x => Math.abs(x - d[0]) < 0.05);
    const avg = d.reduce((a, b) => a + b, 0) / d.length;
    el.textContent = 'Duty ' + avg.toFixed(1) + ' %' + (same ? '' : ' avg');
    el.parentNode.querySelector('title').textContent =
      'Peltier supply (power meter). Duty per cooler: ' + d.map(x => x.toFixed(1) + ' %').join(', ');
  }

  // cold tower (T0) and room (T3) show their rate of change over the last minute
  const SLOPE_CHANNELS = [0, 3];
  let lastSlopes = [];
  function fmtSlope(v) {
    if (!Number.isFinite(v)) return '--';
    return (v > 0 ? '+' : v < 0 ? '\u2212' : '') + Math.abs(v).toFixed(3) + ' \u2103/min';
  }

  function makeCard(ch) {
    const card = document.createElement('div');
    card.className = 'card';
    card.dataset.channel = String(ch);
    card.innerHTML = `<h3>${names[ch]}</h3>
      <div id="value${ch}">--</div>
      ${SLOPE_CHANNELS.includes(ch) ? `<div class="slope" id="slope${ch}">Slope --</div>` : ''}
      <img id="graph${ch}" alt="${names[ch]} graph">`;
    return card;
  }

  [2,1].forEach(ch => $('coldGraphs').appendChild(makeCard(ch)));
  [4,5].forEach(ch => $('hotGraphs').appendChild(makeCard(ch)));
  $('towerGraph').appendChild(makeCard(0));
  $('tankGraph').appendChild(makeCard(3));
  $('radGraphsA').appendChild(makeCard(6));
  $('radGraphsB').appendChild(makeCard(7));

  // ---- coolant loop diagram ----
  const SVGNS = 'http://www.w3.org/2000/svg';
  function svgEl(tag, attrs, parent) {
    const el = document.createElementNS(SVGNS, tag);
    for (const k in attrs) el.setAttribute(k, attrs[k]);
    if (parent) parent.appendChild(el);
    return el;
  }

  // where each sensor is drawn: tee = dot on the pipe (or inside a part for
  // T0 and T3, and the room air), tag = centre of the reading box. ch 8 is the
  // room, the 9th value from /values.
  const sensors = [
    {ch: 0, loop: 'cold', tee: [100, 290], tag: [100, 230], inside: true},
    {ch: 8, loop: 'room', tee: [740, 62],  tag: [740, 62],  inside: true},
    {ch: 3, loop: 'hot',  tee: [940, 410], tag: [940, 410], inside: true},
    {ch: 6, loop: 'hot',  tee: [740, 490], tag: [740, 525]},
    {ch: 4, loop: 'hot',  tee: [600, 560], tag: [600, 525]},
    {ch: 2, loop: 'cold', tee: [330, 530], tag: [330, 495]},
    {ch: 1, loop: 'cold', tee: [270, 40],  tag: [270, 75]},
    {ch: 5, loop: 'hot',  tee: [580, 40],  tag: [580, 75]},
    {ch: 7, loop: 'hot',  tee: [940, 200], tag: [940, 165]},
  ];
  const tagText = [];
  const tagGroup = [];
  sensors.forEach(s => {
    const g = $('tags');
    if (!s.inside) svgEl('circle', {class: 'tee ' + s.loop, cx: s.tee[0], cy: s.tee[1], r: 8}, g);
    const t = svgEl('g', {class: 'tag ' + s.loop}, g);
    svgEl('title', {}, t).textContent = s.ch < 8 ? names[s.ch] : 'Room (reader case sensor, corrected)';
    svgEl('rect', {x: s.tag[0] - 46, y: s.tag[1] - 15, width: 92, height: 30, rx: 6}, t);
    const id = svgEl('text', {class: 'id', x: s.tag[0] - 30, y: s.tag[1] + 1}, t);
    id.textContent = s.ch < 8 ? 'T' + s.ch : 'AM';
    tagText[s.ch] = svgEl('text', {x: s.tag[0] + 12, y: s.tag[1] + 1}, t);
    tagText[s.ch].textContent = '--';
    tagGroup[s.ch] = t;
  });

  // fans 1,2 on radiator 1, fans 3,4 on radiator 2
  const fanPos = [[660, 190], [660, 350], [820, 190], [820, 350]];
  const fanRpmText = [], fanDutyText = [], fanGroup = [];
  fanPos.forEach(([x, y], i) => {
    const g = svgEl('g', {class: 'fan'}, $('fans'));
    svgEl('title', {}, g).textContent = 'Fan ' + (i + 1) + ' (radiator ' + (i < 2 ? 1 : 2) + ')';
    svgEl('circle', {cx: x, cy: y, r: 44}, g);
    const b = svgEl('g', {class: 'blade'}, g);
    for (let a = 0; a < 3; a++)
      svgEl('ellipse', {cx: x, cy: y - 27, rx: 7, ry: 15, transform: `rotate(${a * 120} ${x} ${y})`, opacity: .45}, b);
    const lbl = svgEl('text', {class: 'small', x: x, y: y - 20}, g);
    lbl.textContent = 'Fan ' + (i + 1);
    fanRpmText[i] = svgEl('text', {x: x, y: y + 2}, g);
    fanRpmText[i].textContent = '--';
    fanDutyText[i] = svgEl('text', {class: 'small', x: x, y: y + 22}, g);
    fanGroup[i] = g;
  });

  let lastTemps = [];
  function fmtDelta(a, b) {
    return Number.isFinite(a) && Number.isFinite(b) ? (a - b).toFixed(1) + ' \u2103' : '--';
  }
  // part as a percentage of total, '--' when total is too small to mean much
  // (the same flow passes both radiators, so a temperature drop is a share of the heat)
  function fmtShare(part, total) {
    return Number.isFinite(part) && Number.isFinite(total) && total >= 0.2 ? Math.round(100 * part / total) + ' %' : '--';
  }
  function renderLoopTemps(values) {
    lastTemps = values.map(v => (typeof v === 'number' ? v : NaN));
    sensors.forEach(s => {
      const v = lastTemps[s.ch];
      tagText[s.ch].textContent = Number.isFinite(v) ? v.toFixed(1) + '\u00b0' : '--';
      tagGroup[s.ch].classList.toggle('stale', !Number.isFinite(v));
    });
    const t = lastTemps;
    $('loopStats').innerHTML =
      `<span>Peltier hot rise (T5\u2212T4): <b>${fmtDelta(t[5], t[4])}</b></span>` +
      `<span>Peltier cold drop (T2\u2212T1): <b>${fmtDelta(t[2], t[1])}</b></span>` +
      `<span>Radiators remove (T5\u2212T7): <b>${fmtDelta(t[5], t[7])}</b></span>` +
      `<span title="Radiator 1 share of the heat both radiators remove: (T5\u2212T6) / (T5\u2212T7)">Radiator 1 (T5\u2212T6): <b>${fmtDelta(t[5], t[6])}, ${fmtShare(t[5] - t[6], t[5] - t[7])}</b></span>` +
      `<span title="Radiator 2 share of the heat both radiators remove: (T6\u2212T7) / (T5\u2212T7)">Radiator 2 (T6\u2212T7): <b>${fmtDelta(t[6], t[7])}, ${fmtShare(t[6] - t[7], t[5] - t[7])}</b></span>` +
      `<span>Room \u2212 cold tower (AM\u2212T0): <b>${fmtDelta(t[8], t[0])}</b></span>` +
      `<span>Radiator out \u2212 room (T7\u2212AM): <b>${fmtDelta(t[7], t[8])}</b></span>` +
      `<span>Hot tank \u2212 cold tower (T3\u2212T0): <b>${fmtDelta(t[3], t[0])}</b></span>` +
      `<span>Cold tower slope: <b>${fmtSlope(lastSlopes[0])}</b></span>` +
      `<span>Hot tank slope: <b>${fmtSlope(lastSlopes[3])}</b></span>`;
  }

  async function updateFans() {
    let f = null;
    try {
      const r = await fetch('/api/fans?t=' + Date.now(), {cache: 'no-store'});
      if (r.ok) f = await r.json();
    } catch (_) {}
    for (let i = 0; i < fanPos.length; i++) {
      const fan = f && f.ok && Array.isArray(f.fans) ? f.fans[i] : null;
      const rpm = fan && typeof fan.rpm === 'number' ? fan.rpm : null;
      const duty = fan && typeof fan.duty === 'number' ? fan.duty : null;
      fanRpmText[i].textContent = rpm === null ? '--' : rpm + ' rpm';
      fanDutyText[i].textContent = duty === null
        ? (f && f.enabled === false ? 'not set up' : 'no data') : duty + ' %';
      fanGroup[i].classList.toggle('spin', rpm !== null && rpm > 0);
    }
  }
  updateFans();
  setInterval(updateFans, 2000);

  async function updatePower() {
    let p = null;
    try {
      const r = await fetch('/api/power?t=' + Date.now(), {cache: 'no-store'});
      if (r.ok) p = await r.json();
    } catch (_) {}
    const ok = p && p.ok;
    const show = (id, v, digits, unit) => {
      const el = $(id);
      const good = ok && typeof v === 'number';
      el.textContent = good ? v.toFixed(digits) + ' ' + unit : '--';
      el.classList.toggle('stale', !good);
    };
    show('pwrV', p && p.volts, 2, 'V');
    show('pwrA', p && p.amps, 2, 'A');
    show('pwrW', p && p.watts, 1, 'W');
    if (!ok) $('pwrA').textContent = p && p.enabled === false ? 'not set up' : 'no data';
    $('pwrErr').textContent = !ok && p && p.error ? p.error : '';
  }
  updatePower();
  setInterval(updatePower, 2000);

  // supply regulator (vreg-modbus): one line under the diagram, hidden when not set up
  async function updateVreg() {
    let v = null;
    try {
      const r = await fetch('/api/vreg?t=' + Date.now(), {cache: 'no-store'});
      if (r.ok) v = await r.json();
    } catch (_) {}
    const el = $('vregStats');
    if (!v || v.enabled === false) { el.innerHTML = ''; return; }
    const n = (x, d, u) => typeof x === 'number' ? x.toFixed(d) + ' ' + u : '--';
    const span = (label, val, warn) =>
      `<span${warn ? ' class="warn"' : ''}>${label}: <b>${val}</b></span>`;
    if (!v.ok) {
      el.innerHTML = span('Supply regulator', 'not answering' + (v.error ? ' (' + v.error + ')' : ''), true) +
        span('Auto voltage', v.auto ? v.state : 'off');
      return;
    }
    el.innerHTML =
      span('Supply regulator', (v.output ? 'on' : 'off') + (v.output ? ', ' + (v.cc ? 'CC' : 'CV') : ''), !v.output) +
      span('Set', n(v.vset, 2, 'V')) +
      span('Out', n(v.vout, 2, 'V') + ' \u00b7 ' + n(v.iout, 2, 'A') + ' \u00b7 ' + n(v.power, 1, 'W')) +
      span('In', n(v.vin, 2, 'V')) +
      span('Temp', n(v.temp, 1, '\u00b0')) +
      (v.protect ? span('Protection', v.protect_text, true) : '') +
      span(v.vctl ? 'Voltage control' : 'Auto voltage', v.vctl || v.auto ? v.state : 'off') +
      span('Avg duty', n(v.duty_avg, 1, '%')) +
      (typeof v.flash_writes === 'number' ? span('Regulator writes', v.flash_writes.toLocaleString(), v.flash_writes > 50000) : '');
  }
  updateVreg();
  setInterval(updateVreg, 2000);

  // links to the other boards' own web pages. Clicking a fan, the power box,
  // the Peltier block, the cooler power buttons or a temperature opens the
  // board that runs it.
  fetch('/api/hosts').then(r => r.json()).then(h => {
    const boards = [
      ['reader', 'Thermistor reader'],
      ['switcher', 'PWM switcher'],
      ['fans', 'Fan controller'],
      ['power', 'Power meter'],
      ['vreg', 'Supply regulator'],
    ];
    // make the diagram parts open the board that controls them
    const open = (el, key) => {
      if (!el || !h[key]) return;
      el.style.cursor = 'pointer';
      el.addEventListener('click', () => window.open('http://' + h[key] + '/', '_blank', 'noopener'));
    };
    fanGroup.forEach(g => open(g, 'fans'));
    open($('power'), 'power');
    open($('vregStats'), 'vreg');
    open($('peltier'), 'switcher');
    open($('powerSettings'), 'switcher');
    tagGroup.forEach(g => open(g, 'reader'));

    boards.forEach(([key, label]) => {
      if (!h[key]) return;
      const a = document.createElement('a');
      a.href = 'http://' + h[key] + '/';
      a.target = '_blank';
      a.rel = 'noopener';
      a.textContent = label + ' \u2197';
      a.title = h[key];
      $('boards').appendChild(a);
    });
  }).catch(() => {});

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
    for (let i = 0; i < names.length; i++) {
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
      curEngine: Number($('curEngine').value),
      staticDuty: Number($('staticDuty').value),
      setPointT: Number($('setPointT').value),
      setPointM: Number($('setPointM').value),
      waterMark: Number($('waterMark').value),
      autoZoom: $('autoZoom').checked,
      curScale: Number($('curScale').value),
      enableGraph: $('enableGraph').checked,
      vregAuto: $('vregAuto').checked,
      vregVctl: $('vregVctl').checked,
      vregVMax: Number($('vregVMax').value),
      disableChan: Array.from({length: numCoolers}, (_, i) => $('disable' + i).checked)
    };
  }

  function putSettingsInForm(s) {
    $('curChannel').value = String(s.curChannel ?? -1);
    $('curEngine').value = String(s.curEngine ?? 0);
    $('staticDuty').value = typeof s.curDutyPercent === 'number' ? s.curDutyPercent.toFixed(2) : '';
    $('setPointT').value = s.setPointT ?? -2.5;
    $('setPointM').value = s.setPointM ?? -5.0;
    $('waterMark').value = s.waterMark ?? 0.2;
    $('autoZoom').checked = s.autoZoom ?? true;
    $('curScale').value = s.curScale ?? 5;
    $('enableGraph').checked = s.enableGraph ?? true;
    $('vregAuto').checked = s.vregAuto ?? true;
    $('vregVctl').checked = s.vregVctl ?? false;
    $('vregVMax').value = s.vregVMax ?? 12;

    if (Array.isArray(s.powerSetting)) buildCoolerControls(s.powerSetting.length);
    renderPowerSettings(s.powerSetting, s.dutySetting, s.switcherOk);

    (s.disableChan || []).forEach((v, i) => {
      const el = $('disable' + i);
      if (el) el.checked = Boolean(v);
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
      try {
        const rs = await fetch('/api/slopes?t=' + Date.now(), {cache:'no-store'});
        if (rs.ok) lastSlopes = (await rs.json()).map(v => (typeof v === 'number' ? v : NaN));
      } catch (_) {}
      renderLoopTemps(values);
      SLOPE_CHANNELS.forEach(ch => {
        document.querySelectorAll(`[id="slope${ch}"]`).forEach(el => {
          el.textContent = 'Slope ' + fmtSlope(lastSlopes[ch]) + ' (last minute)';
        });
      });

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
    for (let i = 0; i < names.length; i++) {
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
    for (let i = 0; i < names.length; i++) {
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
      if (r.ok) {
        const s = await r.json();
        renderPowerSettings(s.powerSetting, s.dutySetting, s.switcherOk);
      }
    } catch (_) {}
  }

  refreshPowerSettings();
  setInterval(refreshPowerSettings, 2000);
</script>
</body>
</html>
)rawliteral";

static void handlePortal() { server.send( 200, "text/html", portalHtml ); }

static uint32_t lastRetryMs = 0;
static uint32_t retryDelayMs = 5000;

void handleNotFound() { server.send( 404, "text/plain", "Not found" ); }

void setupWebServerRoutes() {
    loadSettings();

    server.onNotFound( handleNotFound );
    server.on( "/", HTTP_GET, handlePortal );
    server.on( "/graph", HTTP_GET, handleGraph );
    server.on( "/values", HTTP_GET, handleValues );
    server.on( "/api/slopes", HTTP_GET, handleSlopes );
    server.on( "/api/fans", HTTP_GET, handleFans );
    server.on( "/api/power", HTTP_GET, handlePower );
    server.on( "/api/vreg", HTTP_GET, handleVreg );
    server.on( "/api/hosts", HTTP_GET, handleHosts );
    server.on( "/api/config", HTTP_GET, handleGetConfig );
    server.on( "/api/config", HTTP_POST, handlePostConfig );
}

// ==================================================
// Updates over Wi-Fi
// ==================================================
//
// Off unless secrets.h defines OTA_PASSWORD: without a password anyone on the
// network could replace the firmware. The update runs inside
// ArduinoOTA.handle(), so loop() stands still and safetyCheck() doesn't run.
// That's why the coolers go off first. If the update fails, the old firmware
// keeps running and the engine carries on.
//
// It starts and stops together with the web server, because the network path
// watchdog can turn the radio off, and mDNS shouldn't be running then.
#if defined( OTA_PASSWORD )
constexpr uint16_t OTA_PORT = 3232;

void otaBegin() {
    static_assert( sizeof( OTA_PASSWORD ) > 1, "OTA_PASSWORD in secrets.h is empty" );
    ArduinoOTA.setPort( OTA_PORT );
    ArduinoOTA.setHostname( HOSTNAME );
    ArduinoOTA.setPassword( OTA_PASSWORD );
    ArduinoOTA.onStart( []() {
        // handleControl() sets this again on its next run, so if the update
        // fails the coolers come back by themselves.
        controlStarted = false;
        notifySwitchTask(); // send 0 % to every cooler now
        rlog.println( "Update started, coolers off" );
        popUp( "Updating...\ncoolers off", false );
    } );
    ArduinoOTA.onProgress( []( unsigned int done, unsigned int total ) {
        static uint8_t shown = 255;
        uint8_t pct = 0;
        if( total > 0 )
            pct = (uint8_t)( done * 100ULL / total );
        if( pct / 10 == shown / 10 )
            return; // drawing takes time, so only every 10 %
        shown = pct;
        char text[40];
        snprintf( text, sizeof( text ), "Updating... %u%%\ncoolers off", pct );
        popUp( text, false );
    } );
    ArduinoOTA.onEnd( []() {
        rlog.println( "Update done, saving the graphs and restarting" );
        popUp( "Update done\nrestarting", false );
        storeGraphs( rbg, numChannels );
    } );
    ArduinoOTA.onError( []( ota_error_t e ) {
        if( e == OTA_AUTH_ERROR ) {
            // somebody tried without the right password, nothing was changed
            rlog.println( "Update failed (wrong password)" );
        } else {
            rlog.printf( "Update failed (error %u)\n", (unsigned)e );
            popUp( "Update failed", false );
        }
    } );
    ArduinoOTA.begin(); // also starts mDNS
    rlog.println( "Updates over Wi-Fi are on" );
}
#endif

void serviceWiFiAndWebServer() {
    uint32_t now = millis();

    if( WiFi.status() == WL_CONNECTED ) {
        if( !httpServerStarted ) {
            server.begin();
            httpServerStarted = true;

            rlog.println( "Web interface: http://" );
            rlog.println( WiFi.localIP() );
            netConnectedMs = now;
#if defined( OTA_PASSWORD )
            otaBegin();
#endif
        }

        server.handleClient();
#if defined( OTA_PASSWORD )
        ArduinoOTA.handle();
#endif
        checkNetworkPath( now );
    } else {
        if( httpServerStarted ) {
            server.stop();
#if defined( OTA_PASSWORD )
            ArduinoOTA.end();
#endif
            httpServerStarted = false;
            rlog.println( "Wi-Fi disconnected; web server stopped." );
        }

        if( now - lastWiFiAttemptMs >= WIFI_RETRY_MS ) {
            lastWiFiAttemptMs = now;
            rlog.println( "Retrying Wi-Fi connection..." );
            printStaMac();

            WiFi.disconnect();
            wifiBegin();
        }
    }
}

// The network path watchdog (see NET_DEAD_MS). Called while Wi-Fi shows as
// connected. Reconnects when no board has answered for NET_DEAD_MS, then
// waits longer after each reconnect that didn't help.
void checkNetworkPath( uint32_t now ) {
    const uint32_t lastOk = netLastOkMs;

    // has a board answered since the last (re)connect?
    bool answeredSince = false;
    if( lastOk != 0 ) {
        const int32_t afterConnectMs = (int32_t)( lastOk - netConnectedMs );
        if( afterConnectMs > 0 )
            answeredSince = true;
    }

    if( answeredSince && netResetsInRow ) {
        rlog.printf( "Wi-Fi: boards answering again after %lu reset%s\n", (unsigned long)netResetsInRow, netResetsInRow == 1 ? "" : "s" );
        netResetsInRow = 0;
    }

    // After a reset, wait longer each time (15, 30, 60 s .. 5 min), so a
    // network with every board switched off isn't reset every few seconds
    uint32_t wait = NET_DEAD_MS;
    if( netResetsInRow > 0 ) {
        uint32_t doublings = netResetsInRow - 1;
        if( doublings > 5 )
            doublings = 5;

        wait = NET_RECOVER_MS << doublings;
        if( wait > NET_MAX_WAIT_MS )
            wait = NET_MAX_WAIT_MS;
    }

    // judge from the later of the last reply and the last (re)connect
    // Another task can stamp netLastOkMs after the caller read millis(), so
    // `since` can be a little later than `now`. Count that as 0 elapsed, not
    // as an unsigned wrap to 49 days.
    const uint32_t since = answeredSince ? lastOk : netConnectedMs;
    const int32_t elapsed = (int32_t)( now - since );
    if( elapsed < (int32_t)wait )
        return;

    netResetCount++;
    netResetsInRow++;
    const bool radioOff = netResetsInRow % 2 == 0;
    rlog.printf( "Wi-Fi: no board answered for %lus (RSSI %d, ch %d, BSSID %s, internal RAM free %u, min %u), %s "
                 "(reset %lu)\n",
                 (unsigned long)( elapsed / 1000 ), WiFi.RSSI(), WiFi.channel(), WiFi.BSSIDstr().c_str(),
                 (unsigned)heap_caps_get_free_size( MALLOC_CAP_INTERNAL ), (unsigned)heap_caps_get_minimum_free_size( MALLOC_CAP_INTERNAL ),
                 radioOff ? "restarting the radio" : "reconnecting", (unsigned long)netResetCount );

    if( httpServerStarted ) {
        server.stop();
#if defined( OTA_PASSWORD )
        ArduinoOTA.end();
#endif
        httpServerStarted = false;
    }
    if( radioOff ) {
        WiFi.disconnect( true );
        WiFi.mode( WIFI_OFF );
        delay( 200 );
        WiFi.mode( WIFI_STA );
        WiFi.setSleep( false );
        WiFi.setAutoReconnect( true );
    } else {
        WiFi.disconnect();
    }
    wifiBegin();
    lastWiFiAttemptMs = millis();
    netConnectedMs = lastWiFiAttemptMs; // also set again once connected
}

// Start (or restart) the Wi-Fi connection, with the static address if enabled.
void wifiBegin() {
#if USE_STATIC_IP
    if( !WiFi.config( STATIC_IP, STATIC_GATEWAY, STATIC_SUBNET, STATIC_DNS ) )
        rlog.println( "WiFi.config failed; falling back to DHCP." );
#endif
    WiFi.begin( WIFI_SSID, WIFI_PASSWORD );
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

// rate of change of every channel in C per minute over the last minute,
// [s0, s1, ...], null where there isn't enough data
static void handleSlopes() {
    String json;
    json.reserve( 96 );
    json += '[';
    for( int ch = 0; ch < numChannels; ++ch ) {
        if( ch > 0 )
            json += ',';
        const float s = slopePerMin( ch );
        json += std::isfinite( s ) ? String( s, 4 ) : String( "null" );
    }
    json += ']';
    server.send( 200, "application/json", json );
}

static void handleValues() {
    // rlog.println("handleValues begin");
    String json;
    json.reserve( 128 );
    json += '[';

    for( int channel = 0; channel < numChannels; ++channel ) {
        if( channel > 0 )
            json += ',';

        float temperature = tempC[channel];
        if( isfinite( temperature ) ) {
            json += String( temperature, 3 );
        } else {
            json += "null";
        }
    }

    // the room temperature, for the diagram
    json += ',';
    json += String( roomTempC(), 2 );
    json += ']';

    // rlog.printf("json len %d\n",json.length());
    server.send( 200, "application/json", json );

    // rlog.println("handleValues end");
}

// A number for the JSON replies, or null when there's no good reading.
static String jsonNumber( bool ok, float value, int digits ) {
    if( !ok )
        return "null";
    if( !isfinite( value ) )
        return "null";

    return String( value, digits );
}

// The same for true / false.
static const char *jsonBool( bool ok, bool value ) {
    if( !ok )
        return "null";
    if( value )
        return "true";

    return "false";
}

// The same for whole numbers that are negative when unknown.
static String jsonCount( bool ok, int32_t value ) {
    if( !ok )
        return "null";
    if( value < 0 )
        return "null";

    return String( value );
}

// Fan speeds for the portal's diagram:
// {"enabled":true,"ok":true,"age_ms":800,"fans":[{"rpm":1500,"duty":40},..]}
// rpm and duty are null when unknown, ok is false when the reading is stale.
// Peltier supply for the portal's diagram:
// {"enabled":true,"ok":true,"volts":12.05,"amps":20.12,"watts":242.4}
// the readings are null when unknown or stale.
static void handlePower() {
    const bool ok = isFresh( powerUpdatedMs, POWER_STALE_MS );
    const float v = powerVolts, a = powerAmps, w = powerWatts;

    String json;
    json.reserve( 120 );
    json += "{\"enabled\":";
    json += POWER_HOST[0] ? "true" : "false";
    json += ",\"ok\":";
    json += ok ? "true" : "false";
    json += ",\"volts\":" + jsonNumber( ok, v, 3 );
    json += ",\"amps\":" + jsonNumber( ok, a, 3 );
    json += ",\"watts\":" + jsonNumber( ok, w, 2 );
    json += ",\"error\":\"";
    json += powerError;
    json += "\"}";

    server.send( 200, "application/json", json );
}

// Supply regulator for the portal:
// {"enabled":true,"ok":true,"auto":true,"state":"holding","vset":11.2,"vout":11.18,
//  "iout":14.2,"power":158.8,"vin":24.1,"temp":38.5,"output":true,"cc":false,
//  "protect":0,"protect_text":"ok","target_v":11.2,"duty_avg":91.5,"error":""}
// the readings are null when unknown or stale.
static void handleVreg() {
    const bool ok = vregFresh();

    String json;
    json.reserve( 360 );
    json += "{\"enabled\":";
    json += VREG_HOST[0] ? "true" : "false";
    json += ",\"ok\":";
    json += ok ? "true" : "false";
    json += ",\"auto\":";
    json += vregAuto ? "true" : "false";
    json += ",\"vctl\":";
    json += vregVctl ? "true" : "false";
    json += ",\"writes\":";
    json += vregWrites;
    json += ",\"flash_writes\":";
    json += vregFlashWrites >= 0 ? String( vregFlashWrites ) : String( "null" );
    json += ",\"state\":\"";
    json += vregState;
    json += "\",\"vset\":" + jsonNumber( ok, vregVset, 2 );
    json += ",\"iset\":" + jsonNumber( ok, vregIset, 2 );
    json += ",\"vout\":" + jsonNumber( ok, vregVout, 2 );
    json += ",\"iout\":" + jsonNumber( ok, vregIout, 2 );
    json += ",\"power\":" + jsonNumber( ok, vregPower, 1 );
    json += ",\"vin\":" + jsonNumber( ok, vregVin, 2 );
    json += ",\"temp\":" + jsonNumber( ok, vregTemp, 1 );
    json += ",\"output\":";
    json += jsonBool( ok, vregOutput );
    json += ",\"cc\":";
    json += jsonBool( ok, vregCC );
    json += ",\"protect\":";
    json += ok ? String( (int)vregProtect ) : String( "null" );
    json += ",\"protect_text\":\"";
    json += ok ? vregProtectText : "";
    json += "\",\"target_v\":" + jsonNumber( true, vregTargetV, 2 );
    json += ",\"duty_avg\":" + jsonNumber( true, vregDutyAvg, 1 );
    json += ",\"v_min\":" + String( VREG_V_MIN, 2 );
    json += ",\"v_max\":" + String( vregVMax, 2 );
    json += ",\"error\":\"";
    json += vregError;
    json += "\"}";

    server.send( 200, "application/json", json );
}

// Addresses of the other boards, for the links at the top of the portal.
static void handleHosts() {
    String json = "{\"reader\":\"";
    json += READER_HOSTS[0];
    json += "\",\"switcher\":\"";
    json += SWITCHER_HOST;
    json += "\",\"fans\":\"";
    json += FAN_HOST;
    json += "\",\"power\":\"";
    json += POWER_HOST;
    json += "\",\"vreg\":\"";
    json += VREG_HOST;
    // health, for chasing slow polls
    json += "\",\"uptime_s\":";
    json += millis() / 1000;
    json += ",\"rssi\":";
    json += WiFi.RSSI();
    json += ",\"ram_free\":";
    json += (unsigned)heap_caps_get_free_size( MALLOC_CAP_INTERNAL );
    json += ",\"ram_min\":";
    json += (unsigned)heap_caps_get_minimum_free_size( MALLOC_CAP_INTERNAL );
    json += ",\"ram_largest\":";
    json += (unsigned)heap_caps_get_largest_free_block( MALLOC_CAP_INTERNAL );
    json += ",\"health\":";
    json += healthJson();
    json += "}";
    server.send( 200, "application/json", json );
}

static void handleFans() {
    const uint32_t updated = fanUpdatedMs;
    const uint32_t age = millis() - updated; // only used when updated isn't 0
    const bool ok = isFresh( updated, FAN_STALE_MS );

    String json;
    json.reserve( 160 );
    json += "{\"enabled\":";
    json += FAN_HOST[0] ? "true" : "false";
    json += ",\"ok\":";
    json += ok ? "true" : "false";
    json += ",\"age_ms\":";
    json += updated ? String( age ) : String( "null" );
    json += ",\"fans\":[";

    for( int i = 0; i < NUM_FANS; i++ ) {
        if( i )
            json += ',';
        const int32_t rpm = fanRpm[i];
        const int16_t duty = fanDuty[i];
        json += "{\"rpm\":";
        json += jsonCount( ok, rpm );
        json += ",\"duty\":";
        json += jsonCount( ok, duty );
        json += '}';
    }
    json += "]}";

    server.send( 200, "application/json", json );
}

static void handleGetConfig() {
    StaticJsonDocument<1024> doc;

    doc["setPointT"] = setPointT;
    doc["setPointM"] = setPointM;
    doc["waterMark"] = waterMark;
    doc["autoZoom"] = autoZoom;
    doc["curChannel"] = curChannel;
    doc["curScale"] = curScale;
    doc["enableGraph"] = enableGraph;
    doc["vregAuto"] = vregAuto;
    doc["vregVctl"] = vregVctl;
    doc["vregVMax"] = vregVMax;
    doc["curEngine"] = curEngine;

    doc["switcherOk"] = switcherOk;
    doc["curDutyPercent"] = curDutyPercent;

    JsonArray power = doc.createNestedArray( "powerSetting" );
    JsonArray duty = doc.createNestedArray( "dutySetting" );
    JsonArray disabled = doc.createNestedArray( "disableChan" );

    for( int i = 0; i < NUM_COOLERS; i++ ) {
        power.add( powerSetting[i] );
        duty.add( dutySetting[i] );
        disabled.add( disableChan[i] );
    }

    char json[1024];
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
    vregAuto = doc["vregAuto"] | vregAuto;
    vregVctl = doc["vregVctl"] | vregVctl;
    const float vmaxReq = doc["vregVMax"] | vregVMax;
    if( isfinite( vmaxReq ) )
        vregVMax = constrain( vmaxReq, VREG_V_MIN, VREG_V_LIMIT );

    // engine, and the Static engine's duty (only used while it runs)
    const int numEngines = sizeof( engineOptions ) / sizeof( engineOptions[0] );
    const int requestedEngine = doc["curEngine"] | curEngine;
    if( requestedEngine >= 0 && requestedEngine < numEngines && requestedEngine != curEngine ) {
        rlog.printf( "web: engine %s -> %s\n", engineOptions[curEngine].name, engineOptions[requestedEngine].name );
        curEngine = requestedEngine; // handleControl() resets the engine on its next run
    }
    if( curEngine == 4 && doc.containsKey( "staticDuty" ) ) {
        const float d = doc["staticDuty"] | curDutyPercent;
        if( isfinite( d ) && xSemaphoreTake( switchMutex, pdMS_TO_TICKS( 500 ) ) == pdTRUE ) {
            curDutyPercent = constrain( d, 0.0f, 100.0f );
            xSemaphoreGive( switchMutex );
            notifySwitchTask();
        }
    }

    int requestedChannel = doc["curChannel"] | curChannel;
    if( requestedChannel < -1 )
        requestedChannel = -1;
    if( requestedChannel >= numChannels )
        requestedChannel = -1;
    curChannel = requestedChannel;
    graphAll = ( curChannel == -1 );

    JsonArrayConst disabled = doc["disableChan"].as<JsonArrayConst>();

    for( int i = 0; i < NUM_COOLERS; i++ ) {
        if( i < disabled.size() )
            disableChan[i] = disabled[i].as<bool>();
    }

    saveSettings();
    server.send( 200, "application/json", "{\"ok\":true}" );
}

#define GRAPH_STORE_MAGIC UINT32_C( 0x52424731 ) /* "RBG1" */
// Version 2: version 1 saved only the first half of each float buffer (it
// sized them as int16), so a restore left the other half 0 C.
#define GRAPH_STORE_VERSION UINT32_C( 2 )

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
    float sum;
    float min;
    float max;
    float avg;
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
    if( bufferSize > SIZE_MAX / sizeof( float ) ) {
        return false;
    }

    *bytes = bufferSize * sizeof( float );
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
 * Does a saved graph have the same dimensions as the live one?
 */
static bool savedGraphMatches( const struct graph_store_graph &saved, const struct rbufGraph *graph ) {
    if( saved.maxScale != graph->maxScale )
        return false;
    if( saved.dataPoints != graph->dataPoints )
        return false;

    // the selected scale has to exist
    if( saved.curScale < 0 )
        return false;
    if( saved.curScale >= saved.maxScale )
        return false;

    return true;
}

/*
 * Is a saved ring buffer the same size as the live one, with its positions
 * inside it?
 */
static bool savedBufferMatches( const struct graph_store_buffer &saved, const struct rbuf *rb ) {
    if( saved.size != rb->size )
        return false;
    if( saved.head >= saved.size )
        return false;
    if( saved.count > saved.size )
        return false;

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

    bool ok = storeRead( blob, blobSize, &offset, &header, sizeof( header ) );
    if( ok ) {
        if( header.magic != GRAPH_STORE_MAGIC )
            ok = false;
        if( header.version != GRAPH_STORE_VERSION )
            ok = false;
        if( header.graphCount != static_cast<uint32_t>( num ) )
            ok = false;
    }

    /*
     * First pass: validate the entire blob and all dimensions before changing
     * any live graph.
     */
    for( int i = 0; i < num && ok; ++i ) {
        struct rbufGraph *graph = rbg[i];
        struct graph_store_graph graphRecord;

        ok = storeGraphIsUsable( graph );
        if( ok )
            ok = storeRead( blob, blobSize, &offset, &graphRecord, sizeof( graphRecord ) );
        if( ok )
            ok = savedGraphMatches( graphRecord, graph );
        if( !ok )
            break;

        for( int j = 0; j < graph->maxScale && ok; ++j ) {
            struct graph_store_buffer bufferRecord;
            size_t dataBytes;

            ok = storeRead( blob, blobSize, &offset, &bufferRecord, sizeof( bufferRecord ) );
            if( ok )
                ok = savedBufferMatches( bufferRecord, graph->rb[j] );
            if( ok )
                ok = storeBufferBytes( graph->rb[j]->size, &dataBytes );
            if( !ok )
                break;

            // the samples themselves have to fit in what's left of the file
            if( offset > blobSize || dataBytes > blobSize - offset ) {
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

    // the "Adjust cal" screen (coolerTests.h) takes the knob and all buttons
    if( adjustActive && !popupActive ) {
        // Take off whole detents only. Zeroing the count here threw away the
        // partial detent on every pass, so slow turns never added up to a step.
        const int32_t d = encoder.detents();
        if( d )
            encoder.setTicks( encoder.ticks() - d * 4 ); // 4 ticks per detent
        const bool a = encoder.takeButtonAPressed();
        const bool b = encoder.takeButtonBPressed();
        const bool c = encoder.takeButtonCPressed();
        adjustInput( (int)d, a, b, c, encoder.isButtonCHeld() );
        return;
    }
    encoder.takeButtonCPressed(); // back isn't used by the menu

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

// The software PWM that used to live here (softwarePwm(), msUntilNextPwmEdge())
// is gone: the pwm-switcher does the PWM in hardware now. See switchTask().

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

const char *directionName( int direction ) {
    if( direction >= 1 )
        return "RISING";
    if( direction <= -1 )
        return "FALLING";

    return "HOLDING";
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

    curTemp = tempC[CH_TOWER];

    // No valid tower reading (reader late, Wi-Fi drop, sensor fault): cool at 0 %
    // and don't feed NAN into the engine. A NAN in its filter never clears, and
    // the switcher rejects "nan" duties, which tripped its failsafe on 2026-12-14.
    // After a short gap the engine carries on where it was: a reader reboot
    // (about 8 s) used to zero the custom engine's integral, which had been
    // holding ~95 %, so the tower warmed while it wound back up. Only a gap
    // longer than ENGINE_RESET_GAP_MS starts the engine over from a clean setup.
    const unsigned long ENGINE_RESET_GAP_MS = 2UL * 60 * 1000;
    static bool hadNan = false;
    static unsigned long nanSince = 0;
    if( !isfinite( curTemp ) ) {
        if( !hadNan ) {
            rlog.printf( "%s %s: tower temp missing, coolers off until it returns\n", tStr( now ), engineName );
            nanSince = now;
        }
        hadNan = true;
        // The static engine's duty is the user's setting, there's nothing to
        // work it out from again. Zeroing it here left the coolers at 0 % for
        // good. safetyCheck() keeps them off while the reading is missing.
        if( curEngine != 4 )
            curDutyPercent = 0;
        return;
    }
    if( hadNan ) {
        hadNan = false;
        if( now - nanSince > ENGINE_RESET_GAP_MS ) {
            rlog.printf( "%s %s: tower temp back after %lus, restarting engine\n", tStr( now ), engineName, ( now - nanSince ) / 1000 );
            needsSetup = true;
        } else {
            rlog.printf( "%s %s: tower temp back after %lus, carrying on\n", tStr( now ), engineName, ( now - nanSince ) / 1000 );
        }
    }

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

    // tower slope in C per minute over the last minute (slopePerMin()), 0
    // until there is enough data; positive = warming. No engine uses it yet.
    const float slope = slopePerMin( CH_TOWER );
    double deltaT = isfinite( slope ) ? slope : 0.0;

    /* Call the actual engine and update the global curDutyPercent */
    float duty = engine( curTemp, oldTemp, error, deltaT );
    curDutyPercent = isfinite( duty ) ? constrain( duty, 0, 100 ) : 0;

    // I'm not really sure this matters, The switchTask wakes up on it's own pretty often
    // if( curDutyPercent != oldDutyPercent )
    //    notifySwitchTask();

    char settingsStr[80];
    snprintf( settingsStr, sizeof( settingsStr ), "(kBias:%.1f kP:%.1f kI:%.4f kD:%.1f WaterMark: %.2f)", kBias, kP, kI, kD, waterMark );

    char tempStr[20];
    snprintf( tempStr, sizeof( tempStr ), "%6.3fC/%5.2fC", curTemp, setPointT );

    char dutyStr[90];
    snprintf( dutyStr, sizeof( dutyStr ), "duty: %6.2f%% (%6.2f%%) error: %f slope: %.4fC/min", curDutyPercent, duty, error, deltaT );

    if( pidLog )
        rlog.printf( "%s %s %s %s %s\n", tStr( now ), engineName, tempStr, dutyStr, ( settingsChanged() ) ? settingsStr : "" );

    oldTemp = curTemp;
    oldDutyPercent = curDutyPercent;

    // store time for next cycle, must be at bottom
    last = now;
}

/**************/
/* customLoop */
/**************/

float kDelay = 30.0f;          // Sensor delay, seconds
float tempFilterAlpha = 0.25f; // Temp low-pass (~4 s tau at 1 s samples)
float rateFilterAlpha = 0.05f; // Rate low-pass
float maxSlewPctPerSec = 3.0f; // Output rate limit, %/s (0 = disabled)

/*
 * Returns cooling power 0.0 .. 100.0 percent.
 * Positive error = too warm = more cooling.
 * kBias is applied here (not in runEngine) so anti-windup sees the real output.
 * oldTemp, e, deltaT are unused (kept for logicEngine signature compatibility).
 */
float customEngine( float curTemp, float oldTemp, float e, double deltaT ) {
    static float iTerm = 0.0f;        // integral contribution, in % output
    static float tFilt = 0.0f;        // filtered temperature
    static float filteredRate = 0.0f; // °C/s
    static float lastOutput = 0.0f;
    static unsigned long previous_ms = 0;

#define HIST_SIZE 16
#define RATE_WINDOW 10 // samples (~10 s); must be < HIST_SIZE
    static float history[HIST_SIZE];
    static int histIdx = 0, histCount = 0;

    unsigned long now_ms = millis();

    /* ---------- setup / reset ---------- */
    if( needsSetup ) {
        previous_ms = now_ms;
        iTerm = 0.0f;
        tFilt = curTemp;
        filteredRate = 0.0f;
        histIdx = 0;
        histCount = 0;
        lastOutput = 0.0f;
        needsSetup = false;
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
    if( histCount < HIST_SIZE )
        histCount++;

    float rawRate = 0.0f;
    if( histCount > RATE_WINDOW ) {
        int oldIdx = ( histIdx - 1 - RATE_WINDOW + HIST_SIZE ) % HIST_SIZE;
        rawRate = ( tFilt - history[oldIdx] ) / ( RATE_WINDOW * dt );
    }
    filteredRate += rateFilterAlpha * ( rawRate - filteredRate );

    /* ---------- prediction & error ---------- */
    float predicted = tFilt + filteredRate * kDelay;
    float error = predicted - setPointT;

    /* ---------- PID terms ---------- */
    float pTerm = kP * error;
    float dTerm = kD * filteredRate; // D on measurement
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
    bool limitedLow = out < limited;
    bool updateIntegral = false;

    // not at a limit
    if( !limitedHigh && !limitedLow )
        updateIntegral = true;

    // held at the high limit: only take an error that brings the output down
    if( limitedHigh && error < 0.0f )
        updateIntegral = true;

    // held at the low limit: only take an error that brings the output up
    if( limitedLow && error > 0.0f )
        updateIntegral = true;

    if( updateIntegral )
        iTerm = iCand;

    if( pidLog )
        rlog.printf( "T:%.3f Tf:%.3f rate:%.5f pred:%.3f err:%.4f "
                     "P:%.1f I:%.1f D:%.1f B:%.1f out:%.1f lim:%.1f ",
                     curTemp, tFilt, filteredRate, predicted, error, pTerm, iTerm, dTerm, kBias, out, limited );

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

    Serial.printf( "rDuty: %f Dir: %d (%s) (%lu secs) ", duty, curDir, directionName( curDir ), ( now - dirLastChanged ) / 1000 );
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
    bool updateIntegral = false;

    // between 0 and 100 %
    if( candidateOutput >= 0.0f && candidateOutput <= 100.0f )
        updateIntegral = true;

    // over 100 %: only take an error that brings the output down
    if( candidateOutput > 100.0f && error < 0.0f )
        updateIntegral = true;

    // under 0 %: only take an error that brings the output up
    if( candidateOutput < 0.0f && error > 0.0f )
        updateIntegral = true;

    if( updateIntegral )
        integral = candidateIntegral;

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

        controlStarted = true;

        xSemaphoreGive( switchMutex );
    }

    // send the new duty to the pwm-switcher now instead of at its next poll
    notifySwitchTask();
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
    const float maxTemp = SAFETY_MAX_TEMP_C;
    const float minTemp = setPointM; // configured in the gem menu

    static unsigned long disableUntil[NUM_COOLERS]; // millis() when each cooler may come back on
    static unsigned long lastLog = 0;
    static unsigned long missingSince = 0; // when the current run of missing readings began, 0 = none
    static bool missingPopupShown = false;

    // A missing reading is usually a Wi-Fi hiccup or a reader restart and
    // clears by itself. The coolers still go off at once, but the popup only
    // shows if readings stay missing this long. A real temperature fault
    // (too hot, freeze limit) pops up straight away.
    const unsigned long MISSING_POPUP_MS = 30 * 1000;

    unsigned long now = millis();
    const unsigned long timeoutLength = 60 * 1000; // 60 seconds defrost/cooloff period

    // remoteTempTask() watchdog, see TEMP_TASK_STUCK_MS
    const uint32_t beat = remoteTempBeatMs;
    if( beat != 0 && now - beat > TEMP_TASK_STUCK_MS ) {
        snprintf( stuckNote, sizeof( stuckNote ), "remoteTempTask stuck %lus at: %s", (unsigned long)( ( now - beat ) / 1000 ), (const char *)remoteTempStep );
        stuckMagic = STUCK_MAGIC;
        for( int c = 0; c < NUM_COOLERS; c++ )
            disableChannel[c] = true;
        rlog.printf( "%s. Restarting\n", stuckNote );
        delay( 500 );
        ESP.restart();
    }
    // A missing reading needs no defrost or cool-off: the coolers come back this
    // long after the readings do. A temperature fault still gets timeoutLength.
    const unsigned long MISSING_HOLD_MS = 5 * 1000;

    // T0 cold tower, T1 Peltier cold out, T5 Peltier hot out and T7 radiator
    // out. T3 is the room air and isn't checked: losing it changes nothing. Each one covers all the coolers, so a fault on any of
    // them turns them all off. A missing or stale reading is NAN and counts as
    // a fault. T2-T4 are not checked.
    const int safetyChannels[] = { CH_TOWER, CH_COLD_OUT, CH_HOT_OUT, CH_RAD_OUT };

    // Every faulted sensor goes into one message, so the popup shows them all
    // (one popup per sensor used to leave only the last one, T7, on screen).
    static char buf[400];
    size_t len = 0;
    bool fault = false;
    bool tempFault = false;
    bool missing = false;
    bool allNan = true;

    for( int i : safetyChannels ) {
        const float temp = tempC[i];
        // Check the age here too, not only in remoteTempTask(): if that task
        // hangs, tempC[] keeps its last values and never goes NAN.
        const uint32_t lastUpdateMs = tempUpdatedMs[i];
        uint32_t ageMs = 0;
        bool tooOld = false;

        if( lastUpdateMs == 0 ) {
            // this sensor has never had a reading
            tooOld = true;
        } else {
            ageMs = millis() - lastUpdateMs;
            if( ageMs > TEMP_STALE_MS )
                tooOld = true;
        }

        bool noReading = false;
        if( !std::isfinite( temp ) ) {
            noReading = true;
        } else if( tooOld ) {
            noReading = true;
            snprintf( tempWhy[i], sizeof( tempWhy[i] ), "no update for %lu ms", (unsigned long)ageMs );
        }

        if( !noReading )
            allNan = false;

        // if too hot or too cold (frozen water block) turn off all the coolers
        bool sensorFault = false;
        if( noReading )
            sensorFault = true;
        if( temp >= maxTemp )
            sensorFault = true;
        if( temp <= minTemp )
            sensorFault = true;

        if( sensorFault ) {
            if( !fault )
                len = snprintf( buf, sizeof( buf ), "Coolers off (%lus after a temperature fault, %lus after readings return):\n", timeoutLength / 1000,
                                MISSING_HOLD_MS / 1000 );
            fault = true;
            if( noReading )
                missing = true;
            else
                tempFault = true;

            if( len < sizeof( buf ) ) {
                if( noReading )
                    len += snprintf( buf + len, sizeof( buf ) - len, "T%d %s no reading (%s)\n", i, channelName( i ), tempWhy[i] );
                else if( temp >= maxTemp )
                    len += snprintf( buf + len, sizeof( buf ) - len, "T%d %s too hot: %.2fC\n", i, channelName( i ), temp );
                else
                    len += snprintf( buf + len, sizeof( buf ) - len, "T%d %s at/below freeze limit: %.2fC\n", i, channelName( i ), temp );
            }

            // Never shortens a hold that's already running (a temperature
            // fault's 60 s is kept if a reading then also goes missing).
            unsigned long holdMs = timeoutLength;
            if( noReading )
                holdMs = MISSING_HOLD_MS;
            const unsigned long until = now + holdMs;

            for( int c = 0; c < NUM_COOLERS; c++ ) {
                if( !disableChannel[c] ) {
                    // this cooler was on, start a new hold
                    disableUntil[c] = until;
                } else {
                    // already held, only ever make the hold longer
                    const long extraMs = (long)( until - disableUntil[c] );
                    if( extraMs > 0 )
                        disableUntil[c] = until;
                }
                disableChannel[c] = true;
            }
        } // end error check
    }

    // switcher case temperature, see SWITCHER_MAX_TEMP_C. A missing reading
    // (no sensor fitted) is not a fault.
    {
        const float st = switcherTempC;
        bool switcherTooHot = false;
        if( isfinite( st ) ) {
            const uint32_t ageMs = millis() - switcherTempMs;
            if( ageMs < 30000 && st >= SWITCHER_MAX_TEMP_C )
                switcherTooHot = true;
        }

        if( switcherTooHot ) {
            if( !fault )
                len = snprintf( buf, sizeof( buf ), "Coolers off (%lus after a temperature fault, %lus after readings return):\n", timeoutLength / 1000,
                                MISSING_HOLD_MS / 1000 );
            fault = true;
            tempFault = true;
            if( len < sizeof( buf ) )
                len += snprintf( buf + len, sizeof( buf ) - len, "Switcher case too hot: %.1fC (fan?)\n", st );
            for( int c = 0; c < NUM_COOLERS; c++ ) {
                disableUntil[c] = now + timeoutLength;
                disableChannel[c] = true;
            }
        }
    }

    if( missing ) {
        if( !missingSince )
            missingSince = now;
    } else {
        missingSince = 0;
        missingPopupShown = false;
    }

    // log every fault, at most every 30 s while it lasts
    bool logNow = false;
    if( fault ) {
        if( lastLog == 0 )
            logNow = true; // first fault since boot
        if( now - lastLog > 30000 )
            logNow = true;
    }

    if( logNow ) {
        rlog.printf( "%s", buf );
        lastLog = now;
    }

    // Right after boot the readings haven't arrived yet, so every channel is
    // NAN. Keep the coolers off, but don't pop up a fault for it.
    bool bootNan = false;
    if( allNan && now < BOOT_NAN_POPUP_GRACE_MS )
        bootNan = true;

    // the popup for missing readings shows once, after MISSING_POPUP_MS
    bool showMissingPopup = missing;
    if( missingPopupShown )
        showMissingPopup = false;
    if( bootNan )
        showMissingPopup = false;
    if( now - missingSince < MISSING_POPUP_MS )
        showMissingPopup = false;

    if( tempFault && logNow ) {
        popUp( buf, false ); // can't be blocking or channel will not be turned off
    } else if( showMissingPopup ) {
        snprintf( buf + strnlen( buf, sizeof( buf ) ), sizeof( buf ) - strnlen( buf, sizeof( buf ) ), "(no readings for %lus)\n",
                  ( now - missingSince ) / 1000 );
        rlog.printf( "%s", buf );
        popUp( buf, false );
        missingPopupShown = true;
    }

    for( int i = 0; i < NUM_COOLERS; i++ ) {
        if( !disableChannel[i] )
            continue;

        // if the disable is old turn it off
        const long pastMs = (long)( now - disableUntil[i] );
        if( pastMs > 0 ) {
            disableChannel[i] = false;
            disableUntil[i] = 0;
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
    if( stuckMagic == STUCK_MAGIC ) {
        stuckNote[sizeof( stuckNote ) - 1] = 0;
        rlog.printf( "Last restart: %s\n", stuckNote );
        stuckMagic = 0;
    }

    // I2C for SH1106.
    Wire.begin( I2C_SDA, I2C_SCL );

    // A = knob click, B = confirm, C = back (used by "Adjust cal")
    encoder.begin( ENCODER_PIN_A, ENCODER_PIN_B, ENCODER_BUTTON, CONFIRM_BUTTON, BACK_BUTTON );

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
    tft.setRotation( 2 ); // 180 degrees, display is mounted upside down
    tft.fillScreen( BLACK );

    rlog.printf( "PSRAM found: %s, total: %u, free: %u\n", psramFound() ? "yes" : "no", (unsigned)ESP.getPsramSize(), (unsigned)ESP.getFreePsram() );

    if( !psramFound() || !canvasHTML.begin() ) {
        rlog.println( "CanvasHTML PSRAM allocation failed" );
        return;
    }

    loadSettings();    // load settings from non-volatile memory
    loadCalibration(); // the tests' heat-leak factors and NTC calibration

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
    menuPageMain.addMenuItem( menuItemVolts );
    menuPageMain.addMenuItem( menuItemVMax );

    for( int i = 0; i < NUM_COOLERS; i++ ) {
        snprintf( menuDisableChanLabel[i], sizeof( menuDisableChanLabel[i] ), "DisableC%d:", i + 1 );
        menuItemDisableChan[i] = new GEMItem( menuDisableChanLabel[i], disableChan[i], saveSettings );
        menuPageMain.addMenuItem( *menuItemDisableChan[i] );
    }

    menuPageMain.addMenuItem( menuItemSetPointM );
    menuPageMain.addMenuItem( menuItemWaterMark );
    menuPageMain.addMenuItem( menuItemVregAuto );
    menuPageMain.addMenuItem( menuItemVregVctl );
    menuPageMain.addMenuItem( menuItemPidLog );

    menuPageMain.addMenuItem( menuItemShowVreg );
    menuPageMain.addMenuItem( menuItemShowLogs );
    menuPageMain.addMenuItem( menuItemShowMem );
    menuPageMain.addMenuItem( menuItemClearGraphs );
    menuPageMain.addMenuItem( menuItemSaveGraphs );
    menuPageMain.addMenuItem( menuItemLoadGraphs );
    setupTestMenu();

    menu.setMenuPageCurrent( menuPageMain );

    menuItemSetPointT.setPrecision( 1 );
    menuItemVolts.setPrecision( 2 );
    menuItemVMax.setPrecision( 1 );
    menuItemSetPointM.setPrecision( 1 );
    menuItemWaterMark.setPrecision( 2 );

    menu.invertKeysDuringEdit();
    menu.init();
    menu.drawMenu();

    // Allocate the ring buffers for the graphs
    for( int i = 0; i < numChannels; i++ ) {
        // rlog.printf("Allocating ring buffer %d\n",i);
        // TFT_WIDTH
        rbg[i] = rbufGraphInit( maxScale /* maxScale */, DATAPOINTS /* int dataPoints */ );
        if( rbg[i] == NULL )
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
    if( 1 ) {
        rlog.println( "restoreGraphs started..." );
        bool restored = restoreGraphs( rbg, numChannels );
        rlog.println( "restoreGraphs finished." );

        // fill ring buffer with initial data otherwise we will get 0's when
        // graphing at first
        if( restored ) {
            rlog.println( "Using non volatile memory backup of graph data." );
        }
    }

    pngEnc(); // allocate the PNG encoder in PSRAM before any task can use it

    // The temperatures come over Wi-Fi, so connect now instead of at the end of setup()
    WiFi.mode( WIFI_STA );
    // Keep the radio awake. With the ESP32's default modem sleep the router
    // holds our packets until the next beacon (75-300 ms ping), and a dropped
    // one stalls a poll for the 3 s SYN resend.
    WiFi.setSleep( false );
    WiFi.setAutoReconnect( true );
    wifiBegin();
    lastWiFiAttemptMs = millis();

    rlog.println( "Connecting to Wi-Fi: " );
    rlog.println( WIFI_SSID );
    rlog.println( "MAC address: " );
    rlog.println( WiFi.macAddress() );

    printStaMac();

    // start polling the thermistor readers
    setupRemoteTempTask();
    setupFanTask();
    setupPowerTask();
    setupVregTask();

    // Start talking to the pwm-switcher right away. Until handleControl() has
    // run it sends 0 % to every cooler, which turns them off if this
    // controller was reset while they were running.
    setupSwitchTask();

    // Wait for a reading from every channel, but not forever. If a reader is
    // down its channels stay NAN, and safetyCheck() keeps the coolers off.
    const unsigned long waitStart = millis();
    while( !tempsReady && millis() - waitStart < 30000 )
        updatePleaseWait( tft, true, WAIT_BACKGROUND );

    if( !tempsReady ) {
        rlog.println( "Not every thermistor reader answered; starting anyway" );
        tempsReady = true;
    }

    tft.cls();

    if( !psramFound() ) {
        rlog.println( "PSRAM not found or not enabled" );
        abort();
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

    // regulator voltage under Duty, to two decimals
    float vNow = 0.0f;
    if( vregFresh() )
        vNow = vregVout;
    if( !isfinite( vNow ) )
        vNow = 0.0f;
    vNow = roundf( vNow * 100.0f ) / 100.0f;

    const bool voltsChanged = vNow != menuVolts;
    menuVolts = vNow;

    if( curDutyPercent != oldDutyPercent || voltsChanged ) {
        // Don't draw the menu over an open popup. The popup still gets the
        // knob, so hiding it left the knob dead until button A closed it.
        if( popupActive ) {
            popupDirty = true;
        } else {
            timer( "drawMenu", true );
            menu.drawMenu();
            timer( "drawMenu", false );
        }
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

Dec 12, 2026

The temperatures now come from a separate thermistor-reader board
(https://github.com/swalker2600/thermistor-reader): a D1 mini with an ADS1256
that reads 8 NTC thermistors, oversamples them and converts to degrees C. This
firmware no longer reads its own ADC pins. remoteTempTask() polls the reader's
/api/temps over Wi-Fi once a second. The old ADC code, oversampling, filtering
and calibration are gone (the version before this is peliter-ai-v12.ino.localadc).

The channels are now R0-R7: R0 tower (control input), R5 cold side and R6 hot
side of all four coolers, R7 tank. R1-R4 are only displayed. The graphs store
degrees C instead of millivolts. A missing or stale reading is NAN, and the
safety check turns all four coolers off until good readings come back.

Dec 14, 2026

The coolers are now switched by the 5 channel Wi-Fi pwm-switcher
(https://github.com/swalker2600/pwm-switcher) instead of GPIO pins on this
board. Each switcher channel drives one of the five peliters (C1-C5 on
CH0-CH4, set in SWITCHER_CH). The switcher's IRLB8721 MOSFETs switch fast, so
it does real hardware PWM at 1 kHz and the slow 2 second software PWM is gone.
switchTask() now sends the duty for every cooler to /api/set in one request
whenever it changes, and every 2 seconds anyway as a keepalive. A disabled
cooler (menu or safetyCheck) gets 0 %. All coolers get 0 % from boot until the
control engines have run once.

The controller can't turn the coolers off if it can't reach the switcher, so
set FAILSAFE_TIMEOUT_S on the switcher (10 s works with the 2 s keepalive).
The header lights turn orange when the switcher isn't answering, and the web
page shows each cooler's duty as the switcher reports it.

Later on Dec 14, 2026

Relabelled the eight temperature channels to match where the sensors really
are (see "Temperature channels" at the top): T0 cold tower, T1 hot tank, T2
between the radiators, T3 hot pump to Peltiers, T4 cold pump to Peltiers, T5
Peltiers to the top of the tower, T6 Peltiers to radiator 1, T7 radiator 2 to
the hot tank. The channel numbers didn't change, so the control (T0) and the
safety check (T0, T5, T6, T7) still watch the same sensors. The safety check
now also watches the hot tank (T1), with the same SAFETY_MAX_TEMP_C (40 C)
limit and fault/NAN handling as the others.

The temperature channels are now called T0-T7 (they were R0-R7) on the web
page and in the comments. The TFT and OLED keep their two letter names.

The web page now starts with a diagram of both coolant loops showing the live
reading at each sensor, a few temperature differences across the Peltiers and
radiators, and the speed of the four radiator fans. The fan speeds come from
the fan-controller's /status, polled by fanTask() every 2 seconds and served
to the page at /api/fans. FAN_HOST is the fan controller's address.

The diagram also shows the volts, amps and watts going to the Peltiers, read
from the power meter's /api/power by powerTask() every 2 seconds and served to
the page at /api/power. POWER_HOST is the power meter's address.

Dec 15, 2026

Added optional control of a ZK-6522 buck regulator on the Peltier supply,
through the vreg-modbus bridge (https://github.com/swalker2600/vreg-modbus)
at VREG_HOST (.55). vregTask() lowers the supply voltage while the tower is
steady so the duty sits between 88 and 97 %, and raises it when the duty is
pinned at 100 % and the tower is warm. A Peltier's self heating goes with the
square of its current, so a lower voltage at high duty cools more per watt
than a high voltage at partial duty. See "Supply voltage regulator" above for
the rules and limits (VREG_V_MIN 6 V, vregVMax 12 V by default). It's switched on and
off by "Auto supply voltage" on the web page, and the regulator's readings
are shown under the loop diagram (/api/vreg). It has no safety role: if the
regulator doesn't answer, nothing else changes.

Dec 18, 2026

T1 moved from the hot tank to the room air and is now the ambient
temperature, "AM" on the TFT and OLED (it read between T7 and T3 in the tank,
so it told us little). It's no longer in the safety check, so losing it
leaves the coolers alone. It replaces the fixed 22 C room temperature in the
tee heat-leak correction whenever it has a reading. The web page shows it as
"T1 Ambient (room)" in the diagram and the "Tower and room" graphs, with the
room minus tower and radiator out minus room differences.

Dec 24, 2026

The coolers are on the buck-switcher (.56): six low-side buck channels, each a
smooth DC output at about duty x supply, in place of the pwm-switcher (.52)
and the supply regulator (.55). Its channels count from 1, so the coolers are
CH1-CH5, and CH6 is sent 0 every time. VREG_HOST is "", which turns the
regulator code (auto voltage, voltage control) off; it stays in for now.

Dec 21, 2026 (sensors)

T3 moved from the room air into the hot tank, so the hot loop has a tee-free
reference like the tower's. The room temperature is now the reader's case
sensor (AHT10) less CASE_OFFSET_C (3.8 C), shown as "AM" on the web page's
diagram (the 9th value of /values).

The thermistors were rewired: T0 cold tower, T1 cold out, T2 cold in, T3
ambient, T4 hot in, T5 hot out, T6 between the radiators, T7 radiator out.
The cold side (T0-T2) is on 10k NTCs, which suit the reader's 39k dividers
best near 0 C. The code uses the CH_ names, so only the table, the web page's
lists and the tests' reference tables changed.

Dec 21, 2026

A "Tests" page in the GEM menu runs three calibration tests, with their
progress, live readings and results on the TFT in place of the graphs (see
coolerTests.h): a Peltier comparison (each Peltier alone, about 3.5 h), a
heat leak test that measures the tee sensors' leak factors, and a one-point
NTC calibration against a thermometer in each tank. The leak factors and NTC
corrections they measure are saved in Preferences ("vortexcal") and applied
to every reading; "Reset NTC cal" and "Reset leak cal" undo them.
*/
