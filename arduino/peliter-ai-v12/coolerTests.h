// Calibration tests, started from the GEM menu's "Tests" page. Progress, live
// readings and results show on the TFT in place of the graphs.
//
//  Peltier test   Compares the Peltiers' cooling with each other. All five
//                 share the cold block, so one Peltier running alone shows up
//                 as the water's drop across it, cold in - cold out. Each runs alone
//                 at 100 % for PT_SLICE_MS, in a shuffled order, between
//                 all-off slices, for PT_ROUNDS rounds. Only the last
//                 PT_SLICE_MS - PT_SETTLE_MS of a slice counts, and each
//                 Peltier's slice is compared with the off slices either side,
//                 which cancels the sensor offsets and the tank's drift.
//                 About 3.5 h.
//
//  Heat leak test Measures each tee sensor's heat-leak factor (leakK[]). Pulls
//                 the cold loop down to the setpoint, turns the Peltiers off and
//                 logs while the loops drift back to room temperature with the
//                 pumps running. A sensor reads water + k * (room - water), so
//                 fitting (reading - water) against (room - water) gives k.
//                 The radiator fans are turned off for the drift (and put back
//                 after it), so the hot loop cools slowly enough to fit too.
//                 The cold-loop tees (cold in, cold out) are fitted against the
//                 tower and the hot-loop tees against the hot tank (T3), which
//                 have no tees. The room is roomTempC(). Several hours.
//
//  NTC cal        One-point calibration of every thermistor against a
//                 thermometer. "NTC cal" turns the Peltiers off and waits for
//                 every sensor to settle (under NTC_STEADY_C_PER_MIN over
//                 NTC_WINDOW). Then read the thermometer in the cold and hot
//                 tanks, enter them as "Cold ref" and "Hot ref", and press
//                 "NTC measure" (which also skips the wait). It averages a
//                 minute of readings and works out each sensor's R25 correction
//                 (ntcLnF[]): the cold loop against the cold reference and the
//                 hot loop against the hot one. A channel with no reference
//                 (none now) would take the
//                 average of the others.
//
// The results are applied and saved when a test finishes. While a test runs it
// holds the engine (Static at 100 %), voltage control (on), auto voltage (off)
// and the cooler enables, and puts them back when it ends or is stopped.
// saveSettings() saves the held values, so a power cut mid-test comes back up
// with the user's own settings. The safety checks stay active throughout.

#pragma once

// ---------------------------------------------------------------- shared state

enum TestKind { TEST_NONE = 0, TEST_PELTIER, TEST_LEAK, TEST_NTC };
static const char *TEST_TITLE[] = { "", "PELTIER TEST", "HEAT LEAK TEST", "NTC CALIBRATION" };

volatile int testKind = TEST_NONE;
volatile bool testRunning = false;
volatile bool testStopReq = false;
volatile bool testScreen = false;     // the TFT shows the test screen instead of the graphs
volatile bool testScreenClear = true; // clear the TFT before the next draw

const int TEST_ROWS = 10;
const int TEST_COLS = 20; // characters per row at text size 2
static char testText[TEST_ROWS][TEST_COLS + 1];
static uint16_t testColor[TEST_ROWS];
static float testProgress = -1; // 0..1, < 0 = no bar
static SemaphoreHandle_t testMutex = nullptr;

static const uint16_t TEST_YELLOW = RGBto565( 255, 220, 0 );
static const uint16_t TEST_CYAN = RGBto565( 0, 220, 255 );
static const uint16_t TEST_ORANGE = RGBto565( 255, 140, 0 );

// row 3 is the progress bar
static void testRow( int row, uint16_t color, const char *fmt, ... ) {
    char buf[64];
    va_list ap;
    va_start( ap, fmt );
    vsnprintf( buf, sizeof( buf ), fmt, ap );
    va_end( ap );
    if( testMutex )
        xSemaphoreTake( testMutex, portMAX_DELAY );
    snprintf( testText[row], sizeof( testText[row] ), "%-20.20s", buf );
    testColor[row] = color;
    if( testMutex )
        xSemaphoreGive( testMutex );
}

static void testClearRows( int from ) {
    for( int r = from; r < TEST_ROWS; r++ )
        testRow( r, WHITE, "" );
}

static void testSetProgress( float p ) { testProgress = p < 0 ? -1 : constrain( p, 0.0f, 1.0f ); }

static const char *testDur( uint32_t ms ) {
    static char buf[16];
    const uint32_t s = ms / 1000;
    if( s >= 3600 )
        snprintf( buf, sizeof( buf ), "%luh%02lum", (unsigned long)( s / 3600 ), (unsigned long)( s / 60 % 60 ) );
    else
        snprintf( buf, sizeof( buf ), "%lu:%02lu", (unsigned long)( s / 60 ), (unsigned long)( s % 60 ) );
    return buf;
}

// ---------------------------------------------------------------- TFT

bool testScreenOn() { return testScreen; }
volatile bool adjustActive = false; // the "Adjust cal" screen has the knob
// how often graphTask redraws the test screen: quicker while the knob is in use
uint32_t testScreenPeriodMs() { return adjustActive ? 200 : 1000; }

// called by graphTask with displayMutex held
void drawTestScreen() {
    if( testScreenClear ) {
        tft.maskClear();
        tft.cls();
        testScreenClear = false;
    }
    drawHeader( tft );

    char rows[TEST_ROWS][TEST_COLS + 1];
    uint16_t colors[TEST_ROWS];
    xSemaphoreTake( testMutex, portMAX_DELAY );
    memcpy( rows, testText, sizeof( rows ) );
    memcpy( colors, testColor, sizeof( colors ) );
    const float p = testProgress;
    xSemaphoreGive( testMutex );

    for( int r = 0; r < TEST_ROWS; r++ ) {
        const int16_t y = 20 + r * 22;
        if( r == 3 ) {
            tft.fillRect( 0, y - 2, TFT_WIDTH, 20, BLACK );
            if( p >= 0 ) {
                const int16_t w = 170;
                tft.drawRect( 4, y, w, 14, WHITE );
                tft.fillRect( 6, y + 2, (int16_t)( ( w - 4 ) * p ), 10, GREEN );
                char pct[8];
                snprintf( pct, sizeof( pct ), "%3d%%", (int)( p * 100 + 0.5f ) );
                clearPrint( tft, pct, 4 + w + 8, y, WHITE, BLACK, 2, 0 );
            }
            continue;
        }
        clearPrint( tft, rows[r], 0, y, colors[r] ? colors[r] : WHITE, BLACK, 2, 2 );
    }
}

// ---------------------------------------------------------------- holding the controls

struct TestHeld {
    int engine;
    float duty;
    bool vregAuto, vregVctl;
    bool disable[NUM_COOLERS];
};
static TestHeld testHeld;
static volatile bool testHolding = false;

// saveSettings() asks this: while a test holds the controls it saves the
// user's own values instead of the test's
bool testHeldSettings( int &engine, float &duty, bool &vAuto, bool &vVctl, bool *disable ) {
    if( !testHolding )
        return false;
    engine = testHeld.engine;
    duty = testHeld.duty;
    vAuto = testHeld.vregAuto;
    vVctl = testHeld.vregVctl;
    for( int i = 0; i < NUM_COOLERS; i++ )
        disable[i] = testHeld.disable[i];
    return true;
}

static void testHold() {
    testHeld.engine = curEngine;
    testHeld.duty = curDutyPercent;
    testHeld.vregAuto = vregAuto;
    testHeld.vregVctl = vregVctl;
    for( int i = 0; i < NUM_COOLERS; i++ )
        testHeld.disable[i] = disableChan[i];
    testHolding = true;
}

// Run the coolers in on[] at 100 % on the regulator's full voltage, the rest
// off. Called on every sample so a change from the menu or web page doesn't
// stick.
static void testDrive( const bool *on ) {
    bool any = false, changed = false;
    for( int i = 0; i < NUM_COOLERS; i++ ) {
        if( on[i] )
            any = true;

        if( disableChan[i] != !on[i] ) {
            disableChan[i] = !on[i];
            changed = true;
        }
    }
    if( curEngine != 4 || !vregVctl || vregAuto )
        changed = true;
    curEngine = 4;
    vregAuto = false;
    vregVctl = true;
    curDutyPercent = any ? 100.0f : 0.0f;
    if( changed ) {
        notifySwitchTask();
        notifyHeaderTask();
    }
}

static void testDriveOnly( int cooler ) { // -1 = all off
    bool on[NUM_COOLERS];
    for( int i = 0; i < NUM_COOLERS; i++ )
        on[i] = i == cooler;
    testDrive( on );
}

static void testRelease() {
    curEngine = testHeld.engine;
    curDutyPercent = testHeld.duty;
    vregAuto = testHeld.vregAuto;
    vregVctl = testHeld.vregVctl;
    for( int i = 0; i < NUM_COOLERS; i++ )
        disableChan[i] = testHeld.disable[i];
    testHolding = false;
    notifySwitchTask();
    notifyHeaderTask();
}

// wait, false if the test was stopped
static bool testWait( uint32_t ms ) {
    const uint32_t t0 = millis();
    while( millis() - t0 < ms ) {
        if( testStopReq )
            return false;
        vTaskDelay( pdMS_TO_TICKS( 200 ) );
    }
    return !testStopReq;
}

// the power meter's readings, NAN when they're old
static float testAmps() {
    if( !isFresh( powerUpdatedMs, POWER_STALE_MS ) )
        return NAN;

    return powerAmps;
}

static float testWatts() {
    if( !isFresh( powerUpdatedMs, POWER_STALE_MS ) )
        return NAN;

    return powerWatts;
}

// ---------------------------------------------------------------- saved calibration

// ---------------------------------------------------------------- radiator fans

// The heat leak test turns the radiator fans off for its drift phase, with
// POST http://<fan controller>/set fan=N&duty=D. The fan controller saves the
// duty, so the user's duties are kept in Preferences ("fanHeld") until they're
// back: if the controller restarts mid-test, fanTask() puts them back.
static int16_t lkFanHeld[NUM_FANS];
static volatile bool lkFansHeld = false;

static bool fanSet( int fan, int duty ) {
    // begin() with our own WiFiClient: without one, HTTPClient brings in TLS
    // for https, about 90 KB of flash
    WiFiClient client;
    HTTPClient http;
    http.setConnectTimeout( 2000 );
    http.setTimeout( 2000 );
    if( !http.begin( client, String( "http://" ) + FAN_HOST + "/set" ) )
        return false;
    http.addHeader( "Content-Type", "application/x-www-form-urlencoded" );
    const int code = http.POST( "fan=" + String( fan ) + "&duty=" + String( duty ) );
    http.end();
    return code == HTTP_CODE_OK;
}

static bool fanSetRetry( int fan, int duty ) {
    for( int tries = 0; tries < 4; tries++ ) {
        if( fanSet( fan, duty ) )
            return true;
        vTaskDelay( pdMS_TO_TICKS( 500 ) );
    }
    return false;
}

static bool lkFansOff() {
    if( FAN_HOST[0] == '\0' || fanUpdatedMs == 0 || millis() - fanUpdatedMs > 15000 ) {
        rlog.println( "Heat leak test: no fan readings, leaving the fans alone" );
        return false;
    }
    for( int i = 0; i < NUM_FANS; i++ ) {
        lkFanHeld[i] = fanDuty[i];
        if( lkFanHeld[i] < 0 ) {
            rlog.println( "Heat leak test: a fan's duty is unknown, leaving the fans alone" );
            return false;
        }
    }
    if( prefs.begin( "vortexcal", false ) ) {
        prefs.putBytes( "fanHeld", lkFanHeld, sizeof( lkFanHeld ) );
        prefs.end();
    }
    lkFansHeld = true;
    bool ok = true;
    for( int i = 0; i < NUM_FANS; i++ )
        ok &= fanSetRetry( i, 0 );
    rlog.printf( "Heat leak test: radiator fans off (were %d %d %d %d %%)%s\n", lkFanHeld[0], lkFanHeld[1], lkFanHeld[2], lkFanHeld[3],
                 ok ? "" : ", but a fan didn't answer" );
    return ok;
}

static bool lkFansRestore() {
    if( !lkFansHeld )
        return true;
    bool ok = true;
    for( int i = 0; i < NUM_FANS; i++ )
        ok &= fanSetRetry( i, lkFanHeld[i] );
    if( !ok ) {
        rlog.println( "Heat leak test: couldn't put the fans back, will keep trying" );
        return false;
    }
    if( prefs.begin( "vortexcal", false ) ) {
        prefs.remove( "fanHeld" );
        prefs.end();
    }
    lkFansHeld = false;
    rlog.printf( "Heat leak test: radiator fans back to %d %d %d %d %%\n", lkFanHeld[0], lkFanHeld[1], lkFanHeld[2], lkFanHeld[3] );
    return true;
}

// fanTask() calls this after each good poll: puts the fans back if a test left
// them off (a restart mid-test, or a failed restore)
void testFanRestoreService() {
    if( lkFansHeld && !testRunning )
        lkFansRestore();
}

void loadCalibration() {
    for( int i = 0; i < numChannels; i++ )
        leakK[i] = TEE_LEAK_K[i];
    if( !prefs.begin( "vortexcal", true ) )
        return; // nothing saved yet
    if( prefs.getBytesLength( "fanHeld" ) == sizeof( lkFanHeld ) ) {
        prefs.getBytes( "fanHeld", lkFanHeld, sizeof( lkFanHeld ) );
        lkFansHeld = true; // fanTask() puts them back
        rlog.println( "calibration: a heat leak test left the fans off, putting them back" );
    }
    for( int i = 0; i < numChannels; i++ ) {
        char key[12];
        snprintf( key, sizeof( key ), "leakK%d", i );
        leakK[i] = prefs.getFloat( key, TEE_LEAK_K[i] );
        snprintf( key, sizeof( key ), "ntcLnF%d", i );
        ntcLnF[i] = prefs.getFloat( key, 0.0f );
        if( !isfinite( leakK[i] ) || leakK[i] < 0.0f || leakK[i] > 0.5f )
            leakK[i] = TEE_LEAK_K[i];
        if( !isfinite( ntcLnF[i] ) || fabsf( ntcLnF[i] ) > 1.0f )
            ntcLnF[i] = 0.0f;
    }
    prefs.end();
    String s = "calibration: leak k";
    for( int i = 0; i < numChannels; i++ )
        s += " " + String( leakK[i], 3 );
    s += ", NTC ln f";
    for( int i = 0; i < numChannels; i++ )
        s += " " + String( ntcLnF[i], 4 );
    rlog.println( s );
}

static void saveCalibration() {
    if( !prefs.begin( "vortexcal", false ) ) {
        rlog.println( "calibration: could not open Preferences" );
        return;
    }
    for( int i = 0; i < numChannels; i++ ) {
        char key[12];
        snprintf( key, sizeof( key ), "leakK%d", i );
        prefs.putFloat( key, leakK[i] );
        snprintf( key, sizeof( key ), "ntcLnF%d", i );
        prefs.putFloat( key, ntcLnF[i] );
    }
    prefs.end();
}

// ---------------------------------------------------------------- Peltier test

const int PT_ROUNDS = 6;
const uint32_t PT_START_MS = 10UL * 60 * 1000; // all off first: the blocks settle for minutes after cooling
const uint32_t PT_SLICE_MS = 3UL * 60 * 1000;
const uint32_t PT_SETTLE_MS = 60UL * 1000; // the start of each slice doesn't count
const uint32_t PT_POLL_MS = 5000;
const float PT_COLD_STOP_C = -6.0f; // don't freeze the cold block
const int PT_SLICES = 2 * NUM_COOLERS + 1;

struct PtSlice {
    int8_t on; // cooler, -1 = all off
    double dc, dh, a, w;
    uint16_t n;
};
static PtSlice ptS[PT_ROUNDS][PT_SLICES];

static void peltierResults( int rounds ) {
    double sig[NUM_COOLERS][PT_ROUNDS], amps[NUM_COOLERS][PT_ROUNDS], watts[NUM_COOLERS][PT_ROUNDS];
    int n[NUM_COOLERS] = {};
    for( int r = 0; r < rounds; r++ ) {
        for( int s = 1; s < PT_SLICES - 1; s += 2 ) {
            const PtSlice &p = ptS[r][s], &b0 = ptS[r][s - 1], &b1 = ptS[r][s + 1];
            if( p.on < 0 )
                continue; // no cooler ran in this slice
            if( p.n == 0 )
                continue; // no samples
            if( b0.n == 0 && b1.n == 0 )
                continue; // nothing on either side to compare with

            int nb = 0;
            double bdc = 0, ba = 0, bw = 0;
            for( const PtSlice *b : { &b0, &b1 } )
                if( b->n ) {
                    bdc += b->dc / b->n;
                    ba += b->a / b->n;
                    bw += b->w / b->n;
                    nb++;
                }
            bdc /= nb;
            ba /= nb;
            bw /= nb;
            const double a = p.a / p.n - ba;
            if( a < 1.0 )
                continue; // it never came on (switcher unreachable?)
            const int c = p.on;
            sig[c][n[c]] = p.dc / p.n - bdc;
            amps[c][n[c]] = a;
            watts[c][n[c]] = p.w / p.n - bw;
            n[c]++;
        }
    }
    double mean[NUM_COOLERS], se[NUM_COOLERS], ma[NUM_COOLERS], mw[NUM_COOLERS], avg = 0;
    int have = 0;
    for( int c = 0; c < NUM_COOLERS; c++ ) {
        mean[c] = ma[c] = mw[c] = se[c] = NAN;
        if( !n[c] )
            continue;
        double s = 0, sa = 0, sw = 0;
        for( int i = 0; i < n[c]; i++ ) {
            s += sig[c][i];
            sa += amps[c][i];
            sw += watts[c][i];
        }
        mean[c] = s / n[c];
        ma[c] = sa / n[c];
        mw[c] = sw / n[c];
        double v = 0;
        for( int i = 0; i < n[c]; i++ )
            v += ( sig[c][i] - mean[c] ) * ( sig[c][i] - mean[c] );
        se[c] = n[c] > 1 ? sqrt( v / ( n[c] - 1 ) / n[c] ) : NAN;
        avg += mean[c];
        have++;
    }
    if( !have ) {
        testRow( 4, TEST_ORANGE, "no usable rounds" );
        return;
    }
    avg /= have;
    double worstSe = 0;
    rlog.println( "Peltier test results (cooling vs average, amps, cold drop per watt):" );
    for( int c = 0; c < NUM_COOLERS; c++ ) {
        if( !n[c] ) {
            testRow( 5 + c, GREY, "C%d  no data", c + 1 );
            continue;
        }
        const double rel = mean[c] / avg * 100.0;
        if( isfinite( se[c] ) )
            worstSe = max( worstSe, se[c] / avg * 100.0 );

        // weak coolers orange, strong ones cyan
        uint16_t col = WHITE;
        if( rel < 92 )
            col = TEST_ORANGE;
        if( rel > 108 )
            col = TEST_CYAN;

        testRow( 5 + c, col, "C%d %4.0f%% %4.2fA %4.2f", c + 1, rel, ma[c], mean[c] / mw[c] * 1000.0 );
        rlog.printf( "  C%d: %.0f%% (drop %.3f C +/- %.3f, %d rounds), %.2f A, %.1f W, %.2f mC/W\n", c + 1, rel, mean[c], se[c], n[c], ma[c], mw[c],
                     mean[c] / mw[c] * 1000.0 );
    }
    testRow( 4, TEST_YELLOW, "cool%% amps mC/W +-%.0f%%", ceil( worstSe ) );
}

static void peltierTest() {
    memset( ptS, 0, sizeof( ptS ) );
    const uint32_t total = PT_START_MS + (uint32_t)PT_ROUNDS * PT_SLICES * PT_SLICE_MS;
    const uint32_t t0 = millis();
    int doneRounds = 0;

    testRow( 1, WHITE, "all off to settle" );
    while( millis() - t0 < PT_START_MS ) {
        testDriveOnly( -1 );
        testRow( 2, WHITE, "start in %s", testDur( PT_START_MS - ( millis() - t0 ) ) );
        testSetProgress( ( millis() - t0 ) / (float)total );
        if( !testWait( PT_POLL_MS ) )
            break;
    }

    for( int r = 0; r < PT_ROUNDS && !testStopReq; r++ ) {
        // shuffled order, an off slice before each cooler and one at the end
        int order[NUM_COOLERS];
        for( int i = 0; i < NUM_COOLERS; i++ )
            order[i] = i;
        for( int i = NUM_COOLERS - 1; i > 0; i-- ) {
            const int j = esp_random() % ( i + 1 );
            std::swap( order[i], order[j] );
        }
        for( int s = 0; s < PT_SLICES; s++ )
            ptS[r][s].on = ( s % 2 ) ? order[s / 2] : -1;

        for( int s = 0; s < PT_SLICES && !testStopReq; s++ ) {
            PtSlice &p = ptS[r][s];
            const uint32_t s0 = millis();
            while( millis() - s0 < PT_SLICE_MS ) {
                testDriveOnly( p.on );
                const float dc = calTempC[CH_COLD_IN] - calTempC[CH_COLD_OUT];
                const float dh = calTempC[CH_HOT_OUT] - calTempC[CH_HOT_IN];
                const float a = testAmps(), w = testWatts();

                const uint32_t sliceMs = millis() - s0;
                bool useSample = true;
                if( sliceMs < PT_SETTLE_MS )
                    useSample = false; // still settling
                if( !isfinite( dc ) || !isfinite( dh ) )
                    useSample = false;
                if( !isfinite( a ) || !isfinite( w ) )
                    useSample = false;

                if( useSample ) {
                    p.dc += dc;
                    p.dh += dh;
                    p.a += a;
                    p.w += w;
                    p.n++;
                }
                if( min( (float)calTempC[CH_COLD_IN], (float)calTempC[CH_COLD_OUT] ) < PT_COLD_STOP_C ) {
                    testRow( 4, TEST_ORANGE, "cold side too cold" );
                    rlog.println( "Peltier test: cold side under the limit, stopping" );
                    testStopReq = true;
                    break;
                }
                const uint32_t el = millis() - t0;
                if( p.on >= 0 )
                    testRow( 1, WHITE, "round %d/%d C%d on", r + 1, PT_ROUNDS, p.on + 1 );
                else
                    testRow( 1, WHITE, "round %d/%d all off", r + 1, PT_ROUNDS );
                testRow( 2, WHITE, "slice %s left", testDur( PT_SLICE_MS - ( millis() - s0 ) ) );
                testSetProgress( el / (float)total );
                if( isfinite( dc ) )
                    testRow( 4, TEST_CYAN, "drop %.3fC %.2fA", dc, isfinite( a ) ? a : 0.0f );
                if( !testWait( PT_POLL_MS ) )
                    break;
            }
        }
        if( !testStopReq ) {
            doneRounds = r + 1;
            peltierResults( doneRounds ); // results so far, after every round
        }
    }
    if( testStopReq && doneRounds == 0 ) {
        testRow( 4, TEST_ORANGE, "stopped, no results" );
        return;
    }
    peltierResults( doneRounds );
    testRow( 2, WHITE, "%d rounds", doneRounds );
}

// ---------------------------------------------------------------- heat leak test

const uint32_t LK_PULL_MAX_MS = 6UL * 3600 * 1000;
const uint32_t LK_DRIFT_MAX_MS = 10UL * 3600 * 1000;
const float LK_END_GAP_C = 2.0f; // stop once the cold loop is this close to the room
const float LK_MIN_X_C = 1.0f;   // only use samples at least this far from the room
const uint32_t LK_POLL_MS = 10000;
// reference for each channel's water temperature: -1 = not fitted
// T0 CT, T1 CO, T2 CI, T3 HT, T4 HI, T5 HO, T6 RM, T7 RO
static const int LK_REF[numChannels] = { -1, CH_TOWER, CH_TOWER, -1, CH_HOT_TANK, CH_HOT_TANK, CH_HOT_TANK, CH_HOT_TANK };

struct LkFit {
    double n, sx, sy, sxx, sxy, syy, xmin, xmax;
};

static void leakTest() {
    // 1: pull down with the coolers the user had enabled (all, if none)
    bool on[NUM_COOLERS];
    bool any = false;
    for( int i = 0; i < NUM_COOLERS; i++ ) {
        on[i] = !testHeld.disable[i];
        if( on[i] )
            any = true;
    }
    if( !any ) {
        for( int i = 0; i < NUM_COOLERS; i++ )
            on[i] = true;
    }
    // the user's setpoint, but never within 0.5 C of the coolant's freezing point
    const float target = max( (float)setPointT, (float)setPointM + 0.5f );
    const float tStart = tempC[CH_TOWER];
    const uint32_t p0 = millis();
    testRow( 1, WHITE, "pulling down" );
    while( !testStopReq ) {
        const float t = tempC[CH_TOWER];
        if( isfinite( t ) && t <= target )
            break;
        if( millis() - p0 > LK_PULL_MAX_MS ) {
            rlog.println( "Heat leak test: pull-down timed out, carrying on from here" );
            break;
        }
        testDrive( on );
        testRow( 2, WHITE, "CT %.1fC -> %.1fC", t, target );
        if( isfinite( t ) && isfinite( tStart ) && tStart > target )
            testSetProgress( 0.3f * ( tStart - t ) / ( tStart - target ) );
        testWait( LK_POLL_MS );
    }
    if( testStopReq ) {
        testRow( 4, TEST_ORANGE, "stopped" );
        return;
    }

    // 2: coolers off, log the drift back to room temperature
    LkFit f[numChannels] = {};
    for( auto &x : f ) {
        x.xmin = 1e9;
        x.xmax = -1e9;
    }
    const bool fansOff = lkFansOff();
    const uint32_t d0 = millis();
    float gap0 = NAN;
    testRow( 1, WHITE, fansOff ? "drift, fans off" : "drift, fans on" );
    while( !testStopReq && millis() - d0 < LK_DRIFT_MAX_MS ) {
        testDriveOnly( -1 );
        const float room = roomTempC();
        for( int i = 0; i < numChannels; i++ ) {
            const int ref = LK_REF[i];
            if( ref < 0 )
                continue; // this channel has no reference sensor
            if( !isfinite( room ) )
                continue;
            if( !isfinite( calTempC[i] ) )
                continue;
            if( !isfinite( calTempC[ref] ) )
                continue;

            const float kr = leakK[ref];
            const double water = ( calTempC[ref] - kr * room ) / ( 1.0 - kr );
            const double x = room - water, y = calTempC[i] - water;
            if( fabs( x ) < LK_MIN_X_C )
                continue;
            LkFit &a = f[i];
            a.n++;
            a.sx += x;
            a.sy += y;
            a.sxx += x * x;
            a.sxy += x * y;
            a.syy += y * y;
            a.xmin = min( a.xmin, x );
            a.xmax = max( a.xmax, x );
        }
        const float gap = room - calTempC[CH_TOWER];
        if( isfinite( gap ) ) {
            if( !isfinite( gap0 ) )
                gap0 = gap;
            testRow( 2, WHITE, "gap %.1fC  %s", gap, testDur( millis() - d0 ) );
            if( gap0 > LK_END_GAP_C )
                testSetProgress( 0.3f + 0.7f * ( gap0 - gap ) / ( gap0 - LK_END_GAP_C ) );
            if( gap < LK_END_GAP_C )
                break;
        }
        // live: each tee's offset from its loop's reference
        testRow( 4, TEST_CYAN, "room %5.2f CT %5.2f", room, (float)calTempC[CH_TOWER] );
        testRow( 5, TEST_CYAN, "CO-CT %+6.3f", calTempC[CH_COLD_OUT] - calTempC[CH_TOWER] );
        testRow( 6, TEST_CYAN, "CI-CT %+6.3f", calTempC[CH_COLD_IN] - calTempC[CH_TOWER] );
        testRow( 7, TEST_CYAN, "HI-HT %+6.3f", calTempC[CH_HOT_IN] - calTempC[CH_HOT_TANK] );
        testRow( 8, TEST_CYAN, "HO-HT %+6.3f", calTempC[CH_HOT_OUT] - calTempC[CH_HOT_TANK] );
        testRow( 9, TEST_CYAN, "RO-HT %+6.3f", calTempC[CH_RAD_OUT] - calTempC[CH_HOT_TANK] );
        testWait( LK_POLL_MS );
    }
    lkFansRestore();

    // 3: fit and apply
    // six fitted channels: rows 4-9, the summary goes on row 2
    testClearRows( 4 );
    int row = 4, applied = 0;
    rlog.println( "Heat leak test results:" );
    for( int i = 0; i < numChannels && row < TEST_ROWS; i++ ) {
        if( LK_REF[i] < 0 )
            continue;
        const LkFit &a = f[i];
        const double den = a.n * a.sxx - a.sx * a.sx;
        if( a.n < 60 || den <= 0 || a.xmax - a.xmin < 4.0 ) {
            testRow( row++, GREY, "%s too little data", channelName( i ) );
            rlog.printf( "  %s: not enough data (%d samples, %.1f C range)\n", channelName( i ), (int)a.n, a.n ? a.xmax - a.xmin : 0.0 );
            continue;
        }
        const double k = ( a.n * a.sxy - a.sx * a.sy ) / den;
        const double b = ( a.sy - k * a.sx ) / a.n;
        const double dy = a.n * a.syy - a.sy * a.sy;
        const double r2 = dy > 0 ? ( a.n * a.sxy - a.sx * a.sy ) * ( a.n * a.sxy - a.sx * a.sy ) / ( den * dy ) : 0;

        // only use a believable factor from a good fit. Written so that a NAN
        // fails the checks too.
        bool ok = false;
        if( k >= 0 && k <= 0.3 ) {
            if( r2 >= 0.8 )
                ok = true;
        }

        rlog.printf( "  %s: k %.4f (was %.4f), offset %+.3f C, r2 %.3f, %d samples, %.1f C range%s\n", channelName( i ), k, leakK[i], b, r2, (int)a.n,
                     a.xmax - a.xmin, ok ? "" : " - not applied" );
        if( ok ) {
            leakK[i] = (float)k;
            applied++;
        }
        testRow( row++, ok ? WHITE : TEST_ORANGE, "%s k%5.1f%% r2 %.2f", channelName( i ), k * 100, r2 );
    }
    if( applied )
        saveCalibration();
    testRow( 2, TEST_YELLOW, "%d applied, saved", applied );
}

// ---------------------------------------------------------------- NTC calibration

float ntcRefCold = 20.0f;            // thermometer in the cold tank, entered in the menu
float ntcRefHot = 20.0f;             // thermometer in the hot tank
volatile bool ntcMeasureReq = false; // "NTC measure" pressed
const uint32_t NTC_AVG_MS = 60UL * 1000;
const float NTC_STEADY_C_PER_MIN = 0.02f; // settled: every sensor moving less than this
const int NTC_WINDOW = 60;                // samples in the settling slope, every NTC_SAMPLE_MS
const uint32_t NTC_SAMPLE_MS = 10000;     // so the slope is over 10 minutes
const uint32_t NTC_SETTLE_MAX_MS = 4UL * 3600 * 1000;
// 1 = cold tank reference, 2 = hot tank, 0 = none (takes the average)
// T0 CT, T1 CO, T2 CI, T3 HT, T4 HI, T5 HO, T6 RM, T7 RO
static const uint8_t NTC_GROUP[numChannels] = { 1, 1, 1, 2, 2, 2, 2, 2 };

// least-squares slope in C per minute of the last `count` samples of a ring
static float ntcSlope( const float *ring, int head, int count ) {
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    int n = 0;
    for( int j = 0; j < count; j++ ) {
        const float y = ring[( head - count + j + NTC_WINDOW ) % NTC_WINDOW];
        if( !isfinite( y ) )
            continue;
        const double x = j * ( NTC_SAMPLE_MS / 60000.0 );
        sx += x;
        sy += y;
        sxx += x * x;
        sxy += x * y;
        n++;
    }
    const double den = n * sxx - sx * sx;
    if( n < 6 )
        return NAN; // not enough samples
    if( den <= 0 )
        return NAN;

    return (float)( ( n * sxy - sx * sy ) / den );
}

static void ntcTest() {
    // 1: Peltiers off, wait for every sensor to settle
    static float ring[numChannels][NTC_WINDOW];
    int head = 0, count = 0;
    const uint32_t s0 = millis();
    ntcMeasureReq = false;
    testRow( 1, WHITE, "Peltiers off, settle" );
    while( !testStopReq && !ntcMeasureReq ) {
        testDriveOnly( -1 );
        for( int i = 0; i < numChannels; i++ )
            ring[i][head] = rawTempC[i];
        head = ( head + 1 ) % NTC_WINDOW;
        count = min( count + 1, NTC_WINDOW );
        float worst = 0;
        int worstCh = -1;
        for( int i = 0; i < numChannels; i++ ) {
            const float sl = ntcSlope( ring[i], head, count );
            if( isfinite( sl ) && fabsf( sl ) >= fabsf( worst ) ) {
                worst = sl;
                worstCh = i;
            }
        }
        const uint32_t el = millis() - s0;
        testRow( 2, WHITE, "off %s", testDur( el ) );
        if( worstCh >= 0 )
            testRow( 4, TEST_CYAN, "%s %+.3fC/min", channelName( worstCh ), worst );
        testRow( 5, WHITE, "CT%6.2f HT%6.2f", (float)rawTempC[CH_TOWER], (float)rawTempC[CH_HOT_TANK] );
        testRow( 7, GREY, "NTC measure: skip" );
        testRow( 8, GREY, "the wait" );

        // steady when even the fastest changing sensor is slow enough
        bool steady = false;
        if( worstCh >= 0 && fabsf( worst ) < NTC_STEADY_C_PER_MIN )
            steady = true;

        // the bar stops at 90 % until the sensors are steady
        float progress = count / (float)NTC_WINDOW;
        if( !steady )
            progress *= 0.9f;
        testSetProgress( progress );

        if( steady && count == NTC_WINDOW )
            break;
        if( el > NTC_SETTLE_MAX_MS ) {
            testRow( 4, TEST_ORANGE, "not settled in %s", testDur( NTC_SETTLE_MAX_MS ) );
            break;
        }
        for( uint32_t w = 0; w < NTC_SAMPLE_MS && !testStopReq && !ntcMeasureReq; w += 200 )
            vTaskDelay( pdMS_TO_TICKS( 200 ) );
    }
    if( testStopReq ) {
        testRow( 4, TEST_ORANGE, "stopped, not applied" );
        return;
    }

    // 2: wait for the thermometer readings, unless "NTC measure" was already pressed
    if( !ntcMeasureReq ) {
        testSetProgress( -1 );
        testRow( 1, GREEN, "settled" );
        testRow( 7, TEST_YELLOW, "set Cold & Hot ref," );
        testRow( 8, TEST_YELLOW, "press NTC measure" );
        while( !testStopReq && !ntcMeasureReq ) {
            testDriveOnly( -1 );
            testRow( 2, WHITE, "ref C%5.1f H%5.1f", ntcRefCold, ntcRefHot );
            testRow( 5, WHITE, "CT%6.2f HT%6.2f", (float)rawTempC[CH_TOWER], (float)rawTempC[CH_HOT_TANK] );
            testRow( 6, WHITE, "CI%6.2f HO%6.2f", (float)rawTempC[CH_COLD_IN], (float)rawTempC[CH_HOT_OUT] );
            vTaskDelay( pdMS_TO_TICKS( 1000 ) );
        }
        if( testStopReq ) {
            testRow( 4, TEST_ORANGE, "stopped, not applied" );
            return;
        }
    }
    testClearRows( 4 );

    // 3: average a minute and apply
    double sum[numChannels] = {}, first[numChannels] = {}, last[numChannels] = {};
    int n[numChannels] = {}, nf[numChannels] = {}, nl[numChannels] = {};
    const uint32_t t0 = millis();
    testRow( 1, WHITE, "cold %.1f hot %.1f", ntcRefCold, ntcRefHot );
    while( !testStopReq && millis() - t0 < NTC_AVG_MS ) {
        testDriveOnly( -1 );
        const uint32_t el = millis() - t0;
        for( int i = 0; i < numChannels; i++ ) {
            const float r = rawTempC[i];
            if( !isfinite( r ) )
                continue;
            sum[i] += r;
            n[i]++;
            if( el < 15000 ) {
                first[i] += r;
                nf[i]++;
            } else if( el > NTC_AVG_MS - 15000 ) {
                last[i] += r;
                nl[i]++;
            }
        }
        testRow( 2, WHITE, "averaging %s", testDur( NTC_AVG_MS - el ) );
        testSetProgress( el / (float)NTC_AVG_MS );
        testWait( 2000 );
    }
    if( testStopReq ) {
        testRow( 4, TEST_ORANGE, "stopped, not applied" );
        return;
    }

    float lnf[numChannels];
    double lsum = 0;
    int lcount = 0;
    char unsteady[40] = "";
    for( int i = 0; i < numChannels; i++ ) {
        lnf[i] = NAN;
        if( !n[i] )
            continue;
        if( nf[i] && nl[i] ) {
            const float slope = ( last[i] / nl[i] - first[i] / nf[i] ) / ( ( NTC_AVG_MS - 15000 ) / 60000.0f );
            if( fabsf( slope ) > NTC_STEADY_C_PER_MIN && strlen( unsteady ) < 30 ) {
                strcat( unsteady, " " );
                strcat( unsteady, channelName( i ) );
            }
        }
        if( NTC_GROUP[i] == 0 )
            continue;
        const double ref = NTC_GROUP[i] == 1 ? ntcRefCold : ntcRefHot;
        // the reader's reading uses its R25; the true R25 is f times that:
        // 1/T_true = 1/T_read - ln(f)/B
        lnf[i] = (float)( NTC_B * ( 1.0 / ( sum[i] / n[i] + 273.15 ) - 1.0 / ( ref + 273.15 ) ) );
        lsum += lnf[i];
        lcount++;
    }
    if( !lcount ) {
        testRow( 4, TEST_ORANGE, "no readings" );
        return;
    }
    const float lavg = lsum / lcount;
    rlog.printf( "NTC calibration against cold %.2f C, hot %.2f C:\n", ntcRefCold, ntcRefHot );
    for( int i = 0; i < numChannels; i++ ) {
        if( !n[i] )
            continue;
        if( !isfinite( lnf[i] ) )
            lnf[i] = lavg;
        const float raw = sum[i] / n[i];
        const float old = ntcCorrect( i, raw );
        ntcLnF[i] = lnf[i];
        const float now = ntcCorrect( i, raw );
        rlog.printf( "  %s: reader %.3f C, was %.3f C, now %.3f C (R25 x %.4f)%s\n", channelName( i ), raw, old, now, expf( lnf[i] ),
                     NTC_GROUP[i] ? "" : " (average)" );
    }
    saveCalibration();
    // two channels a row: the correction at this temperature
    for( int r = 0; r < 4; r++ ) {
        const int a = r * 2, b = r * 2 + 1;
        const float ca = n[a] ? ntcCorrect( a, sum[a] / n[a] ) - sum[a] / n[a] : NAN;
        const float cb = n[b] ? ntcCorrect( b, sum[b] / n[b] ) - sum[b] / n[b] : NAN;
        testRow( 5 + r, WHITE, "%s%+5.2f %s%+5.2f", channelName( a ), ca, channelName( b ), cb );
    }
    if( unsteady[0] )
        testRow( 4, TEST_ORANGE, "moving:%s", unsteady );
    else
        testRow( 4, TEST_YELLOW, "applied, saved" );
    testRow( 9, GREY, "" );
}

// ---------------------------------------------------------------- task and menu

void hideTestScreen();

static void testTask( void *param ) {
    const int kind = (int)(intptr_t)param;
    rlog.printf( "%s started\n", TEST_TITLE[kind] );
    testHold();
    if( kind == TEST_PELTIER )
        peltierTest();
    else if( kind == TEST_LEAK )
        leakTest();
    else if( kind == TEST_NTC )
        ntcTest();
    testRelease();
    testSetProgress( testStopReq ? -1 : 1 );
    if( testStopReq ) {
        testRow( 1, TEST_ORANGE, "stopped" );
        rlog.printf( "%s stopped\n", TEST_TITLE[kind] );
    } else {
        testRow( 1, GREEN, "done" );
        rlog.printf( "%s done\n", TEST_TITLE[kind] );
    }
    testRunning = false;
    // a stopped test goes back to the graphs after a moment; a finished one
    // keeps its results on screen until "Hide test"
    if( testStopReq ) {
        vTaskDelay( pdMS_TO_TICKS( 3000 ) );
        if( !testRunning )
            hideTestScreen();
    }
    vTaskDelete( nullptr );
}

static void startTest( int kind ) {
    if( testRunning ) {
        popUp( String( TEST_TITLE[testKind] ) + "\nis running.\nStop it first.", false );
        return;
    }
    if( !testMutex )
        testMutex = xSemaphoreCreateMutex();
    testKind = kind;
    testStopReq = false;
    testRunning = true;
    for( int r = 0; r < TEST_ROWS; r++ )
        testRow( r, WHITE, "" );
    testRow( 0, TEST_YELLOW, "%s", TEST_TITLE[kind] );
    testRow( 1, WHITE, "starting" );
    testSetProgress( 0 );
    testScreenClear = true;
    testScreen = true;
    if( xTaskCreate( testTask, "coolerTest", 8192, (void *)(intptr_t)kind, 1, nullptr ) != pdPASS ) {
        testRunning = false;
        testRow( 1, TEST_ORANGE, "could not start" );
    }
}

void startPeltierTest() { startTest( TEST_PELTIER ); }
void startLeakTest() { startTest( TEST_LEAK ); }
void startNtcTest() { startTest( TEST_NTC ); }

// take the NTC readings now: after the settling wait, or instead of it
void ntcMeasure() {
    if( testRunning && testKind == TEST_NTC ) {
        ntcMeasureReq = true;
        testScreenClear = true;
        testScreen = true;
    } else {
        popUp( "Start NTC cal first:\nit turns the Peltiers\noff and waits for\nthe loops to settle.", false );
    }
}

void stopTest() {
    if( testRunning ) {
        testStopReq = true;
        testRow( 1, TEST_ORANGE, "stopping..." );
        testScreen = true;
    } else {
        popUp( "No test is running.", false );
    }
}

void showTestScreen() {
    if( testKind == TEST_NONE ) {
        popUp( "No test has run\nsince start-up.", false );
        return;
    }
    testScreenClear = true;
    testScreen = true;
}

void hideTestScreen() {
    testScreen = false;
    needClear = true;
    if( xSemaphoreTake( displayMutex, pdMS_TO_TICKS( 500 ) ) == pdTRUE ) {
        tft.maskClear();
        tft.cls();
        xSemaphoreGive( displayMutex );
    }
}

void resetNtcCal() {
    for( int i = 0; i < numChannels; i++ )
        ntcLnF[i] = 0;
    saveCalibration();
    rlog.println( "NTC calibration reset" );
    popUp( "NTC calibration\nreset: readings are\nthe reader's own.", false );
}

void resetLeakCal() {
    for( int i = 0; i < numChannels; i++ )
        leakK[i] = TEE_LEAK_K[i];
    saveCalibration();
    rlog.println( "heat leak factors reset to the defaults" );
    popUp( "Heat leak factors\nreset to the\nbuilt-in defaults.", false );
}

GEMPage menuPageTests( "Tests" );
GEMItem menuItemTestsLink( "Tests", menuPageTests );
GEMItem menuItemPeltierTest( "Peltier test", startPeltierTest );
GEMItem menuItemLeakTest( "Heat leak test", startLeakTest );
GEMSpinnerBoundariesFloat ntcRefBounds = { .step = 0.1, .min = -10.0, .max = 40.0 };
GEMSpinner ntcRefColdSpinner( ntcRefBounds );
GEMSpinner ntcRefHotSpinner( ntcRefBounds );
GEMItem menuItemNtcRefCold( "Cold ref:", ntcRefCold, ntcRefColdSpinner );
GEMItem menuItemNtcRefHot( "Hot ref:", ntcRefHot, ntcRefHotSpinner );
GEMItem menuItemNtcTest( "NTC cal", startNtcTest );
GEMItem menuItemNtcMeasure( "NTC measure", ntcMeasure );
GEMItem menuItemStopTest( "Stop test", stopTest );
GEMItem menuItemShowTest( "Show test", showTestScreen );
GEMItem menuItemHideTest( "Hide test", hideTestScreen );
GEMItem menuItemResetNtc( "Reset NTC cal", resetNtcCal );
GEMItem menuItemResetLeak( "Reset leak cal", resetLeakCal );

// ---------------------------------------------------------------- manual adjust

// "Adjust cal": the knob trims one sensor at a time until the TFT agrees with a
// thermometer. Turn = adjust by ADJ_STEP_C, next / back buttons = next or
// previous sensor, knob click = save and exit, hold back for 2 s = exit
// without saving. The trim is stored as the same R25 factor the NTC cal
// test uses (ntcLnF[]), worked out so the reading moves by the offset shown
// at the current temperature; leak corrections are applied after it as usual.
const float ADJ_STEP_C = 0.05f;
const uint32_t ADJ_CANCEL_HOLD_MS = 2000;
static int adjCh = 0;
static float adjOffset[numChannels]; // C, at the reading when it was set
static float adjLnF[numChannels];    // working copy of ntcLnF[]
static float adjSavedLnF[numChannels];
static uint32_t adjBackDownMs = 0;
static uint32_t adjLastDrawMs = 0;

static float adjCorrect( int ch, float raw ) {
    if( adjLnF[ch] == 0.0f || !isfinite( raw ) )
        return raw;
    return 1.0f / ( 1.0f / ( raw + 273.15f ) - adjLnF[ch] / NTC_B ) - 273.15f;
}

static void adjDraw() {
    const float raw = rawTempC[adjCh];
    const float cal = adjCorrect( adjCh, raw );
    char name[8];
    snprintf( name, sizeof( name ), "T%d %s", adjCh, channelName( adjCh ) );
    testRow( 1, WHITE, "%-8s %d/%d", name, adjCh + 1, numChannels );
    if( isfinite( cal ) )
        testRow( 2, TEST_YELLOW, "temp   %7.2fC", cal );
    else
        testRow( 2, TEST_ORANGE, "temp   no reading" );
    testRow( 4, WHITE, "cal    %+7.2fC", isfinite( raw ) ? cal - raw : adjOffset[adjCh] );
    testRow( 5, GREY, "raw    %7.2fC", raw );
    testRow( 6, GREY, "R25  x %7.4f", expf( adjLnF[adjCh] ) );
    if( adjLnF[adjCh] != adjSavedLnF[adjCh] )
        testRow( 7, TEST_CYAN, "changed" );
    else
        testRow( 7, GREY, "" );
    testRow( 8, GREY, "knob adj  back/next" );
    testRow( 9, GREY, "click save, hold bk" );
    adjLastDrawMs = millis();
}

static void adjSelect( int ch ) {
    adjCh = ( ch + numChannels ) % numChannels;
    adjDraw();
}

void startAdjust() {
    if( testRunning ) {
        popUp( String( TEST_TITLE[testKind] ) + "\nis running.\nStop it first.", false );
        return;
    }
    for( int i = 0; i < numChannels; i++ ) {
        adjLnF[i] = adjSavedLnF[i] = ntcLnF[i];
        adjOffset[i] = 0;
    }
    for( int r = 0; r < TEST_ROWS; r++ )
        testRow( r, WHITE, "" );
    testRow( 0, TEST_YELLOW, "ADJUST CALIBRATION" );
    testSetProgress( -1 );
    adjBackDownMs = 0;
    adjustActive = true;
    testScreenClear = true;
    testScreen = true;
    adjSelect( CH_TOWER );
}

static void adjFinish( bool save ) {
    adjustActive = false;
    if( save ) {
        int changed = 0;
        for( int i = 0; i < numChannels; i++ ) {
            if( adjLnF[i] != ntcLnF[i] ) {
                rlog.printf( "Adjust cal: %s R25 x %.4f -> x %.4f\n", channelName( i ), expf( ntcLnF[i] ), expf( adjLnF[i] ) );
                changed++;
            }
            ntcLnF[i] = adjLnF[i];
        }
        if( changed )
            saveCalibration();
        rlog.printf( "Adjust cal: %d channel(s) changed, saved\n", changed );
    } else {
        rlog.println( "Adjust cal: cancelled, nothing changed" );
    }
    hideTestScreen();
    popUp( save ? "Calibration saved." : "Calibration not\nchanged.", false );
}

// pollInputs() hands the knob and buttons here while the adjust screen is up:
// A = knob click, B = next (confirm button), C = back button
void adjustInput( int detents, bool clickA, bool nextB, bool backPressedC, bool backHeldC ) {
    if( detents ) {
        const float raw = rawTempC[adjCh];
        if( isfinite( raw ) ) {
            // move the corrected reading by whole steps from where it is now
            const float target = adjCorrect( adjCh, raw ) + detents * ADJ_STEP_C;
            adjLnF[adjCh] = NTC_B * ( 1.0f / ( raw + 273.15f ) - 1.0f / ( target + 273.15f ) );
            adjOffset[adjCh] = target - raw;
        }
        adjDraw();
    }
    if( nextB )
        adjSelect( adjCh + 1 );
    if( backPressedC )
        adjSelect( adjCh - 1 );
    if( backHeldC ) {
        if( !adjBackDownMs )
            adjBackDownMs = millis();
        else if( millis() - adjBackDownMs > ADJ_CANCEL_HOLD_MS ) {
            adjBackDownMs = 0;
            adjFinish( false );
            return;
        }
    } else {
        adjBackDownMs = 0;
    }
    if( clickA ) {
        adjFinish( true );
        return;
    }
    if( millis() - adjLastDrawMs > 500 )
        adjDraw(); // the live reading
}

GEMItem menuItemAdjust( "Adjust cal", startAdjust );

void setupTestMenu() {
    if( !testMutex )
        testMutex = xSemaphoreCreateMutex();
    menuPageTests.setParentMenuPage( menuPageMain );
    menuPageTests.addMenuItem( menuItemAdjust );
    menuPageTests.addMenuItem( menuItemPeltierTest );
    menuPageTests.addMenuItem( menuItemLeakTest );
    menuPageTests.addMenuItem( menuItemNtcTest );
    menuPageTests.addMenuItem( menuItemNtcRefCold );
    menuPageTests.addMenuItem( menuItemNtcRefHot );
    menuPageTests.addMenuItem( menuItemNtcMeasure );
    menuPageTests.addMenuItem( menuItemStopTest );
    menuPageTests.addMenuItem( menuItemShowTest );
    menuPageTests.addMenuItem( menuItemHideTest );
    menuPageTests.addMenuItem( menuItemResetNtc );
    menuPageTests.addMenuItem( menuItemResetLeak );
    menuItemNtcRefCold.setPrecision( 1 );
    menuItemNtcRefHot.setPrecision( 1 );
    menuPageMain.addMenuItem( menuItemTestsLink );
}
