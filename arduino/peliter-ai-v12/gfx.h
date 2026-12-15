#ifndef TEMP_PREDICTOR_H
#define TEMP_PREDICTOR_H

#include <stdint.h>

#define PREDICTOR_PENDING 8

typedef struct {
    uint32_t targetTime;
    float predictedTemp;
    int active;
} PendingPrediction;

typedef struct {
    uint32_t lastTime;
    float lastTemp;
    float slope;
    int initialized;
    PendingPrediction pending[PREDICTOR_PENDING];
} TempPredictor;

void tempPredictorInit( TempPredictor *p );
float tempPredict( TempPredictor *p, uint32_t nowSeconds, float currentTemp, uint32_t horizonSeconds );

#endif

const int8_t CENTER = 0;

const int8_t LEFT = -1;
const int8_t RIGHT = 1;
const int8_t TOP = -1;
const int8_t BOTTOM = 1;
const int8_t AUTO = 90;
const int8_t FLOAT = 91;
const int8_t CENTERRIGHT = 92;
const int8_t CENTERLEFT = 93;
const int8_t NOTEXT = 94;
const int8_t LINE = 95;

struct rbufGraph *rbufActiveGraph( int channel ) { return rbg[channel]; }

struct rbuf *rbufActive( int channel ) {
    struct rbufGraph *graph = rbufActiveGraph( channel );

    int scale;
    if( autoZoom )
        scale = rbufMaxScale( graph );
    else
        scale = min( rbufMaxScale( graph ), curScale );

    return graph->rb[scale];
}

template <typename Gfx> constexpr bool isCanvas( Gfx &gfx ) {
    (void)gfx;
    using T = std::remove_cv_t<Gfx>;

    return std::is_base_of_v<GFXcanvas16, T> || std::is_base_of_v<PsramCanvas16, T>;
}

static inline int16_t mapFloatToPixel( float value, float dataMin, float dataMax, int16_t outMin, int16_t outMax ) {
    if( dataMax == dataMin ) {
        return ( outMin + outMax ) / 2;
    }

    float normalized = ( value - dataMin ) / ( dataMax - dataMin );
    float mapped = (float)( outMin ) + normalized * (float)( outMax - outMin );

    return (int16_t)( lroundf( mapped ) );
}

// graph data is in degrees C: round the range out to the nearest 0.1C
void rbufRoundRangeUnlocked( struct rbuf *rb ) {
    rb->min = floorf( rb->min * 10.0f ) / 10.0f;
    rb->max = ceilf( rb->max * 10.0f ) / 10.0f;
}

extern float setPointT;
static uint16_t rgb565( uint8_t r, uint8_t g, uint8_t b ) { return ( ( r & 0xF8 ) << 8 ) | ( ( g & 0xFC ) << 3 ) | ( b >> 3 ); }

template <typename Gfx>
void drawLabel( Gfx &gfx, float currentValue, float dataMin, float dataMax, int16_t PLOT_X, int16_t PLOT_Y, int16_t PLOT_W, int16_t PLOT_H, int16_t color,
                int8_t xCenter, int8_t yCenter ) {
    char buf[32];
    int len;
    int textSize = ( PLOT_H > 240 ) ? 3 : 2;
    uint16_t pixelsPerChar[] = { 0, 8, 12, 18 };
    uint16_t textW, textH;
    int16_t textX, textY;
    int16_t textPosX, textPosY;
    int16_t y;

    (void)len;
    (void)pixelsPerChar;

    y = mapFloatToPixel( currentValue, dataMin, dataMax, PLOT_H - 3, 0 );

    if( y < 0 ) {
        Serial.printf( "drawLabel: y == %d : %.3f min: %.3f max: %.3f\n", y, currentValue, dataMin, dataMax );
        y = 0;
    }

    if( y > PLOT_H - 3 ) {
        Serial.printf( "drawLabel: y too large: %d currentValue: %.3f\n", y, currentValue );
        y = PLOT_H - 3;
    }

    // data is in degrees C
    if( xCenter == LEFT )
        snprintf( buf, sizeof( buf ), "%.2fC", currentValue );
    else
        snprintf( buf, sizeof( buf ), "%.3fC", currentValue );

    gfx.setTextColor( WHITE );
    gfx.setTextSize( textSize );

    gfx.getTextBounds( buf, 0, 0, &textX, &textY, &textW, &textH );

    textH += 2;

    const int16_t BORDER = 2;

    if( xCenter == RIGHT )
        textPosX = PLOT_W - textW - BORDER;
    if( xCenter == LEFT )
        textPosX = BORDER;
    if( xCenter == CENTER )
        textPosX = PLOT_W / 2 - textW / 2;
    if( xCenter == CENTERRIGHT )
        textPosX = PLOT_W / 2 + PLOT_W / 4 - textW / 2;
    if( xCenter == CENTERLEFT )
        textPosX = PLOT_W / 2 - PLOT_W / 4 - textW / 2;

    if( yCenter == CENTER )
        textPosY = PLOT_H / 2 - textH / 2;
    if( yCenter == TOP )
        textPosY = BORDER;
    if( yCenter == BOTTOM )
        textPosY = PLOT_H - textH - BORDER;

    if( yCenter == AUTO ) {
        if( y >= PLOT_H / 2 )
            textPosY = 5;
        else
            textPosY = PLOT_H - textH - 5;
    }

    if( yCenter == FLOAT ) {
        if( y >= PLOT_H / 2 )
            textPosY = y - textH - BORDER;
        else
            textPosY = y + BORDER;
    }
    
    if( yCenter == LINE ) {
    	textPosY = y - textH/2;
    }
    
    gfx.drawLine( PLOT_X, PLOT_Y + y, PLOT_X + PLOT_W - 1, PLOT_Y + y, color );
    gfx.maskAdd( PLOT_X, PLOT_Y + y, PLOT_W, 1 );

    if( yCenter != NOTEXT ) {
        gfx.setCursor( PLOT_X + textPosX, PLOT_Y + textPosY + 2 );
        gfx.fillRect( PLOT_X + textPosX, PLOT_Y + textPosY, textW, textH, color );
        gfx.print( buf );

        gfx.maskAdd( PLOT_X + textPosX, PLOT_Y + textPosY, textW, textH );
    }
}

template <typename Gfx> void drawGraph( Gfx &gfx, int channel, int16_t PLOT_X, int16_t PLOT_Y, int16_t PLOT_W, int16_t PLOT_H, uint16_t borderColor ) {
    struct rbuf *rb = rbufActive( channel );

    if( rb == nullptr || !rbufLock( rb ) ) {
        return;
    }

    rbufCalcRangeUnlocked( rb, PLOT_W );
    rbufRoundRangeUnlocked( rb );

    float currentValue = rbufGetNewestUnlocked( rb );
    float dataMin = rb->min;
    float dataMax = rb->max;

    // Serial.printf("currentValue: %f min: %f max: %f\n",currentValue,dataMin,dataMax);

    if( dataMin == dataMax ) {
        dataMin -= 0.1f;
        dataMax += 0.1f;
    }

    gfx.maskClear();

   // draw the current data point line
   drawLabel( gfx, currentValue, dataMin, dataMax, PLOT_X, PLOT_Y, PLOT_W, PLOT_H, MAGENTA, CENTER, NOTEXT );

   // draw more lines on large displays
   if( PLOT_H > 20 * 3 ) {
        // if the set point is in range display it, but without label
        if( setPointT >= dataMin && setPointT <= dataMax )
            drawLabel( gfx, setPointT, dataMin, dataMax, PLOT_X, PLOT_Y, PLOT_W, PLOT_H, BLUE, NOTEXT, NOTEXT );
         
        // top and bottom lines
        drawLabel( gfx, dataMin, dataMin, dataMax, PLOT_X, PLOT_Y, PLOT_W, PLOT_H, BLUE, LEFT, BOTTOM );
        drawLabel( gfx, dataMax, dataMin, dataMax, PLOT_X, PLOT_Y, PLOT_W, PLOT_H, RED, LEFT, TOP ); 
        // middle line
        drawLabel( gfx, dataMin + (dataMax-dataMin)/2.0, dataMin, dataMax, PLOT_X, PLOT_Y, PLOT_W, PLOT_H, GREY, LEFT, LINE );
    }

    drawGraphUnlocked( gfx, rb, PLOT_X, PLOT_Y, PLOT_W, PLOT_H, borderColor );

    rbufUnlock( rb );
}

template <typename Gfx>
void drawGraphWithoutLabels( Gfx &gfx, int channel, int16_t PLOT_X, int16_t PLOT_Y, int16_t PLOT_W, int16_t PLOT_H, uint16_t borderColor ) {
    struct rbuf *rb = rbufActive( channel );

    if( rb == nullptr || !rbufLock( rb ) ) {
        return;
    }

    rbufCalcRangeUnlocked( rb, PLOT_W );
    rbufRoundRangeUnlocked( rb );

    drawGraphUnlocked( gfx, rb, PLOT_X, PLOT_Y, PLOT_W, PLOT_H, borderColor );

    rbufUnlock( rb );
}

template <typename Gfx>
void drawGraphUnlocked( Gfx &gfx, struct rbuf *rb, int16_t PLOT_X, int16_t PLOT_Y, int16_t PLOT_W, int16_t PLOT_H, uint16_t borderColor ) {
    if( rb == nullptr || rb->data == nullptr || rb->count == 0 || PLOT_W <= 0 || PLOT_H <= 0 ) {
        return;
    }

    int offset = rb->size - PLOT_W;
    if( offset < 0 )
        offset = 0;

    float currentValue = rbufGetNewestUnlocked( rb );
    float dataMin = rb->min;
    float dataMax = rb->max;

    if( currentValue < dataMin ) {
        Serial.printf( "currentValue(%f) < dataMin (%f)\n", currentValue, dataMin );
        dataMin = currentValue;
    }

    if( currentValue > dataMax ) {
        Serial.printf( "currentValue(%f) > dataMax (%f)\n", currentValue, dataMax );
        dataMax = currentValue;
    }

    if( dataMin == dataMax ) {
        dataMin -= 0.1f;
        dataMax += 0.1f;
    }

    if( borderColor )
        gfx.drawRect( PLOT_X - 1, PLOT_Y - 1, PLOT_W + 2, PLOT_H + 2, borderColor );

    int16_t oldY = 0;
    bool havePrev = false;

    for( int16_t i = 0; i < PLOT_W; ++i ) {
        int logicalIndex = i + offset;

        // Slots older than count hold no reading (after a boot or a clear).
        // Leave them blank instead of drawing them as 0 C.
        if( logicalIndex < (int)( rb->size - rb->count ) ) {
            gfx.drawFastVLine( i + PLOT_X, PLOT_Y, PLOT_H, BLACK );
            continue;
        }

        // Only render valid buffer data.
        if( logicalIndex < 0 || logicalIndex >= rb->size ) {
            rlog.printf( "logicalIndex out of range: %d\n", logicalIndex );
            continue;
        }

        int index = rbufMapUnlocked( rb, logicalIndex );

        if( index >= 0 && index < rb->size ) {
            currentValue = rb->data[index];
        } else {
            rlog.println( "rbuf index out of range" );
            continue;
        }

        int16_t x = i;
        int16_t y = mapFloatToPixel( currentValue, dataMin, dataMax, PLOT_H - 3, 0 );

        if( y < 0 )
            y = 0;

        if( y > PLOT_H - 3 )
            y = PLOT_H - 3;

        gfx.drawFastVLine( x + PLOT_X, PLOT_Y, PLOT_H, BLACK );

        if( havePrev ) {
            int x0 = x - 1;
            int y0 = oldY;
            int x1 = x;
            int y1 = y;

            if( y1 < y0 ) {
                std::swap( x0, x1 );
                std::swap( y0, y1 );
            }

            int midY = ( y0 + y1 ) / 2;

            gfx.drawFastVLine( x0 + PLOT_X, y0 + PLOT_Y, midY - y0 + 1, GREEN );

            gfx.drawFastVLine( x1 + PLOT_X, midY + 1 + PLOT_Y, y1 - midY, GREEN );
        }

        oldY = y;
        havePrev = true;
    }
}

#define COLOR_ON BLUE
#define COLOR_OFF BLACK
#define COLOR_DISABLE GREY
#define COLOR_NOLINK RGBto565( 255, 140, 0 ) // orange: the pwm-switcher isn't answering
/*
    We're not locking with a mutex for performance reasons.  The header task
    wakes up at least every 2 seconds so even if something gets out of sync it
    should self correct.

    The switchTask will notify the header task when the switcher reports a
    change on any of the coolers, or stops/starts answering.  We receive one
    notify for a change to the set, so we redraw every indicator each time we
    wake up.  Each indicator fills up from the bottom with that cooler's duty.
*/

extern const char *channelName( int chan );

template <typename Gfx> void drawHeader( Gfx &gfx ) {
    /* old full bar spacing
    const int16_t xSpacing = TFT_WIDTH / 4;
    const int16_t border = 20;
    const int16_t width = xSpacing - border;
    const int16_t height = 10;
    */
    static unsigned long runCount;
    runCount++;

    // fit all the cooler indicators in the right side of the header
    const int16_t xSpacing = min( 26, 104 / NUM_COOLERS );
    const int16_t xOffset = TFT_WIDTH - xSpacing * NUM_COOLERS;
    const int16_t border = 2;
    const int16_t width = xSpacing - border;
    const int16_t height = 14;

    uint16_t textW, textH;
    int16_t textX, textY;

    bool needsUpdate = false;
    static unsigned long lastUpdateTime[NUM_COOLERS];
    unsigned long now = millis();

    // was going to allow changing a single indicator light, but I don't think the task
    // switching overhead is worth it, so for now we're just doing one call for all four
    // indcator lights.
    
    const int start = 0;
    const int end = NUM_COOLERS;

    for( int i = start; i < end; i++ ) {
        const int16_t x = xOffset + xSpacing * i + border / 2;

        if( disableChan[i] ) {
            gfx.fillRoundRect( x, 0, width, height, 3, COLOR_DISABLE );
        } else {
            gfx.fillRoundRect( x, 0, width, height, 3, COLOR_OFF );

            // fill from the bottom in proportion to the duty, at least one line when on
            if( powerSetting[i] ) {
                int16_t h = (int16_t)( ( height - 2 ) * constrain( (float)dutySetting[i], 0.0f, 100.0f ) / 100.0f + 0.5f );
                if( h < 1 )
                    h = 1;
                gfx.fillRect( x + 1, height - 1 - h, width - 2, h, COLOR_ON );
            }
        }

        // orange outline when the switcher isn't answering, the state shown may be stale
        gfx.drawRoundRect( x, 0, width, height, 3, switcherOk ? WHITE : COLOR_NOLINK );

        lastUpdateTime[i] = now;
    }

    // choose the channel to display it's current value on the header
    // 8 == the main cooling tower
    int chan;

    if( curChannel == -1 )
        chan = CH_TOWER;
    else
        chan = curChannel;

    char buf[32];

    snprintf( buf, sizeof( buf ), "%s:%.3fC ", channelName(chan),tempC[chan] );

    gfx.setTextColor( WHITE );
    gfx.setTextSize( 2 );

    gfx.setCursor( 0, 0 );
    gfx.getTextBounds( buf, 0, 0, &textX, &textY, &textW, &textH );
    gfx.fillRect( 0, 0, textW, textH, BLACK );
    gfx.print( buf );
}


void drawCanvas( int channel ) {
    if( canvasHTML.getBuffer() == nullptr ) {
        Serial.println( "drawCanvas: Canvas allocation failed" );
        return;
    }

    canvasHTML.fillScreen( BLACK );
    drawGraph( canvasHTML, channel, 0, 0, canvasHTML.width(), canvasHTML.height(), BLACK );
}

typedef float ( *logicEngine )( float curTemp, float oldTemp, float error, double deltaT );
