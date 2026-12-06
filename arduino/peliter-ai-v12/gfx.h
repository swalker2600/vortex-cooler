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

float ntcTemperatureC( float millivolts );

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

float ntcMilliVolts( float temperatureC );

void rbufRoundRangeUnlocked( struct rbuf *rb ) {

    float minC = ntcTemperatureC( rb->min );
    float maxC = ntcTemperatureC( rb->max );

    minC = floorf( minC * 10.0f ) / 10.0f;
    maxC = ceilf( maxC * 10.0f ) / 10.0f;

    rb->min = ntcMilliVolts( minC );
    rb->max = ntcMilliVolts( maxC );
}

float ntcFloor( float mv ) {
	float C = ntcTemperatureC( mv );
	
	C = floorf( C * 10.0f ) / 10.0f;
	
	return(ntcMilliVolts( C ) );
}

float ntcCeil( float mv ) {
	float C = ntcTemperatureC( mv );
	
	C = ceilf( C * 10.0f ) / 10.0f;
	
	return(ntcMilliVolts( C ) );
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

    // data is in milliVolts
    if( xCenter == LEFT )
        snprintf( buf, sizeof( buf ), "%.2fC", ntcTemperatureC( currentValue ) );
    else
        snprintf( buf, sizeof( buf ), "%.3fC", ntcTemperatureC( currentValue ) );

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
        dataMin -= 1.0f;
        dataMax += 1.0f;
    }

    gfx.maskClear();

   // draw the current data point line
   drawLabel( gfx, currentValue, dataMin, dataMax, PLOT_X, PLOT_Y, PLOT_W, PLOT_H, MAGENTA, CENTER, NOTEXT );

   // draw more lines on large displays
   if( PLOT_H > 20 * 3 ) {
        // if the set point is in range display it, but without label
        float setPointMV = ntcMilliVolts( setPointT );

        if( setPointMV >= dataMin && setPointMV <= dataMax )
            drawLabel( gfx, setPointMV, dataMin, dataMax, PLOT_X, PLOT_Y, PLOT_W, PLOT_H, BLUE, NOTEXT, NOTEXT );
         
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
        dataMin -= 1.0f;
        dataMax += 1.0f;
    }

    if( borderColor )
        gfx.drawRect( PLOT_X - 1, PLOT_Y - 1, PLOT_W + 2, PLOT_H + 2, borderColor );

    int16_t oldY = 0;

    for( int16_t i = 0; i < PLOT_W; ++i ) {
        int logicalIndex = i + offset;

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

        if( i > 0 ) {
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
    }
}

#define COLOR_ON BLUE
#define COLOR_OFF BLACK
#define COLOR_DISABLE GREY
/*
    We're not locking with a mutex for performance reasons.  We are called at
    least once every pwm period so even if something gets out of sync it should
    self correct.

    The softwarePWM task will notify the header task when any of the four outputs
    changes.  We receive one notify for a change to the set, be it 1 or all 4, so
    we need to redraw all four indicators each time we wake up.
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

    const int16_t xOffset = 136;
    const int16_t xSpacing = 26;
    const int16_t border = 2;
    const int16_t width = xSpacing - border;
    const int16_t height = 14;

    uint16_t textW, textH;
    int16_t textX, textY;

    uint16_t color;
    bool needsUpdate = false;
    static unsigned long lastUpdateTime[4];
    unsigned long now = millis();

    // was going to allow changing a single indicator light, but I don't think the task
    // switching overhead is worth it, so for now we're just doing one call for all four
    // indcator lights.
    
    const int start = 0;
    const int end = 4;

    for( int i = start; i < end; i++ ) {
        color = powerSetting[i] ? COLOR_ON : COLOR_OFF;

        switch( i ) {
        case 0:
            if( disableChan1 )
                color = COLOR_DISABLE;
            break;
        case 1:
            if( disableChan2 )
                color = COLOR_DISABLE;
            break;
        case 2:
            if( disableChan3 )
                color = COLOR_DISABLE;
            break;
        case 3:
            if( disableChan4 )
                color = COLOR_DISABLE;
            break;
        }

        gfx.fillRoundRect( xOffset + xSpacing * i + border / 2, 0, width, height, 3, color );
        gfx.drawRoundRect( xOffset + xSpacing * i + border / 2, 0, width, height, 3, WHITE );

        lastUpdateTime[i] = now;
    }

    // choose the channel to display it's current value on the header
    // 8 == the main cooling tower
    int chan;

    if( curChannel == -1 )
        chan = 8;
    else
        chan = curChannel;

    char buf[32];

    snprintf( buf, sizeof( buf ), "%s:%.3fC ", channelName(chan),ntcTemperatureC( adcValues[chan] ) );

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
