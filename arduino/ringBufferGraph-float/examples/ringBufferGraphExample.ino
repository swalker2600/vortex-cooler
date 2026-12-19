#include <SPI.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <ringBufferGraph.h>

U8G2_SSD1306_128X64_NONAME_F_4W_HW_SPI u8g2( U8G2_R0, /* cs=*/10, /* dc=*/46, /* reset=*/3 );
struct rbufGraph *rbg;

void setup() {
    int i;

    Serial.begin( 115200 );

    while( !Serial ) {
        ; // Wait until the serial becomes available
    }

    delay( 3000 );

    printChart();

    pinMode( 17, INPUT );
    analogReadResolution( 12 );

    SPI.begin( 12 /* SCK */, -1 /* MISO */, 11 /* MOSI */, 10 /* SS/CS */ );
    // u8g2.setBusClock(8000000);
    u8g2.begin();
    u8g2.setBusClock( 8000000 );

    u8g2.setFont( u8g2_font_unifont_t_symbols );

    Serial.println( "Setting up rbufGraphInit." );
    rbg = rbufGraphInit( 20, 128 );

    Serial.println( "Startup complete." );
}

void loop() {
    static unsigned long last = 0;
    int i;
    static unsigned long counter = 0;
    unsigned long now, t;
    char buf[16];
    int adc;
    struct rbuf *rb;

    if( Serial.available() ) {
        char c = Serial.read();

        switch( c ) {
        case '-':
            if( rbg->curGraph )
                rbg->curGraph--;
            break;
        case '=':
        case '+':
            if( rbg->curGraph < rbg->rbufMaxScale - 1 )
                rbg->curGraph++;
            break;
        }
        // slog("current graph zoom level",rbg->curGraph);
    }

    now = millis();
    t = now - last;
    last = now;

    adc = analogRead( 17 );

    rbufCycle( rbg, adc );

    rbufGraph( rbg, 0 );
    rb = rbg->rb[rbg->curGraph];
    snprintf( buf, 16, "%lums %-04d %d", t, adc, rb->sum / rb->size );
    // Serial.println(buf);

    u8g2.drawStr( 0, 10, buf ); // write something to the internal memory
    u8g2.sendBuffer();          // transfer internal memory to the display

    // if(millis() < 8000)
    vTaskDelay( 1 );
    // else
    // vTaskDelay(1000);
}
