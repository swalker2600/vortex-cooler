#ifndef PSRAMCANVAS16
#define PSRAMCANVAS16

#include <Adafruit_GFX.h>
#include <Arduino.h>
#include <esp_heap_caps.h>
#include <string.h>

class PsramCanvas16 : public GFXcanvas16 {
  public:
    static constexpr uint8_t MAX_MASKS = 32;

    PsramCanvas16( uint16_t w, uint16_t h ) : GFXcanvas16( w, h, false ), w_( w ), h_( h ) {
        buffer = nullptr;
        buffer_owned = false;
    }

    bool begin() {
        if( buffer != nullptr )
            return true;

        const size_t bytes = static_cast<size_t>( w_ ) * static_cast<size_t>( h_ ) * sizeof( uint16_t );

        buffer = static_cast<uint16_t *>( heap_caps_malloc( bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT ) );

        if( buffer == nullptr )
            return false;

        memset( buffer, 0, bytes );
        return true;
    }

    ~PsramCanvas16() override {
        if( buffer != nullptr ) {
            heap_caps_free( buffer );
            buffer = nullptr;
        }
    }

    // Returns a slot from 0 to MAX_MASKS-1, or -1 if invalid or full.
    int maskAdd( int16_t x, int16_t y, int16_t w, int16_t h ) {
        if( w <= 0 || h <= 0 )
            return -1;

        for( uint8_t i = 0; i < MAX_MASKS; ++i ) {
            if( !masks_[i].active ) {
                masks_[i] = { x, y, w, h, true };
                return i;
            }
        }
        return -1;
    }

    // Returns false if the index is invalid or the mask is already inactive.
    bool maskRemove( int index ) {
        if( index < 0 || index >= MAX_MASKS || !masks_[index].active ) {
            return false;
        }

        masks_[index].active = false;
        return true;
    }

    void maskClear() {
        for( uint8_t i = 0; i < MAX_MASKS; ++i ) {
            masks_[i].active = false;
        }
    }

    void drawPixel( int16_t x, int16_t y, uint16_t color ) override {
        if( !inBounds( x, y ) || isMasked( x, y ) )
            return;
        GFXcanvas16::drawPixel( x, y, color );
    }

    void drawFastHLine( int16_t x, int16_t y, int16_t w, uint16_t color ) override {
        if( w <= 0 || y < 0 || y >= height() )
            return;

        const int32_t x0 = max32( 0, x );
        const int32_t x1 = min32( width(), static_cast<int32_t>( x ) + w );
        drawHSpan( x0, y, x1, color );
    }

    void drawFastVLine( int16_t x, int16_t y, int16_t h, uint16_t color ) override {
        if( h <= 0 || x < 0 || x >= width() )
            return;

        const int32_t y0 = max32( 0, y );
        const int32_t y1 = min32( height(), static_cast<int32_t>( y ) + h );
        drawVSpan( x, y0, y1, color );
    }

    void drawLine( int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t color ) override {
        int32_t x = x0;
        int32_t y = y0;
        const int32_t dx = abs( static_cast<int32_t>( x1 ) - x0 );
        const int32_t sx = ( x0 < x1 ) ? 1 : -1;
        const int32_t dy = -abs( static_cast<int32_t>( y1 ) - y0 );
        const int32_t sy = ( y0 < y1 ) ? 1 : -1;
        int32_t err = dx + dy;

        for( ;; ) {
            drawPixel( static_cast<int16_t>( x ), static_cast<int16_t>( y ), color );
            if( x == x1 && y == y1 )
                break;

            const int32_t e2 = 2 * err;
            if( e2 >= dy ) {
                err += dy;
                x += sx;
            }
            if( e2 <= dx ) {
                err += dx;
                y += sy;
            }
        }
    }

    void drawRect( int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color ) override {
        if( w <= 0 || h <= 0 )
            return;

        drawFastHLine( x, y, w, color );
        if( h > 1 )
            drawFastHLine( x, y + h - 1, w, color );

        if( h > 2 ) {
            drawFastVLine( x, y + 1, h - 2, color );
            if( w > 1 )
                drawFastVLine( x + w - 1, y + 1, h - 2, color );
        }
    }

    void fillRect( int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color ) override {
        if( w <= 0 || h <= 0 )
            return;

        const int32_t y0 = max32( 0, y );
        const int32_t y1 = min32( height(), static_cast<int32_t>( y ) + h );
        const int32_t x0 = max32( 0, x );
        const int32_t x1 = min32( width(), static_cast<int32_t>( x ) + w );

        for( int32_t row = y0; row < y1; ++row ) {
            drawHSpan( x0, row, x1, color );
        }
    }

    void fillScreen( uint16_t color ) override { fillRect( 0, 0, width(), height(), color ); }

  private:
    struct Mask {
        int16_t x;
        int16_t y;
        int16_t w;
        int16_t h;
        bool active;
    };

    uint16_t w_;
    uint16_t h_;
    Mask masks_[MAX_MASKS] = {};

    static int32_t min32( int32_t a, int32_t b ) { return ( a < b ) ? a : b; }

    static int32_t max32( int32_t a, int32_t b ) { return ( a > b ) ? a : b; }

    bool inBounds( int32_t x, int32_t y ) const { return x >= 0 && y >= 0 && x < width() && y < height(); }

    bool isMasked( int32_t x, int32_t y ) const {
        for( uint8_t i = 0; i < MAX_MASKS; ++i ) {
            const Mask &mask = masks_[i];
            if( mask.active && x >= mask.x && y >= mask.y && x < static_cast<int32_t>( mask.x ) + mask.w && y < static_cast<int32_t>( mask.y ) + mask.h ) {
                return true;
            }
        }
        return false;
    }

    // Draws an exclusive-end horizontal span, splitting it around masks.
    void drawHSpan( int32_t x0, int32_t y, int32_t x1, uint16_t color ) {
        if( y < 0 || y >= height() )
            return;

        x0 = max32( 0, x0 );
        x1 = min32( width(), x1 );

        int32_t x = x0;
        while( x < x1 ) {
            while( x < x1 && isMasked( x, y ) )
                ++x;

            const int32_t start = x;
            while( x < x1 && !isMasked( x, y ) )
                ++x;

            if( x > start ) {
                GFXcanvas16::drawFastHLine( static_cast<int16_t>( start ), static_cast<int16_t>( y ), static_cast<int16_t>( x - start ), color );
            }
        }
    }

    // Draws an exclusive-end vertical span, splitting it around masks.
    void drawVSpan( int32_t x, int32_t y0, int32_t y1, uint16_t color ) {
        if( x < 0 || x >= width() )
            return;

        y0 = max32( 0, y0 );
        y1 = min32( height(), y1 );

        int32_t y = y0;
        while( y < y1 ) {
            while( y < y1 && isMasked( x, y ) )
                ++y;

            const int32_t start = y;
            while( y < y1 && !isMasked( x, y ) )
                ++y;

            if( y > start ) {
                GFXcanvas16::drawFastVLine( static_cast<int16_t>( x ), static_cast<int16_t>( start ), static_cast<int16_t>( y - start ), color );
            }
        }
    }
};

#endif
