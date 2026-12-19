#include <Adafruit_GFX.h>
#include <Arduino.h>
#include <ESP32_ST7789_Fast.h>
#include <PsramCanvas16.h>
#include <SPI.h>
#include <driver/gpio.h>
#include <math.h>

// Base constructor order: DC, RST, CS, SCLK, MOSI.
class MaskedTFT : public ESP32_ST7789_Fast {
  public:
    static constexpr uint8_t MAX_MASKS = 32;

    MaskedTFT( int dc, int rst, int cs, int sclk, int mosi ) : ESP32_ST7789_Fast( dc, rst, cs, sclk, mosi ) {}

    // Draw to the display by default. Pass a GFXcanvas16 pointer to draw off-screen.
    void useDisplay() { canvas_ = nullptr; }
    void setCanvas( GFXcanvas16 *canvas ) { canvas_ = canvas; }

    // Returns a slot from 0 to MAX_MASKS-1, or -1 if the rectangle is invalid / all slots are used.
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

    // Returns false if index is outside range or is already inactive.
    bool maskRemove( int index ) {
        if( index < 0 || index >= MAX_MASKS || !masks_[index].active )
            return false;
        masks_[index].active = false;
        return true;
    }

    void maskClear() {
        for( uint8_t i = 0; i < MAX_MASKS; ++i )
            masks_[i].active = false;
    }

    // Mask-aware Adafruit_GFX-style primitives.
    inline void drawPixel( int16_t x, int16_t y, uint16_t color ) override {
        if( !inBounds( x, y ) || isMasked( x, y ) )
            return;
        if( canvas_ )
            canvas_->drawPixel( x, y, color );
        else
            ESP32_ST7789_Fast::drawPixel( x, y, color );
    }

    void drawFastHLine( int16_t x, int16_t y, int16_t w, uint16_t color ) override {
        if( w <= 0 || y < 0 || y >= targetHeight() )
            return;
        const int32_t x0 = max<int32_t>( 0, x );
        const int32_t x1 = min<int32_t>( targetWidth(), int32_t( x ) + w );
        drawHSpan( x0, y, x1, color );
    }

    void drawFastVLine( int16_t x, int16_t y, int16_t h, uint16_t color ) override {
        if( h <= 0 || x < 0 || x >= targetWidth() )
            return;
        const int32_t y0 = max<int32_t>( 0, y );
        const int32_t y1 = min<int32_t>( targetHeight(), int32_t( y ) + h );
        drawVSpan( x, y0, y1, color );
    }

    void drawLine( int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t color ) override {
        int32_t x = x0, y = y0;
        const int32_t dx = abs( int32_t( x1 ) - x0 );
        const int32_t sx = ( x0 < x1 ) ? 1 : -1;
        const int32_t dy = -abs( int32_t( y1 ) - y0 );
        const int32_t sy = ( y0 < y1 ) ? 1 : -1;
        int32_t err = dx + dy;

        for( ;; ) {
            drawPixel( x, y, color );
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
        const int32_t y0 = max<int32_t>( 0, y );
        const int32_t y1 = min<int32_t>( targetHeight(), int32_t( y ) + h );
        const int32_t x0 = max<int32_t>( 0, x );
        const int32_t x1 = min<int32_t>( targetWidth(), int32_t( x ) + w );

        for( int32_t row = y0; row < y1; ++row )
            drawHSpan( x0, row, x1, color );
    }

    void fillScreen( uint16_t color ) override { fillRect( 0, 0, targetWidth(), targetHeight(), color ); }

    void drawCircle( int16_t x0, int16_t y0, int16_t r, uint16_t color ) {
        if( r < 0 )
            return;
        int32_t x = r, y = 0, err = 1 - r;
        while( x >= y ) {
            drawPixel( x0 + x, y0 + y, color );
            drawPixel( x0 + y, y0 + x, color );
            drawPixel( x0 - y, y0 + x, color );
            drawPixel( x0 - x, y0 + y, color );
            drawPixel( x0 - x, y0 - y, color );
            drawPixel( x0 - y, y0 - x, color );
            drawPixel( x0 + y, y0 - x, color );
            drawPixel( x0 + x, y0 - y, color );
            ++y;
            if( err < 0 )
                err += 2 * y + 1;
            else {
                --x;
                err += 2 * ( y - x ) + 1;
            }
        }
    }

    void fillCircle( int16_t x0, int16_t y0, int16_t r, uint16_t color ) {
        if( r < 0 )
            return;
        const int32_t rr = int32_t( r ) * r;
        for( int32_t dy = -r; dy <= r; ++dy ) {
            const int32_t dx = int32_t( sqrt( double( rr - dy * dy ) ) );
            drawHSpan( int32_t( x0 ) - dx, int32_t( y0 ) + dy, int32_t( x0 ) + dx + 1, color );
        }
    }

    void drawTriangle( int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint16_t color ) {
        drawLine( x0, y0, x1, y1, color );
        drawLine( x1, y1, x2, y2, color );
        drawLine( x2, y2, x0, y0, color );
    }

    void fillTriangle( int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint16_t color ) {
        const int32_t minX = max<int32_t>( 0, min( x0, min( x1, x2 ) ) );
        const int32_t maxX = min<int32_t>( targetWidth() - 1, max( x0, max( x1, x2 ) ) );
        const int32_t minY = max<int32_t>( 0, min( y0, min( y1, y2 ) ) );
        const int32_t maxY = min<int32_t>( targetHeight() - 1, max( y0, max( y1, y2 ) ) );

        const int64_t area = edge( x0, y0, x1, y1, x2, y2 );
        if( area == 0 ) {
            drawTriangle( x0, y0, x1, y1, x2, y2, color );
            return;
        }

        for( int32_t y = minY; y <= maxY; ++y ) {
            for( int32_t x = minX; x <= maxX; ++x ) {
                const int64_t a = edge( x0, y0, x1, y1, x, y );
                const int64_t b = edge( x1, y1, x2, y2, x, y );
                const int64_t c = edge( x2, y2, x0, y0, x, y );
                if( ( area > 0 && a >= 0 && b >= 0 && c >= 0 ) || ( area < 0 && a <= 0 && b <= 0 && c <= 0 ) )
                    drawPixel( x, y, color );
            }
        }
    }

    void drawRoundRect( int16_t x, int16_t y, int16_t w, int16_t h, int16_t r, uint16_t color ) {
        if( w <= 0 || h <= 0 )
            return;
        r = clampRadius( w, h, r );
        for( int32_t py = max<int32_t>( 0, y ); py < min<int32_t>( targetHeight(), int32_t( y ) + h ); ++py ) {
            for( int32_t px = max<int32_t>( 0, x ); px < min<int32_t>( targetWidth(), int32_t( x ) + w ); ++px ) {
                if( insideRoundRect( px, py, x, y, w, h, r ) &&
                    ( !insideRoundRect( px - 1, py, x, y, w, h, r ) || !insideRoundRect( px + 1, py, x, y, w, h, r ) ||
                      !insideRoundRect( px, py - 1, x, y, w, h, r ) || !insideRoundRect( px, py + 1, x, y, w, h, r ) ) )
                    drawPixel( px, py, color );
            }
        }
    }

    void fillRoundRect( int16_t x, int16_t y, int16_t w, int16_t h, int16_t r, uint16_t color ) {
        if( w <= 0 || h <= 0 )
            return;
        r = clampRadius( w, h, r );
        for( int32_t py = max<int32_t>( 0, y ); py < min<int32_t>( targetHeight(), int32_t( y ) + h ); ++py ) {
            int32_t runStart = -1;
            const int32_t px0 = max<int32_t>( 0, x );
            const int32_t px1 = min<int32_t>( targetWidth(), int32_t( x ) + w );
            for( int32_t px = px0; px <= px1; ++px ) {
                const bool inside = ( px < px1 ) && insideRoundRect( px, py, x, y, w, h, r );
                if( inside && runStart < 0 )
                    runStart = px;
                if( !inside && runStart >= 0 ) {
                    drawHSpan( runStart, py, px, color );
                    runStart = -1;
                }
            }
        }
    }

  private:
    struct Mask {
        int16_t x, y, w, h;
        bool active;
    };

    Mask masks_[MAX_MASKS] = {};
    GFXcanvas16 *canvas_ = nullptr;

    int16_t targetWidth() const { return canvas_ ? canvas_->width() : ESP32_ST7789_Fast::width(); }
    int16_t targetHeight() const { return canvas_ ? canvas_->height() : ESP32_ST7789_Fast::height(); }
    bool inBounds( int32_t x, int32_t y ) const { return x >= 0 && y >= 0 && x < targetWidth() && y < targetHeight(); }
    bool isMasked( int32_t x, int32_t y ) const {
        for( uint8_t i = 0; i < MAX_MASKS; ++i ) {
            const Mask &m = masks_[i];
            if( m.active && x >= m.x && y >= m.y && x < int32_t( m.x ) + m.w && y < int32_t( m.y ) + m.h )
                return true;
        }
        return false;
    }

    // Horizontal and vertical spans are split around masked pixels to avoid
    // issuing one display SPI write per pixel.
    void drawHSpan( int32_t x0, int32_t y, int32_t x1, uint16_t color ) {
        if( y < 0 || y >= targetHeight() )
            return;
        x0 = max<int32_t>( 0, x0 );
        x1 = min<int32_t>( targetWidth(), x1 );
        int32_t x = x0;
        while( x < x1 ) {
            while( x < x1 && isMasked( x, y ) )
                ++x;
            const int32_t start = x;
            while( x < x1 && !isMasked( x, y ) )
                ++x;
            if( x > start ) {
                if( canvas_ )
                    canvas_->drawFastHLine( start, y, x - start, color );
                else
                    ESP32_ST7789_Fast::drawFastHLine( start, y, x - start, color );
            }
        }
    }

    void drawVSpan( int32_t x, int32_t y0, int32_t y1, uint16_t color ) {
        if( x < 0 || x >= targetWidth() )
            return;
        y0 = max<int32_t>( 0, y0 );
        y1 = min<int32_t>( targetHeight(), y1 );
        int32_t y = y0;
        while( y < y1 ) {
            while( y < y1 && isMasked( x, y ) )
                ++y;
            const int32_t start = y;
            while( y < y1 && !isMasked( x, y ) )
                ++y;
            if( y > start ) {
                if( canvas_ )
                    canvas_->drawFastVLine( x, start, y - start, color );
                else
                    ESP32_ST7789_Fast::drawFastVLine( x, start, y - start, color );
            }
        }
    }

    static int16_t clampRadius( int16_t w, int16_t h, int16_t r ) {
        if( r < 0 )
            return 0;
        return min<int16_t>( r, min<int16_t>( w / 2, h / 2 ) );
    }

    static bool insideRoundRect( int32_t px, int32_t py, int32_t x, int32_t y, int32_t w, int32_t h, int32_t r ) {
        const int32_t cx = max<int32_t>( x + r, min<int32_t>( px, x + w - 1 - r ) );
        const int32_t cy = max<int32_t>( y + r, min<int32_t>( py, y + h - 1 - r ) );
        const int32_t dx = px - cx, dy = py - cy;
        return dx * dx + dy * dy <= r * r;
    }

    static int64_t edge( int32_t ax, int32_t ay, int32_t bx, int32_t by, int32_t px, int32_t py ) {
        return int64_t( px - ax ) * ( by - ay ) - int64_t( py - ay ) * ( bx - ax );
    }
};
