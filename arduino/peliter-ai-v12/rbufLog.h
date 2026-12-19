#pragma once

#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined( ARDUINO_ARCH_ESP32 )
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#elif !defined( ARDUINO_ARCH_ESP8266 )
#error "rbufLog supports ESP32 and ESP8266"
#endif

class rbufLog {
  public:
    // Call once during setup(), before starting other tasks.
    void begin( size_t lineCount ) {
#if defined( ARDUINO_ARCH_ESP32 )
        if( mutex_ == nullptr ) {
            mutex_ = xSemaphoreCreateMutex();
            if( mutex_ == nullptr )
                return;
        }
#endif

        String *newLines = lineCount ? new String[lineCount] : nullptr;

        ScopedLock lock( *this );
        delete[] lines_;
        lines_ = newLines;
        capacity_ = newLines ? lineCount : 0;
        head_ = 0;
        count_ = 0;
        pending_ = "";
    }
    size_t println( const IPAddress &ip ) { return println( ip.toString() ); }

    size_t println() {
        ScopedLock lock( *this );
        static const uint8_t newline[] = { '\r', '\n' };
        emitLocked( newline, sizeof( newline ) );
        return sizeof( newline );
    }

    size_t println( const char *text ) {
        if( text == nullptr )
            text = "(null)";
        return printlnBytes( reinterpret_cast<const uint8_t *>( text ), strlen( text ) );
    }

    size_t println( const String &text ) { return printlnBytes( reinterpret_cast<const uint8_t *>( text.c_str() ), text.length() ); }

    size_t println( char value ) { return printlnBytes( reinterpret_cast<const uint8_t *>( &value ), 1 ); }

    size_t println( int value, int base = DEC ) { return println( String( value, base ) ); }

    size_t println( unsigned int value, int base = DEC ) { return println( String( value, base ) ); }

    size_t println( long value, int base = DEC ) { return println( String( value, base ) ); }

    size_t println( unsigned long value, int base = DEC ) { return println( String( value, base ) ); }

    size_t println( double value, int digits = 2 ) { return println( String( value, digits ) ); }

    // Formatted output is forwarded to Serial and added to the ring buffer.
    // Newlines in the format string create separate stored lines.
    int printf( const char *format, ... ) {
        if( format == nullptr )
            return -1;

        va_list args;
        va_start( args, format );

        va_list copy;
        va_copy( copy, args );
        int length = vsnprintf( nullptr, 0, format, copy );
        va_end( copy );

        if( length < 0 ) {
            va_end( args );
            return -1;
        }

        char *buffer = static_cast<char *>( malloc( static_cast<size_t>( length ) + 1 ) );
        if( buffer == nullptr ) {
            va_end( args );
            return -1;
        }

        vsnprintf( buffer, static_cast<size_t>( length ) + 1, format, args );
        va_end( args );

        {
            ScopedLock lock( *this );
            emitLocked( reinterpret_cast<const uint8_t *>( buffer ), static_cast<size_t>( length ) );
        }

        free( buffer );
        return length;
    }

    // Oldest-to-newest, separated by '\n', with no trailing newline.
    String toString() const {
        ScopedLock lock( *this );
        String result;

        for( size_t i = 0; i < count_; ++i ) {
            if( i > 0 )
                result += '\n';
            result += lines_[( head_ + i ) % capacity_];
        }

        if( pending_.length() > 0 ) {
            if( count_ > 0 )
                result += '\n';
            result += pending_;
        }

        return result;
    }

  private:
    class ScopedLock {
      public:
        explicit ScopedLock( const rbufLog &owner ) : owner_( owner ) { owner_.lockMutex(); }

        ~ScopedLock() { owner_.unlockMutex(); }

      private:
        const rbufLog &owner_;
    };

    size_t printlnBytes( const uint8_t *data, size_t length ) {
        ScopedLock lock( *this );
        emitLocked( data, length );

        static const uint8_t newline[] = { '\r', '\n' };
        emitLocked( newline, sizeof( newline ) );

        return length + sizeof( newline );
    }

    // Caller must hold the lock.
    void emitLocked( const uint8_t *data, size_t length ) {
        if( length == 0 )
            return;

        Serial.write( data, length );

        for( size_t i = 0; i < length; ++i ) {
            const uint8_t ch = data[i];

            if( ch == '\r' ) {
                continue;
            } else if( ch == '\n' ) {
                commitLineLocked();
            } else if( capacity_ > 0 ) {
                pending_ += static_cast<char>( ch );
            }
        }
    }

    // Caller must hold the lock.
    void commitLineLocked() {
        if( capacity_ == 0 ) {
            pending_ = "";
            return;
        }

        size_t slot;

        if( count_ < capacity_ ) {
            slot = ( head_ + count_ ) % capacity_;
            ++count_;
        } else {
            slot = head_;
            head_ = ( head_ + 1 ) % capacity_;
        }

        lines_[slot] = pending_;
        pending_ = "";
    }

    void lockMutex() const {
#if defined( ARDUINO_ARCH_ESP32 )
        if( mutex_ != nullptr ) {
            xSemaphoreTake( mutex_, portMAX_DELAY );
        }
#else
        // ESP8266 task-level lock. Interrupts are disabled only while
        // checking/updating the flag, not while writing to Serial or Strings.
        for( ;; ) {
            noInterrupts();
            if( !locked_ ) {
                locked_ = true;
                interrupts();
                return;
            }
            interrupts();
            yield();
        }
#endif
    }

    void unlockMutex() const {
#if defined( ARDUINO_ARCH_ESP32 )
        if( mutex_ != nullptr ) {
            xSemaphoreGive( mutex_ );
        }
#else
        noInterrupts();
        locked_ = false;
        interrupts();
#endif
    }

    String *lines_ = nullptr;
    size_t capacity_ = 0;
    size_t head_ = 0;
    size_t count_ = 0;
    String pending_;

#if defined( ARDUINO_ARCH_ESP32 )
    mutable SemaphoreHandle_t mutex_ = nullptr;
#else
    mutable volatile bool locked_ = false;
#endif
};
