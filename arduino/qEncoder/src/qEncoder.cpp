#include "qEncoder.h"

#include <limits.h>

namespace {
const int8_t QUAD_TABLE[16] = { 0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0 };

bool hasInterrupt( uint8_t pin ) { return digitalPinToInterrupt( pin ) != NOT_AN_INTERRUPT; }
} // namespace

qEncoder *volatile qEncoder::instances_[MAX_INSTANCES] = { nullptr, nullptr, nullptr, nullptr };

qEncoder::qEncoder()
    : ticks_( 0 ), previousAB_( 0 ), pinA_( 0 ), pinB_( 0 ), transitionsPerDetent_( 4 ), slot_( -1 ), started_( false ), edgeHead_( 0 ), edgeTail_( 0 ),
      edgeOverflow_( false ) {
    for( uint8_t i = 0; i < BUTTON_COUNT; ++i ) {
        buttons_[i] = { -1, false, false, false, false, 0 };
    }
}

qEncoder::~qEncoder() { end(); }

bool qEncoder::begin( uint8_t pinA, uint8_t pinB, int8_t buttonAPin, int8_t buttonBPin, int8_t buttonCPin, int8_t buttonDPin, uint8_t transitionsPerDetent ) {
    end();

    if( pinA == pinB || transitionsPerDetent == 0 ) {
        return false;
    }

    const int8_t requestedPins[BUTTON_COUNT] = { buttonAPin, buttonBPin, buttonCPin, buttonDPin };

    // All configured pins must be distinct and support interrupts.
    for( uint8_t i = 0; i < BUTTON_COUNT; ++i ) {
        if( requestedPins[i] < 0 ) {
            continue;
        }

        const uint8_t pin = static_cast<uint8_t>( requestedPins[i] );

        if( pin == pinA || pin == pinB || !hasInterrupt( pin ) ) {
            return false;
        }

        for( uint8_t j = 0; j < i; ++j ) {
            if( requestedPins[j] >= 0 && requestedPins[j] == requestedPins[i] ) {
                return false;
            }
        }
    }

    if( !hasInterrupt( pinA ) || !hasInterrupt( pinB ) ) {
        return false;
    }

    int8_t availableSlot = -1;
    for( uint8_t i = 0; i < MAX_INSTANCES; ++i ) {
        if( instances_[i] == nullptr ) {
            availableSlot = static_cast<int8_t>( i );
            break;
        }
    }

    if( availableSlot < 0 ) {
        return false;
    }

    // Avoid replacing another active instance's interrupt on the same pin.
    for( uint8_t i = 0; i < MAX_INSTANCES; ++i ) {
        qEncoder *other = instances_[i];
        if( other == nullptr ) {
            continue;
        }

        if( pinA == other->pinA_ || pinA == other->pinB_ || pinB == other->pinA_ || pinB == other->pinB_ ) {
            return false;
        }

        for( uint8_t j = 0; j < BUTTON_COUNT; ++j ) {
            const int8_t otherButtonPin = other->buttons_[j].pin;
            if( otherButtonPin < 0 ) {
                continue;
            }

            if( pinA == static_cast<uint8_t>( otherButtonPin ) || pinB == static_cast<uint8_t>( otherButtonPin ) ) {
                return false;
            }

            for( uint8_t k = 0; k < BUTTON_COUNT; ++k ) {
                if( requestedPins[k] >= 0 && requestedPins[k] == otherButtonPin ) {
                    return false;
                }
            }
        }

        for( uint8_t j = 0; j < BUTTON_COUNT; ++j ) {
            if( requestedPins[j] < 0 ) {
                continue;
            }

            const uint8_t requested = static_cast<uint8_t>( requestedPins[j] );
            if( requested == other->pinA_ || requested == other->pinB_ ) {
                return false;
            }
        }
    }

    pinA_ = pinA;
    pinB_ = pinB;
    transitionsPerDetent_ = transitionsPerDetent;
    slot_ = availableSlot;

    pinMode( pinA_, INPUT_PULLUP );
    pinMode( pinB_, INPUT_PULLUP );

    const uint32_t nowUs = micros();

    for( uint8_t i = 0; i < BUTTON_COUNT; ++i ) {
        buttons_[i] = { requestedPins[i], false, false, false, false, nowUs };

        if( buttons_[i].pin >= 0 ) {
            pinMode( static_cast<uint8_t>( buttons_[i].pin ), INPUT_PULLUP );

            const bool pressed = digitalRead( static_cast<uint8_t>( buttons_[i].pin ) ) == LOW;

            // Treat the initial physical state as stable; don't emit an event
            // just because begin() was called while a button was held.
            buttons_[i].candidatePressed = pressed;
            buttons_[i].stablePressed = pressed;
        }
    }

    const uint8_t a = digitalRead( pinA_ ) ? 1 : 0;
    const uint8_t b = digitalRead( pinB_ ) ? 1 : 0;
    previousAB_ = ( a << 1 ) | b;

    ticks_ = 0;
    edgeHead_ = 0;
    edgeTail_ = 0;
    edgeOverflow_ = false;

    instances_[slot_] = this;
    started_ = true;
    attachSlotInterrupts();

    return true;
}

void qEncoder::end() {
    if( !started_ ) {
        return;
    }

    detachSlotInterrupts();

    if( slot_ >= 0 && slot_ < MAX_INSTANCES ) {
        instances_[slot_] = nullptr;
    }

    started_ = false;
    slot_ = -1;
}

int32_t qEncoder::ticks() const {
    int32_t value;

#if defined( ARDUINO_ARCH_ESP32 )
    portENTER_CRITICAL( const_cast<portMUX_TYPE *>( &mux_ ) );
    value = ticks_;
    portEXIT_CRITICAL( const_cast<portMUX_TYPE *>( &mux_ ) );
#else
    noInterrupts();
    value = ticks_;
    interrupts();
#endif

    return value;
}

int32_t qEncoder::detents() const { return ticks() / transitionsPerDetent_; }

void qEncoder::setTicks( int32_t value ) {
#if defined( ARDUINO_ARCH_ESP32 )
    portENTER_CRITICAL( &mux_ );
    ticks_ = value;
    portEXIT_CRITICAL( &mux_ );
#else
    noInterrupts();
    ticks_ = value;
    interrupts();
#endif
}

void qEncoder::setDetents( int32_t value ) {
    const int64_t maxDetents = static_cast<int64_t>( INT32_MAX ) / transitionsPerDetent_;
    const int64_t minDetents = static_cast<int64_t>( INT32_MIN ) / transitionsPerDetent_;

    int64_t clampedValue = value;

    if( clampedValue > maxDetents ) {
        clampedValue = maxDetents;
    } else if( clampedValue < minDetents ) {
        clampedValue = minDetents;
    }

    setTicks( static_cast<int32_t>( clampedValue * transitionsPerDetent_ ) );
}

void qEncoder::update() {
    const uint32_t nowUs = micros();

    recoverFromQueueOverflow( nowUs );

    ButtonEdge edge;
    while( popButtonEdge( edge ) ) {
        updateButtonFromEdge( edge );
    }

    for( uint8_t i = 0; i < BUTTON_COUNT; ++i ) {
        ButtonState &button = buttons_[i];

        if( button.pin < 0 ) {
            continue;
        }

        if( button.candidatePressed != button.stablePressed && static_cast<uint32_t>( nowUs - button.lastChangeUs ) >= DEBOUNCE_US ) {
            commitButtonState( button );
        }
    }
}

void qEncoder::updateButtonFromEdge( const ButtonEdge &edge ) {
    if( edge.buttonIndex >= BUTTON_COUNT ) {
        return;
    }

    ButtonState &button = buttons_[edge.buttonIndex];

    if( button.pin < 0 ) {
        return;
    }

    // If the old candidate had already been stable long enough before this
    // edge, accept it before starting the next candidate state.
    if( button.candidatePressed != button.stablePressed && static_cast<uint32_t>( edge.timeUs - button.lastChangeUs ) >= DEBOUNCE_US ) {
        commitButtonState( button );
    }

    if( edge.pressed != button.candidatePressed ) {
        button.candidatePressed = edge.pressed;
        button.lastChangeUs = edge.timeUs;
    }
}

void qEncoder::commitButtonState( ButtonState &button ) {
    button.stablePressed = button.candidatePressed;

    if( button.stablePressed ) {
        button.pressedEvent = true;
    } else {
        button.releasedEvent = true;
    }
}

bool qEncoder::popButtonEdge( ButtonEdge &edge ) {
#if defined( ARDUINO_ARCH_ESP32 )
    portENTER_CRITICAL( &mux_ );

    if( edgeTail_ == edgeHead_ ) {
        portEXIT_CRITICAL( &mux_ );
        return false;
    }

    edge = edgeQueue_[edgeTail_];
    edgeTail_ = static_cast<uint8_t>( ( edgeTail_ + 1 ) % EDGE_QUEUE_SIZE );

    portEXIT_CRITICAL( &mux_ );
#else
    noInterrupts();

    if( edgeTail_ == edgeHead_ ) {
        interrupts();
        return false;
    }

    edge = edgeQueue_[edgeTail_];
    edgeTail_ = static_cast<uint8_t>( ( edgeTail_ + 1 ) % EDGE_QUEUE_SIZE );

    interrupts();
#endif

    return true;
}

bool qEncoder::recoverFromQueueOverflow( uint32_t nowUs ) {
    bool recovered = false;

#if defined( ARDUINO_ARCH_ESP32 )
    portENTER_CRITICAL( &mux_ );

    if( edgeOverflow_ ) {
        edgeTail_ = edgeHead_;
        edgeOverflow_ = false;

        for( uint8_t i = 0; i < BUTTON_COUNT; ++i ) {
            ButtonState &button = buttons_[i];

            if( button.pin >= 0 ) {
                button.candidatePressed = digitalRead( static_cast<uint8_t>( button.pin ) ) == LOW;
                button.lastChangeUs = nowUs;
            }
        }

        recovered = true;
    }

    portEXIT_CRITICAL( &mux_ );
#else
    noInterrupts();

    if( edgeOverflow_ ) {
        edgeTail_ = edgeHead_;
        edgeOverflow_ = false;

        for( uint8_t i = 0; i < BUTTON_COUNT; ++i ) {
            ButtonState &button = buttons_[i];

            if( button.pin >= 0 ) {
                button.candidatePressed = digitalRead( static_cast<uint8_t>( button.pin ) ) == LOW;
                button.lastChangeUs = nowUs;
            }
        }

        recovered = true;
    }

    interrupts();
#endif

    return recovered;
}

void qEncoder::enqueueButtonEdge( uint8_t buttonIndex, bool pressed, uint32_t timeUs ) {
#if defined( ARDUINO_ARCH_ESP32 )
    portENTER_CRITICAL_ISR( &mux_ );
#endif

    const uint8_t nextHead = static_cast<uint8_t>( ( edgeHead_ + 1 ) % EDGE_QUEUE_SIZE );

    if( nextHead == edgeTail_ ) {
        edgeOverflow_ = true;
    } else {
        edgeQueue_[edgeHead_] = { buttonIndex, pressed, timeUs };
        edgeHead_ = nextHead;
    }

#if defined( ARDUINO_ARCH_ESP32 )
    portEXIT_CRITICAL_ISR( &mux_ );
#endif
}

bool qEncoder::takeButtonAPressed() { return takeButtonPressed( 0 ); }

bool qEncoder::takeButtonBPressed() { return takeButtonPressed( 1 ); }

bool qEncoder::takeButtonCPressed() { return takeButtonPressed( 2 ); }

bool qEncoder::takeButtonDPressed() { return takeButtonPressed( 3 ); }

bool qEncoder::takeButtonPressed( uint8_t buttonIndex ) {
    if( buttonIndex >= BUTTON_COUNT ) {
        return false;
    }

    const bool event = buttons_[buttonIndex].pressedEvent;
    buttons_[buttonIndex].pressedEvent = false;
    return event;
}

bool qEncoder::isButtonAHeld() const { return isButtonHeld( 0 ); }

bool qEncoder::isButtonBHeld() const { return isButtonHeld( 1 ); }

bool qEncoder::isButtonCHeld() const { return isButtonHeld( 2 ); }

bool qEncoder::isButtonDHeld() const { return isButtonHeld( 3 ); }

bool qEncoder::isButtonHeld( uint8_t buttonIndex ) const {
    if( buttonIndex >= BUTTON_COUNT ) {
        return false;
    }

    return buttons_[buttonIndex].stablePressed;
}

bool qEncoder::takeButtonAReleased() { return takeButtonReleased( 0 ); }

bool qEncoder::takeButtonBReleased() { return takeButtonReleased( 1 ); }

bool qEncoder::takeButtonCReleased() { return takeButtonReleased( 2 ); }

bool qEncoder::takeButtonDReleased() { return takeButtonReleased( 3 ); }

bool qEncoder::takeButtonReleased( uint8_t buttonIndex ) {
    if( buttonIndex >= BUTTON_COUNT ) {
        return false;
    }

    const bool event = buttons_[buttonIndex].releasedEvent;
    buttons_[buttonIndex].releasedEvent = false;
    return event;
}

void qEncoder::handleEncoderISR() {
    const uint8_t a = digitalRead( pinA_ ) ? 1 : 0;
    const uint8_t b = digitalRead( pinB_ ) ? 1 : 0;
    const uint8_t currentAB = ( a << 1 ) | b;

    const bool knobPressed = buttons_[0].pin >= 0 && digitalRead( static_cast<uint8_t>( buttons_[0].pin ) ) == LOW;

#if defined( ARDUINO_ARCH_ESP32 )
    portENTER_CRITICAL_ISR( &mux_ );
#endif

    const int8_t delta = QUAD_TABLE[( previousAB_ << 2 ) | currentAB];

    if( !knobPressed ) {
        if( delta > 0 && ticks_ < INT32_MAX ) {
            ++ticks_;
        } else if( delta < 0 && ticks_ > INT32_MIN ) {
            --ticks_;
        }
    }

    // Keep this synchronized even while the knob button is held.
    previousAB_ = currentAB;

#if defined( ARDUINO_ARCH_ESP32 )
    portEXIT_CRITICAL_ISR( &mux_ );
#endif
}

void qEncoder::dispatchA( uint8_t slot ) {
    qEncoder *instance = instances_[slot];
    if( instance != nullptr ) {
        instance->handleEncoderISR();
    }
}

void qEncoder::dispatchB( uint8_t slot ) {
    qEncoder *instance = instances_[slot];
    if( instance != nullptr ) {
        instance->handleEncoderISR();
    }
}

void qEncoder::dispatchButton( uint8_t slot, uint8_t buttonIndex ) {
    qEncoder *instance = instances_[slot];

    if( instance == nullptr || buttonIndex >= BUTTON_COUNT ) {
        return;
    }

    const int8_t pin = instance->buttons_[buttonIndex].pin;
    if( pin < 0 ) {
        return;
    }

    const bool pressed = digitalRead( static_cast<uint8_t>( pin ) ) == LOW;
    instance->enqueueButtonEdge( buttonIndex, pressed, micros() );
}

void qEncoder::isrA0() { dispatchA( 0 ); }
void qEncoder::isrB0() { dispatchB( 0 ); }
void qEncoder::isrA1() { dispatchA( 1 ); }
void qEncoder::isrB1() { dispatchB( 1 ); }
void qEncoder::isrA2() { dispatchA( 2 ); }
void qEncoder::isrB2() { dispatchB( 2 ); }
void qEncoder::isrA3() { dispatchA( 3 ); }
void qEncoder::isrB3() { dispatchB( 3 ); }

void qEncoder::buttonA0() { dispatchButton( 0, 0 ); }
void qEncoder::buttonB0() { dispatchButton( 0, 1 ); }
void qEncoder::buttonC0() { dispatchButton( 0, 2 ); }
void qEncoder::buttonD0() { dispatchButton( 0, 3 ); }

void qEncoder::buttonA1() { dispatchButton( 1, 0 ); }
void qEncoder::buttonB1() { dispatchButton( 1, 1 ); }
void qEncoder::buttonC1() { dispatchButton( 1, 2 ); }
void qEncoder::buttonD1() { dispatchButton( 1, 3 ); }

void qEncoder::buttonA2() { dispatchButton( 2, 0 ); }
void qEncoder::buttonB2() { dispatchButton( 2, 1 ); }
void qEncoder::buttonC2() { dispatchButton( 2, 2 ); }
void qEncoder::buttonD2() { dispatchButton( 2, 3 ); }

void qEncoder::buttonA3() { dispatchButton( 3, 0 ); }
void qEncoder::buttonB3() { dispatchButton( 3, 1 ); }
void qEncoder::buttonC3() { dispatchButton( 3, 2 ); }
void qEncoder::buttonD3() { dispatchButton( 3, 3 ); }

void qEncoder::attachSlotInterrupts() {
    void ( *isrA[MAX_INSTANCES] )() = { isrA0, isrA1, isrA2, isrA3 };
    void ( *isrB[MAX_INSTANCES] )() = { isrB0, isrB1, isrB2, isrB3 };

    void ( *buttonIsrs[MAX_INSTANCES][BUTTON_COUNT] )() = { { buttonA0, buttonB0, buttonC0, buttonD0 },
                                                            { buttonA1, buttonB1, buttonC1, buttonD1 },
                                                            { buttonA2, buttonB2, buttonC2, buttonD2 },
                                                            { buttonA3, buttonB3, buttonC3, buttonD3 } };

    attachInterrupt( digitalPinToInterrupt( pinA_ ), isrA[slot_], CHANGE );
    attachInterrupt( digitalPinToInterrupt( pinB_ ), isrB[slot_], CHANGE );

    for( uint8_t i = 0; i < BUTTON_COUNT; ++i ) {
        if( buttons_[i].pin >= 0 ) {
            const uint8_t pin = static_cast<uint8_t>( buttons_[i].pin );
            attachInterrupt( digitalPinToInterrupt( pin ), buttonIsrs[slot_][i], CHANGE );
        }
    }
}

void qEncoder::detachSlotInterrupts() {
    void ( *buttonIsrs[MAX_INSTANCES][BUTTON_COUNT] )() = { { buttonA0, buttonB0, buttonC0, buttonD0 },
                                                            { buttonA1, buttonB1, buttonC1, buttonD1 },
                                                            { buttonA2, buttonB2, buttonC2, buttonD2 },
                                                            { buttonA3, buttonB3, buttonC3, buttonD3 } };

    detachInterrupt( digitalPinToInterrupt( pinA_ ) );
    detachInterrupt( digitalPinToInterrupt( pinB_ ) );

    for( uint8_t i = 0; i < BUTTON_COUNT; ++i ) {
        if( buttons_[i].pin >= 0 ) {
            const uint8_t pin = static_cast<uint8_t>( buttons_[i].pin );
            detachInterrupt( digitalPinToInterrupt( pin ) );
        }
    }
}
