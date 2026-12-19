#ifndef QENCODER_H
#define QENCODER_H

#include <Arduino.h>

#if defined( ARDUINO_ARCH_ESP32 )
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#define QENC_ISR_ATTR IRAM_ATTR
#else
#define QENC_ISR_ATTR
#endif

class qEncoder {
  public:
    qEncoder();
    ~qEncoder();

    qEncoder( const qEncoder & ) = delete;
    qEncoder &operator=( const qEncoder & ) = delete;

    bool begin( uint8_t pinA, uint8_t pinB, int8_t buttonAPin = -1, int8_t buttonBPin = -1, int8_t buttonCPin = -1, int8_t buttonDPin = -1,
                uint8_t transitionsPerDetent = 4 );

    void end();
    void update();

    int32_t ticks() const;
    int32_t detents() const;
    void setTicks( int32_t value );
    void setDetents( int32_t value );

    bool takeButtonAPressed();
    bool takeButtonBPressed();
    bool takeButtonCPressed();
    bool takeButtonDPressed();

    bool isButtonAHeld() const;
    bool isButtonBHeld() const;
    bool isButtonCHeld() const;
    bool isButtonDHeld() const;

    bool takeButtonAReleased();
    bool takeButtonBReleased();
    bool takeButtonCReleased();
    bool takeButtonDReleased();

  private:
    enum : uint8_t { MAX_INSTANCES = 4, BUTTON_COUNT = 4, EDGE_QUEUE_SIZE = 32 };

    static const uint32_t DEBOUNCE_US = 35000UL;

    struct ButtonState {
        int8_t pin;
        bool candidatePressed;
        bool stablePressed;
        bool pressedEvent;
        bool releasedEvent;
        uint32_t lastChangeUs;
    };

    struct ButtonEdge {
        uint8_t buttonIndex;
        bool pressed;
        uint32_t timeUs;
    };

    int32_t ticks_;
    uint8_t previousAB_;
    uint8_t pinA_;
    uint8_t pinB_;
    uint8_t transitionsPerDetent_;
    int8_t slot_;
    bool started_;

    ButtonState buttons_[BUTTON_COUNT];

    // The ISR is the producer; update() is the consumer.
    ButtonEdge edgeQueue_[EDGE_QUEUE_SIZE];
    volatile uint8_t edgeHead_;
    volatile uint8_t edgeTail_;
    volatile bool edgeOverflow_;

#if defined( ARDUINO_ARCH_ESP32 )
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
#endif

    static qEncoder *volatile instances_[MAX_INSTANCES];

    void attachSlotInterrupts();
    void detachSlotInterrupts();

    void updateButtonFromEdge( const ButtonEdge &edge );
    void commitButtonState( ButtonState &button );
    bool popButtonEdge( ButtonEdge &edge );
    bool recoverFromQueueOverflow( uint32_t nowUs );

    bool takeButtonPressed( uint8_t buttonIndex );
    bool isButtonHeld( uint8_t buttonIndex ) const;
    bool takeButtonReleased( uint8_t buttonIndex );

    void QENC_ISR_ATTR enqueueButtonEdge( uint8_t buttonIndex, bool pressed, uint32_t timeUs );
    void QENC_ISR_ATTR handleEncoderISR();

    static void QENC_ISR_ATTR dispatchA( uint8_t slot );
    static void QENC_ISR_ATTR dispatchB( uint8_t slot );
    static void QENC_ISR_ATTR dispatchButton( uint8_t slot, uint8_t buttonIndex );

    static void QENC_ISR_ATTR isrA0();
    static void QENC_ISR_ATTR isrB0();
    static void QENC_ISR_ATTR isrA1();
    static void QENC_ISR_ATTR isrB1();
    static void QENC_ISR_ATTR isrA2();
    static void QENC_ISR_ATTR isrB2();
    static void QENC_ISR_ATTR isrA3();
    static void QENC_ISR_ATTR isrB3();

    static void QENC_ISR_ATTR buttonA0();
    static void QENC_ISR_ATTR buttonB0();
    static void QENC_ISR_ATTR buttonC0();
    static void QENC_ISR_ATTR buttonD0();

    static void QENC_ISR_ATTR buttonA1();
    static void QENC_ISR_ATTR buttonB1();
    static void QENC_ISR_ATTR buttonC1();
    static void QENC_ISR_ATTR buttonD1();

    static void QENC_ISR_ATTR buttonA2();
    static void QENC_ISR_ATTR buttonB2();
    static void QENC_ISR_ATTR buttonC2();
    static void QENC_ISR_ATTR buttonD2();

    static void QENC_ISR_ATTR buttonA3();
    static void QENC_ISR_ATTR buttonB3();
    static void QENC_ISR_ATTR buttonC3();
    static void QENC_ISR_ATTR buttonD3();
};

#endif
