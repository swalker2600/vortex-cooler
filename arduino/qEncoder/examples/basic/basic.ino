#include <qEncoder.h>

qEncoder encoder;

void setup() {
    Serial.begin( 115200 );

    // Change these pins to match your board and wiring.
    // Buttons A-D are optional; pass -1 for an unused button.
    if( !encoder.begin( 2, 3, 4, 5, 6, 7 ) ) {
        Serial.println( "Could not start encoder" );
    }
}

void loop() {
    encoder.update();

    static int32_t lastDetents = 0;
    const int32_t currentDetents = encoder.detents();

    if( currentDetents != lastDetents ) {
        lastDetents = currentDetents;
        Serial.print( "Encoder detents: " );
        Serial.println( currentDetents );
    }

    if( encoder.takeButtonAPressed() ) {
        Serial.println( "Button A pressed" );
    }

    if( encoder.takeButtonBPressed() ) {
        Serial.println( "Button B pressed" );
    }

    if( encoder.takeButtonCPressed() ) {
        Serial.println( "Button C pressed" );
    }

    if( encoder.takeButtonDPressed() ) {
        Serial.println( "Button D pressed" );
    }
}
