// Board 06 build and link probe only. Keep both power stages asleep.
#include <Arduino.h>
#include <SimpleFOC.h>
#include <drivers/drv8316/drv8316.h>
#include <encoders/mt6701/MagneticSensorMT6701SSI.h>

#if !defined(STM32G431xx) || defined(USBCON)
#error Board 06 needs STM32G431 and reserves PA11/PA12 for SSI chip selects.
#endif

// Interleave each high output with its complementary low output.
// Phase ordering, current direction and gain still require bench calibration.
DRV8316Driver6PWM left(PA8, PA7, PA9, PB0, PA10, PB1, PB12);
DRV8316Driver6PWM right(PC6, PB3, PB8, PB4, PB9, PB5, PA15);
LowsideCurrentSense senseLeft(300.0f, PA1, PA2, PA3);
LowsideCurrentSense senseRight(300.0f, PA0, PA4, PB2);
MagneticSensorMT6701SSI angleLeft(PA11);
MagneticSensorMT6701SSI angleRight(PA12);

void setup() {
    pinMode(PB7, OUTPUT);
    pinMode(PB6, OUTPUT);
    digitalWrite(PB7, LOW);
    digitalWrite(PB6, LOW);
    // Deliberately omit driver, sensor, SPI and PWM initialization.
}

void loop() { delay(1000); }
