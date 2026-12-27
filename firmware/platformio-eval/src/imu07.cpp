// MMY V2.1B bench ID check only. Run on the 07 logic supply with no motors.
#include <Arduino.h>
#include <SPI.h>

namespace {
constexpr uint8_t kRun = 16, kServoOeN = 38;
constexpr uint8_t kLocal = 39, kHeader = 10;
constexpr uint8_t kSck = 12, kMiso = 13, kMosi = 11;

uint8_t deviceId(uint8_t cs) {
    // ICM-42688-P, bank 0 after reset. Read only the WHO_AM_I register.
    digitalWrite(kHeader, HIGH);
    digitalWrite(kLocal, HIGH);
    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
    digitalWrite(cs, LOW);
    SPI.transfer(0x80 | 0x75);
    const auto id = SPI.transfer(0x00);
    digitalWrite(cs, HIGH);
    SPI.endTransaction();
    return id;
}
}  // namespace

void setup() {
    pinMode(kRun, OUTPUT);
    digitalWrite(kRun, LOW);
    pinMode(kServoOeN, INPUT_PULLUP);
    pinMode(kLocal, INPUT_PULLUP);
    pinMode(kHeader, INPUT_PULLUP);
    pinMode(kLocal, OUTPUT);
    digitalWrite(kLocal, HIGH);
    pinMode(kHeader, OUTPUT);
    digitalWrite(kHeader, HIGH);
    Serial.begin(115200);
    SPI.begin(kSck, kMiso, kMosi, -1);
    delay(150);
}

void loop() {
    const auto local = deviceId(kLocal);
    const auto external = deviceId(kHeader);
    Serial.printf("U6 GPIO39 = 0x%02X %s   J4 GPIO10 = 0x%02X %s   RUN_REQ=0\n",
                  local, local == 0x47 ? "OK" : "--",
                  external, external == 0x47 ? "OK" : "--");
    delay(1000);
}