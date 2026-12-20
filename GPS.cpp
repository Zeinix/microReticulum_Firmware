// The Adafruit nRF52 core declares these HardwareSerial members without
// defining them. With RTTI enabled, which exceptions need on this platform,
// using Serial1 then fails to link because the type information is emitted
// alongside the first of them. Uart overrides every one it uses.
#if defined(HAS_GPS) && defined(ARDUINO_ARCH_NRF52)

#include <Arduino.h>

void HardwareSerial::begin(unsigned long) {}
void HardwareSerial::begin(unsigned long, uint16_t) {}
void HardwareSerial::end() {}
int HardwareSerial::availableForWrite(void) { return 0; }

#endif
