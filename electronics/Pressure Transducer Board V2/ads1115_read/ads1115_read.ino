/*
  ADS1115 -> Arduino Uno: read all four single-ended channels.

  Library: "Adafruit ADS1X15" (Library Manager; also installs Adafruit BusIO).

  Wiring (ADDR to GND gives I2C address 0x48):
    ADS1115 VDD  -> Uno 5V
    ADS1115 GND  -> Uno GND
    ADS1115 SCL  -> Uno A5
    ADS1115 SDA  -> Uno A4
    ADS1115 ADDR -> GND   (0x48; VDD = 0x49, SDA = 0x4A, SCL = 0x4B)
    Signals      -> A0..A3 (measured relative to GND)

  Do not drive any input above VDD + 0.3 V or below GND - 0.3 V.
  Setting a larger gain range (e.g. GAIN_TWO) does NOT let you measure above VDD.
*/

#include <Wire.h>
#include <Adafruit_ADS1X15.h>

Adafruit_ADS1115 ads;

// Full-scale range vs. resolution (16-bit signed, so 15 bits for positive values):
//   GAIN_TWOTHIRDS  +/-6.144 V  0.1875 mV/bit  (default)
//   GAIN_ONE        +/-4.096 V  0.125  mV/bit
//   GAIN_TWO        +/-2.048 V  0.0625 mV/bit
//   GAIN_FOUR       +/-1.024 V  0.03125 mV/bit
//   GAIN_EIGHT      +/-0.512 V  0.015625 mV/bit
//   GAIN_SIXTEEN    +/-0.256 V  0.0078125 mV/bit
const adsGain_t GAIN = GAIN_ONE;

const unsigned long SAMPLE_INTERVAL_MS = 500;

void setup() {
  Serial.begin(115200);
  while (!Serial) { ; }

  if (!ads.begin(0x48)) {
    Serial.println(F("ADS1115 not found. Check wiring and I2C address."));
    while (true) { delay(1000); }
  }

  ads.setGain(GAIN);
  ads.setDataRate(RATE_ADS1115_128SPS);  // 8, 16, 32, 64, 128 (default), 250, 475, 860 SPS

  Serial.println(F("ADS1115 ready."));
  Serial.println(F("ch0_raw,ch0_V,ch1_raw,ch1_V,ch2_raw,ch2_V,ch3_raw,ch3_V"));
}


uint8_t ch = 0;

void loop() {
  int16_t raw = ads.readADC_SingleEnded(ch);
  float volts = ads.computeVolts(raw);
  Serial.println(volts, 5);

  delay(SAMPLE_INTERVAL_MS);
}
