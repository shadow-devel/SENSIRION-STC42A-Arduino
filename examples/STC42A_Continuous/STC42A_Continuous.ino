/*
 * STC42A_Continuous.ino
 *
 * Quickstart: continuous H2 measurement on the SEK-STC42A evaluation kit using
 * AUTOMATIC humidity/temperature compensation from the on-board SHT41A-AD1B.
 *
 * Board:  Seeed XIAO ESP32 (C3/S3/C6) - 3.3 V logic, connects directly to the bus.
 * Wiring: STC42A SDA -> D4,  STC42A SCL -> D5,
 *         VDD -> 3V3,  VSS -> GND.  (The SEK-STC42A board carries the I2C pull-ups.)
 *
 * Expected Serial Monitor output (115200 baud), once per second:
 *
 *   STC42A found. Product 0x08030103  Serial 0x0000A1B2C3D4E5F6
 *   H2: 0.02 vol%  T: 24.86 C  RH: 41.3 %  P: 1013 hPa  status: 0x0000
 *   H2: 0.01 vol%  T: 24.88 C  RH: 41.2 %  P: 1013 hPa  status: 0x0000
 *   ...
 */

#include <Wire.h>
#include "STC42A.h"

STC42A sensor;  // default I2C address 0x29

void setup() {
  Serial.begin(115200);
  while (!Serial) { /* wait for USB serial on native-USB boards */ }

  Wire.begin(SDA, SCL);  // XIAO I2C: D4=SDA, D5=SCL (resolved by the board's macros)
  Wire.setClock(100000); // 100 kHz Standard-mode (raise to 400000 if wiring allows)

  if (!sensor.begin(Wire)) {
    Serial.println("STC42A not found - check wiring and I2C address.");
    while (true) delay(1000);
  }

  uint32_t product;
  uint64_t serial;
  sensor.readProductInfo(product, serial);
  Serial.print("STC42A found. Product 0x");
  Serial.print(product, HEX);
  Serial.print("  Serial 0x");
  printHex64(serial);
  Serial.println();

  // Tell the STC42A to pull RH and T from the on-board SHT41A-AD1B itself.
  // (Compensation must be configured BEFORE starting the measurement.)
  sensor.useSHTCompensation();

  // Optionally provide ambient pressure for best accuracy (defaults to 1013 hPa).
  sensor.enablePressureCompensation();
  sensor.setPressure(1013.0f);

  // Start sampling once per second (1000 ms).
  sensor.startContinuousMeasurement(1000);
}

void loop() {
  STC42A_Measurement m;
  STC42A_Status status = sensor.readMeasurement(m);

  if (status == STC42A_ERR_NO_DATA) {
    // No fresh sample yet; poll again shortly.
    delay(50);
    return;
  }
  if (status != STC42A_OK) {
    Serial.print("Read error: ");
    Serial.println(STC42A::errorToString(status));
    delay(1000);
    return;
  }

  Serial.print("H2: ");   Serial.print(m.h2, 2);          Serial.print(" vol%  ");
  Serial.print("T: ");    Serial.print(m.temperature, 2); Serial.print(" C  ");
  Serial.print("RH: ");   Serial.print(m.humidity, 1);    Serial.print(" %  ");
  Serial.print("P: ");    Serial.print(m.pressure, 0);    Serial.print(" hPa  ");
  Serial.print("status: 0x");
  if (m.status < 0x1000) Serial.print("0");
  if (m.status < 0x0100) Serial.print("0");
  if (m.status < 0x0010) Serial.print("0");
  Serial.println(m.status, HEX);

  if (m.status & STC42A_STATUS_ERROR_MASK) {
    Serial.println("  ! status flag set - reading may be unreliable");
  }

  delay(1000);  // match the 1 Hz sampling interval
}

// Helper: print a 64-bit value as 16 hex digits (Serial.print can't do 64-bit).
void printHex64(uint64_t value) {
  for (int shift = 60; shift >= 0; shift -= 4) {
    Serial.print((int)((value >> shift) & 0xF), HEX);
  }
}
