/*
 * STC42A_SingleShot.ino
 *
 * On-demand (single-shot) H2 measurement. Each call triggers one conversion,
 * waits ~78 ms, and reads the result. Useful for low-duty-cycle / battery
 * applications where you sample occasionally rather than continuously.
 *
 * Board:  Seeed XIAO ESP32 (SDA=D4, SCL=D5, VDD=3V3, VSS=GND).
 *
 * Expected Serial Monitor output (every 5 s):
 *
 *   Single-shot H2: 0.03 vol%   T: 24.9 C
 *   Single-shot H2: 0.02 vol%   T: 24.9 C
 *   ...
 */

#include <Wire.h>
#include "STC42A.h"

STC42A sensor;

void setup() {
  Serial.begin(115200);
  while (!Serial) {}

  Wire.begin(SDA, SCL);  // XIAO I2C: D4=SDA, D5=SCL
  Wire.setClock(100000);

  if (!sensor.begin(Wire)) {
    Serial.println("STC42A not found - check wiring.");
    while (true) delay(1000);
  }

  // Use the on-board SHT41A-AD1B for RH/T compensation.
  sensor.useSHTCompensation();
  sensor.enablePressureCompensation();
  sensor.setPressure(1013.0f);
}

void loop() {
  STC42A_Measurement m;

  // measureSingleShot() = startSingleMeasurement() + wait + readMeasurement().
  STC42A_Status status = sensor.measureSingleShot(m);

  if (status == STC42A_OK) {
    Serial.print("Single-shot H2: ");
    Serial.print(m.h2, 2);
    Serial.print(" vol%   T: ");
    Serial.print(m.temperature, 1);
    Serial.println(" C");
  } else {
    Serial.print("Measurement failed: ");
    Serial.println(STC42A::errorToString(status));
  }

  delay(5000);  // sample every 5 seconds
}
