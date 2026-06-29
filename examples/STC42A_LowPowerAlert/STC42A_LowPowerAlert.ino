/*
 * STC42A_LowPowerAlert.ino
 *
 * Low-power autonomous monitoring with a hardware interrupt. The STC42A samples
 * on its own at very low current and pulls the INTR pin LOW when the H2
 * concentration crosses a configured threshold - waking the microcontroller.
 *
 * In low-power mode there is NO data output; the sensor only signals threshold
 * crossings on the INTR pin. After a wake-up you typically exit low-power mode
 * and take a normal measurement to read the actual concentration.
 *
 * Board:  Seeed XIAO ESP32 (C3/S3/C6).
 * Wiring: STC42A SDA  -> D4
 *         STC42A SCL  -> D5
 *         STC42A INTR -> D2   (interrupt input; idle HIGH, alert LOW)
 *         VDD -> 3V3, VSS -> GND.
 *
 * Expected behaviour: the sketch arms a 2 vol% upper alert, then prints
 * "ALERT: H2 threshold crossed!" whenever INTR goes LOW.
 */

#include <Wire.h>
#include "STC42A.h"

STC42A sensor;

const int INTR_PIN = D2;   // XIAO D2 pad (any free GPIO can serve as an interrupt)
volatile bool alertFlag = false;

void IRAM_ATTR onAlert() {
  alertFlag = true;  // INTR went LOW
}

void setup() {
  Serial.begin(115200);
  while (!Serial) {}

  pinMode(INTR_PIN, INPUT_PULLUP);  // INTR idles HIGH, pulses LOW on alert
  attachInterrupt(digitalPinToInterrupt(INTR_PIN), onAlert, FALLING);

  Wire.begin(SDA, SCL);  // XIAO I2C: D4=SDA, D5=SCL
  Wire.setClock(100000);

  if (!sensor.begin(Wire)) {
    Serial.println("STC42A not found - check wiring.");
    while (true) delay(1000);
  }

  sensor.useSHTCompensation();

  // 1) Enable low-power mode (also activates the INTR pin).
  sensor.enableLowPowerMode();

  // 2) Arm the alert thresholds (in vol% H2). Set only the ones you need;
  //    a threshold of 0 disables that side. Here: alarm above +2 vol%.
  sensor.setAlertUpperThreshold(2.0f);   // upper limit at 2 vol%
  // sensor.setAlertLowerThreshold(-1.0f); // (optional) lower limit at -1 vol%

  // 3) Start measuring. The INTR pin goes HIGH, then LOW on a threshold cross.
  sensor.startContinuousMeasurement(1000);

  Serial.println("Low-power monitoring armed. Waiting for H2 alert...");
}

void loop() {
  if (alertFlag) {
    alertFlag = false;
    Serial.println("ALERT: H2 threshold crossed!");

    // Read the actual concentration: exit low-power mode and take a measurement.
    sensor.exitLowPowerMode();
    STC42A_Measurement m;
    if (sensor.measureSingleShot(m) == STC42A_OK) {
      Serial.print("  Measured H2: ");
      Serial.print(m.h2, 2);
      Serial.println(" vol%");
    }

    // Re-arm low-power monitoring. Restarting the measurement clears the alarm.
    sensor.enableLowPowerMode();
    sensor.setAlertUpperThreshold(2.0f);
    sensor.startContinuousMeasurement(1000);
  }

  delay(10);
}
