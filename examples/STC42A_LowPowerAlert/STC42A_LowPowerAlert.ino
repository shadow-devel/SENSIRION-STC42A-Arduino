/*
 * STC42A_LowPowerAlert.ino
 *
 * Low-power autonomous monitoring with a hardware interrupt. The STC42A samples
 * on its own at low current and pulls the INTR pin LOW when the H2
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
 * Expected behaviour: the sketch arms a 2 vol% upper alert and takes a reading
 * whenever INTR goes LOW. It prints "ALERT: H2 threshold crossed!" if H2 is above
 * the limit, or "Sensor fault" if an error flag caused the interrupt: every status
 * flag except the baseline warning also pulls INTR LOW.
 */

#include <Wire.h>
#include "STC42A.h"

STC42A sensor;

const int INTR_PIN = D2;   // XIAO D2 pad (any free GPIO can serve as an interrupt)
const float H2_LIMIT = 2.0f;  // upper alert threshold, vol% H2

// Current depends on how often it samples: the datasheet gives 7 uA at
// 0.03 Hz (about every 33 s) and 21 uA at 0.1 Hz (every 10 s). Sampling every second
// detects H2 sooner but uses much more. The datasheet gives no figure for that.
// Intervals other than 1000 ms may also affect accuracy and sensor lifetime.
const uint32_t SAMPLE_INTERVAL_MS = 1000;

volatile bool alertFlag = false;
bool armed = false;

void IRAM_ATTR onAlert() {
  alertFlag = true;  // INTR went LOW
}

// Leave low-power mode and stop measuring. Most commands are not executed while
// a measurement is running, so this must come before reading or re-arming.
void stopMonitoring() {
  sensor.exitLowPowerMode();
  sensor.stopMeasurement();
}

// Configure and start low-power monitoring. Returns false if any step failed.
bool armMonitoring() {
  stopMonitoring();
  STC42A_Status status = sensor.useSHTCompensation();

  // 1) Enable low-power mode (also activates the INTR pin).
  if (status == STC42A_OK) status = sensor.enableLowPowerMode();

  // 2) Arm the alert thresholds (in vol% H2). Set only the ones you need;
  //    a threshold of 0 disables that side. Here: alarm above +2 vol%.
  if (status == STC42A_OK) status = sensor.setAlertUpperThreshold(H2_LIMIT);
  // if (status == STC42A_OK) status = sensor.setAlertLowerThreshold(-1.0f); // (optional)

  // 3) Start measuring. This clears the alarm: the INTR pin goes HIGH, then LOW
  //    on a threshold cross.
  alertFlag = false;
  if (status == STC42A_OK) status = sensor.startContinuousMeasurement(SAMPLE_INTERVAL_MS);

  if (status != STC42A_OK) {
    Serial.print("Arming failed, will retry: ");
    Serial.println(STC42A::errorToString(status));
    return false;
  }
  return true;
}

// Take a normal measurement and report why INTR fired.
void reportCause() {
  stopMonitoring();
  STC42A_Measurement m;
  STC42A_Status status = sensor.measureSingleShot(m);
  if (status != STC42A_OK) {
    Serial.print("INTR fired, cause unknown (read failed: ");
    Serial.print(STC42A::errorToString(status));
    Serial.println(")");
    return;
  }

  bool fault = m.status & STC42A_STATUS_ERROR_MASK;
  if (m.h2 >= H2_LIMIT) {
    Serial.println("ALERT: H2 threshold crossed!");
  } else if (!fault) {
    Serial.println("INTR fired, but H2 is back below the limit.");
  }
  if (fault) {
    Serial.print("Sensor fault, reading may be unreliable. Status: 0x");
    Serial.println(m.status, HEX);
    if (m.status & STC42A_STATUS_NO_BASELINE) {
      Serial.println("  No baseline: run an FRC in clean air (see STC42A_SensorInfo).");
    }
  }
  Serial.print("  Measured H2: ");
  Serial.print(m.h2, 2);
  Serial.println(" vol%");
}

void setup() {
  Serial.begin(115200);
  // Wait up to 3 s for USB serial, then carry on so it also runs without a PC.
  for (uint32_t t0 = millis(); !Serial && millis() - t0 < 3000;) delay(10);

  pinMode(INTR_PIN, INPUT_PULLUP);  // INTR idles HIGH, pulses LOW on alert
  attachInterrupt(digitalPinToInterrupt(INTR_PIN), onAlert, FALLING);

  Wire.begin(SDA, SCL);  // XIAO I2C: D4=SDA, D5=SCL
  Wire.setClock(100000);

  if (!sensor.begin(Wire)) {
    Serial.println("STC42A not found - check wiring.");
    while (true) delay(1000);
  }

  armed = armMonitoring();
  if (armed) Serial.println("Low-power monitoring armed. Waiting for H2 alert...");
}

void loop() {
  if (!armed) {
    delay(1000);
    armed = armMonitoring();
    if (armed) Serial.println("Low-power monitoring armed. Waiting for H2 alert...");
  } else if (alertFlag) {
    reportCause();
    armed = armMonitoring();  // restarting the measurement clears the alarm
  }

  delay(10);
}
