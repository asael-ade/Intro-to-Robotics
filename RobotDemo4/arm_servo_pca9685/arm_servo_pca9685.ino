// Demo 4 - PCA9685 + MG996R version.
// Receives "waist,tilt\n" from blob_tracker.py and moves two servos through a
// PCA9685 16-channel servo driver. The Python program does not change.
//
// Library: Arduino IDE -> Tools -> Manage Libraries -> install
//          "Adafruit PWM Servo Driver Library" (works with clone boards too).
//
// Wiring (Arduino Uno/Nano; on a Mega, SDA = 20 and SCL = 21):
//   PCA9685 VCC -> Arduino 5V      (powers the chip's logic only)
//   PCA9685 GND -> Arduino GND
//   PCA9685 SDA -> A4
//   PCA9685 SCL -> A5
//   PCA9685 V+ terminal block -> separate 5-6 V supply rated for several amps
//                                (this powers the servos - NOT the Arduino's 5V)
//   Servos plug into the 3-pin headers: brown = GND, red = V+, orange = signal.

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);  // 0x40 = default I2C address

// Which PCA9685 channel (0-15) each joint is plugged into.
const uint8_t WAIST_CH = 0;
const uint8_t TILT_CH  = 1;   // wrist pitch, elbow, or shoulder - whichever you use for up/down

// Must match WAIST_HOME / TILT_HOME in blob_tracker.py.
const int WAIST_HOME = 90;
const int TILT_HOME  = 90;

// Pulse widths (microseconds) that mean 0 deg and 180 deg for an MG996R.
// MG996Rs vary from unit to unit. If a servo buzzes or strains at the
// ends of its travel, narrow this range (e.g. 600-2400). 1500 us stays the
// center (90 deg) as long as the range is symmetric.
const int PULSE_MIN_US = 500;
const int PULSE_MAX_US = 2500;

// Convert an angle to a pulse width and send it to one channel.
void setAngle(uint8_t ch, int deg) {
  deg = constrain(deg, 0, 180);
  int us = map(deg, 0, 180, PULSE_MIN_US, PULSE_MAX_US);
  pca.writeMicroseconds(ch, us);
}

void setup() {
  Serial.begin(115200);       // must match --baud in blob_tracker.py
  Serial.setTimeout(20);      // don't block long waiting for a line

  pca.begin();
  pca.setOscillatorFrequency(27000000);  // PCA9685 internal clock (~27 MHz) - makes pulse widths accurate
  pca.setPWMFreq(50);                    // servos expect a pulse every 20 ms = 50 Hz
  delay(10);

  setAngle(WAIST_CH, WAIST_HOME);
  setAngle(TILT_CH, TILT_HOME);

  // Hold the other joints in a fixed pose (edit channels/angles to match your arm):
  // setAngle(2, 100);   // shoulder
  // setAngle(3, 90);    // elbow
  // setAngle(4, 90);    // wrist roll
  // setAngle(5, 60);    // gripper
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    int comma = line.indexOf(',');
    if (comma > 0) {
      int w = line.substring(0, comma).toInt();
      int t = line.substring(comma + 1).toInt();
      setAngle(WAIST_CH, w);
      setAngle(TILT_CH, t);
    }
  }
}
