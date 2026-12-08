// Demo 5 - Prosthetic-style IMU control of a 3-DOF arm (waist, shoulder, elbow).
// Pairs with imu_teleop.py.
//
// The Arduino only does input/output. imu_teleop.py does all the math
// (filtering, calibration, mapping your arm onto the robot).
//
//   OUT (Arduino -> PC), 50 times per second, one text line:
//       I,<millis>,ax0,ay0,az0,gx0,gy0,gz0,ax1,...,gz1,ax2,...,gz2
//       Raw MPU-6050 numbers: accel +/-4 g (8192 counts per g),
//                             gyro  +/-500 deg/s (65.5 counts per deg/s).
//       Lines starting with '#' are status messages for a human to read.
//   IN  (PC -> Arduino): "waist,shoulder,elbow\n" in whole degrees, e.g. "90,120,75"
//       (same idea as "waist,tilt\n" in arm_servo_pca9685.ino, with one more number)
//
// Library: "Adafruit PWM Servo Driver Library" (same one as before).
//          The IMUs are read with plain Wire calls, so no IMU library is needed.
//
// ---------------------------------------------------------------------------
// WIRING (Arduino Uno/Nano; on a Mega, SDA = 20 and SCL = 21)
//   PCA9685: exactly as before (VCC->5V, GND->GND, SDA->A4, SCL->A5,
//            V+ terminal -> separate 5-6 V supply rated for several amps).
//   Each MPU-6050 (ShillehTek GY-521 V2) board:  VCC->5V  GND->GND  SDA->A4  SCL->A5
//   (every I2C device shares the same two SDA/SCL wires; XDA, XCL, INT stay unconnected)
//   IMU 0 = upper arm, IMU 1 = forearm, IMU 2 = torso (chest).
//   If you bought the unsoldered boards, solder the header pins first - a
//   pin that's just pushed through the holes will cut out as your arm moves.
//
//   Problem: an MPU-6050 can only be at address 0x68 or 0x69, so three of them
//   can't each have their own address. Two fixes - choose one with IMU_MODE:
//
//   IMU_MODE 0 - "AD0 select" trick (no extra parts):
//       IMU 0 (upper arm) AD0 -> D2
//       IMU 1 (forearm)   AD0 -> D3
//       IMU 2 (torso)     AD0 -> D4
//     Before reading an IMU we drive its AD0 pin HIGH (moves it to 0x69) and the
//     other two LOW (they sit at 0x68), then we only ever talk to 0x69.
//     This is a common hobby trick. Strictly, the MPU-6050 chip is a 3.3 V part,
//     so if you'd rather not put 5 V on AD0, use mode 1.
//
//   IMU_MODE 1 - TCA9548A I2C multiplexer (about $3, the most reliable option):
//       TCA9548A VIN->5V  GND->GND  SDA->A4  SCL->A5  and  A0->5V (address 0x71)
//       IMU 0 on SD0/SC0, IMU 1 on SD1/SC1, IMU 2 on SD2/SC2. Leave AD0 unconnected.
//     Why 0x71 instead of the default 0x70? The PCA9685 ALSO answers at 0x70
//     (its "all call" address), so the two boards would collide.
//
//   Keep IMU wires short - I2C is meant for short distances. For wires longer
//   than ~50 cm, twist SDA together with a GND wire, and SCL with another GND.
// ---------------------------------------------------------------------------

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// ======================= SETTINGS YOU MAY CHANGE =======================
#define IMU_MODE 0                 // 0 = AD0 select trick, 1 = TCA9548A multiplexer

const uint8_t NUM_IMUS = 3;
const uint8_t AD0_PIN[NUM_IMUS] = {2, 3, 4};    // mode 0 only
const uint8_t MUX_ADDR = 0x71;                  // mode 1 only
const uint8_t MUX_CH[NUM_IMUS]  = {0, 1, 2};    // mode 1 only

// Servos. The robot keeps all 5 joints physically; we just only MOVE three.
// Channel numbers follow the comments in arm_servo_pca9685.ino
// (0 waist, 1 wrist pitch, 2 shoulder, 3 elbow, 4 wrist roll, 5 gripper).
// Edit them to match how YOUR arm is plugged in.
const uint8_t NUM_JOINTS = 3;
const uint8_t JOINT_CH[NUM_JOINTS]   = {0, 2, 3};    // waist, shoulder, elbow
const int     JOINT_HOME[NUM_JOINTS] = {90, 90, 90}; // must match HOME in imu_teleop.py

// Joints we no longer control are held in a fixed pose: {channel, angle}.
struct FixedJoint { uint8_t ch; int deg; };
const FixedJoint FIXED[] = { {1, 90},    // wrist pitch
                             {4, 90},    // wrist roll
                             {5, 60} };  // gripper

// Same MG996R pulse range as before (narrow it if a servo buzzes at the ends).
const int PULSE_MIN_US = 500;
const int PULSE_MAX_US = 2500;

const unsigned long SAMPLE_MS = 20;    // 20 ms -> 50 IMU samples per second
// ========================================================================

#if IMU_MODE == 1
const uint8_t IMU_ADDR = 0x68;   // every IMU sits at 0x68 behind its own mux channel
#else
const uint8_t IMU_ADDR = 0x69;   // the selected IMU is the only one at 0x69
#endif

// MPU-6050 register addresses (from the MPU-6050 register map datasheet)
const uint8_t REG_SMPLRT_DIV   = 0x19;
const uint8_t REG_CONFIG       = 0x1A;
const uint8_t REG_GYRO_CONFIG  = 0x1B;
const uint8_t REG_ACCEL_CONFIG = 0x1C;
const uint8_t REG_ACCEL_XOUT_H = 0x3B;   // first of 14 data bytes
const uint8_t REG_PWR_MGMT_1   = 0x6B;
const uint8_t REG_WHO_AM_I     = 0x75;

Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);

// Convert an angle to a pulse width and send it to one channel (same as before).
void setAngle(uint8_t ch, int deg) {
  deg = constrain(deg, 0, 180);
  int us = map(deg, 0, 180, PULSE_MIN_US, PULSE_MAX_US);
  pca.writeMicroseconds(ch, us);
}

// Make IMU number i the one we're talking to.
void selectImu(uint8_t i) {
#if IMU_MODE == 1
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(1 << MUX_CH[i]);          // turn on only that multiplexer channel
  Wire.endTransmission();
#else
  for (uint8_t k = 0; k < NUM_IMUS; k++) {
    digitalWrite(AD0_PIN[k], k == i ? HIGH : LOW);
  }
  delayMicroseconds(20);               // let the address pin settle
#endif
}

// Write one byte to a register of the currently selected IMU. true = success.
bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

// Read one byte from a register. Returns -1 if the IMU didn't answer.
int readReg(uint8_t reg) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(IMU_ADDR, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

// Wake up and configure IMU i. Returns true if it answered.
bool initImu(uint8_t i) {
  selectImu(i);
  int who = readReg(REG_WHO_AM_I);
  bool ok = who >= 0
         && writeReg(REG_PWR_MGMT_1, 0x01)     // wake up, use the gyro's clock (more stable)
         && writeReg(REG_CONFIG, 0x03)         // built-in low-pass filter ~44 Hz (less noise)
         && writeReg(REG_SMPLRT_DIV, 4)        // internal sample rate 200 Hz
         && writeReg(REG_GYRO_CONFIG, 0x08)    // gyro range +/-500 deg/s (arms move fast)
         && writeReg(REG_ACCEL_CONFIG, 0x08);  // accel range +/-4 g
  Serial.print(F("# IMU "));
  Serial.print(i);
  if (ok) {
    Serial.print(F(": OK (WHO_AM_I = 0x"));
    Serial.print(who, HEX);                    // 0x68 for a genuine MPU-6050; clones vary
    Serial.println(')');
  } else {
    Serial.println(F(": NOT FOUND - check its wiring"));
  }
  return ok;
}

// Read accel x,y,z and gyro x,y,z of IMU i into out[0..5]. true = success.
bool readImu(uint8_t i, int16_t out[6]) {
  selectImu(i);
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(IMU_ADDR, (uint8_t)14) != 14) return false;
  uint8_t b[14];
  for (uint8_t k = 0; k < 14; k++) b[k] = Wire.read();
  // Each value is 2 bytes, high byte first. Bytes 6-7 are temperature (skipped).
  out[0] = (b[0]  << 8) | b[1];    // accel x
  out[1] = (b[2]  << 8) | b[3];    // accel y
  out[2] = (b[4]  << 8) | b[5];    // accel z
  out[3] = (b[8]  << 8) | b[9];    // gyro x
  out[4] = (b[10] << 8) | b[11];   // gyro y
  out[5] = (b[12] << 8) | b[13];   // gyro z
  return true;
}

// ---- Receiving "waist,shoulder,elbow\n" without ever blocking ----
// We collect characters one at a time and only act when a whole line has
// arrived, so the 50 Hz IMU stream never pauses while waiting for the PC.
char lineBuf[32];
uint8_t lineLen = 0;

void handleCommand(char *s) {
  int a[NUM_JOINTS];
  if (sscanf(s, "%d,%d,%d", &a[0], &a[1], &a[2]) == NUM_JOINTS) {
    for (uint8_t j = 0; j < NUM_JOINTS; j++) setAngle(JOINT_CH[j], a[j]);
  }
}

void readSerialCommands() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      lineBuf[lineLen] = '\0';
      handleCommand(lineBuf);
      lineLen = 0;
    } else if (c != '\r' && lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    }
  }
}

unsigned long lastSample = 0;

void setup() {
  Serial.begin(115200);                // must match --baud in imu_teleop.py

  Wire.begin();
  Wire.setClock(100000);               // 100 kHz: slower, but tolerates longer IMU wires
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);     // a loose wire can't freeze the Arduino forever
#endif

#if IMU_MODE == 0
  for (uint8_t k = 0; k < NUM_IMUS; k++) {
    pinMode(AD0_PIN[k], OUTPUT);
    digitalWrite(AD0_PIN[k], LOW);
  }
#endif

  // Servos first, so the arm goes to a known pose right away.
  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(50);
  delay(10);
  for (uint8_t j = 0; j < NUM_JOINTS; j++) setAngle(JOINT_CH[j], JOINT_HOME[j]);
  for (uint8_t k = 0; k < sizeof(FIXED) / sizeof(FIXED[0]); k++) setAngle(FIXED[k].ch, FIXED[k].deg);

  delay(100);                          // IMUs need a moment after power-up
  for (uint8_t i = 0; i < NUM_IMUS; i++) initImu(i);
  Serial.println(F("# ready"));
}

void loop() {
  readSerialCommands();

  unsigned long now = millis();
  if (now - lastSample >= SAMPLE_MS) {
    lastSample = now;
    Serial.print('I');
    Serial.print(',');
    Serial.print(now);                 // timestamp, so Python knows the exact time step
    for (uint8_t i = 0; i < NUM_IMUS; i++) {
      int16_t v[6];
      if (!readImu(i, v)) {
        for (uint8_t k = 0; k < 6; k++) v[k] = 0;   // all zeros = "no data" to Python
      }
      for (uint8_t k = 0; k < 6; k++) {
        Serial.print(',');
        Serial.print(v[k]);
      }
    }
    Serial.println();
  }
}
