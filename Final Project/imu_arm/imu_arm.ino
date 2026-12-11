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
//       P,<waist>,<shoulder>,<elbow>  - sent once after every start/restart:
//                                       the pose the servos are holding.
//       Lines starting with '#' are status messages for a human to read.
//   IN  (PC -> Arduino): "waist,shoulder,elbow\n" in whole degrees, e.g. "90,120,75"
//
// Library: "Adafruit PWM Servo Driver Library" (same one as before).
//          The IMUs are read with plain Wire calls, so no IMU library is needed.
//
// ---------------------------------------------------------------------------
// WIRING - Arduino Mega 2560 (on an Uno/Nano use A4 for SDA and A5 for SCL)
//   PCA9685: VCC->5V  GND->GND  SDA->20  SCL->21
//            V+ terminal -> separate 5-6 V supply rated for several amps
//            (plus a 1000-2200 uF capacitor across V+ and GND, + leg to V+).
//   Each MPU-6050 (ShillehTek GY-521 V2):  VCC->5V  GND->GND  SDA->20  SCL->21
//   (every I2C device shares the same two SDA/SCL wires; XDA, XCL, INT stay unconnected)
//   IMU 0 = upper arm, IMU 1 = forearm, IMU 2 = torso (chest).
//
//   Problem: an MPU-6050 can only be at address 0x68 or 0x69, so three of them
//   can't each have their own address. Two fixes - choose one with IMU_MODE:
//
//   IMU_MODE 0 - "AD0 select" trick (no extra parts):
//       IMU 0 (upper arm) AD0 -> pin 2
//       IMU 1 (forearm)   AD0 -> pin 3
//       IMU 2 (torso)     AD0 -> pin 4
//     Before reading an IMU we drive its AD0 pin HIGH (moves it to 0x69) and the
//     other two LOW (they sit at 0x68), then we only ever talk to 0x69.
//
//   IMU_MODE 1 - TCA9548A I2C multiplexer:
//       TCA9548A VIN->5V  GND->GND  SDA->20  SCL->21  and  A0->5V (address 0x71)
//       IMU 0 on SD0/SC0, IMU 1 on SD1/SC1, IMU 2 on SD2/SC2. Leave AD0 unconnected.
//     (0x71 because the PCA9685 also answers at the default 0x70.)
//
//   Keep IMU wires short and away from the servo cables. Twist SDA together
//   with a GND wire, and SCL with another GND.
// ---------------------------------------------------------------------------
//
// SELF-RECOVERY (servo noise can upset the I2C bus; these keep it running):
//   1. A failed IMU read -> unstick the I2C bus and re-configure that IMU.
//   2. A watchdog timer resets the Arduino if the program ever freezes.
//   3. The servo angles survive that reset, so the arm doesn't snap home.
//   4. The I2C bus runs at 50 kHz, which tolerates noise and long wires better.
//   5. If the servo driver itself gets reset, it is set up again automatically.
//   The "L" LED flickers while the program is running; if it stops, it froze.

#include <Wire.h>
#include <avr/wdt.h>
#include <Adafruit_PWMServoDriver.h>

// ======================= SETTINGS YOU MAY CHANGE =======================
#define IMU_MODE 0                 // 0 = AD0 select trick, 1 = TCA9548A multiplexer

// Watchdog: 1 = reset automatically if the program freezes for half a second.
// Some Mega clones have an old bootloader that gets stuck resetting over and
// over after a watchdog reset (the board never starts, the L LED keeps
// flashing). If that happens: unplug the USB cable and plug it back in,
// set this to 0, and upload again.
#define USE_WATCHDOG 1

const uint8_t NUM_IMUS = 3;
const uint8_t AD0_PIN[NUM_IMUS] = {2, 3, 4};    // mode 0 only: upper arm, forearm, torso
const uint8_t MUX_ADDR = 0x71;                  // mode 1 only
const uint8_t MUX_CH[NUM_IMUS]  = {0, 1, 2};    // mode 1 only

const unsigned long I2C_CLOCK = 50000;   // 50 kHz. Slower = more tolerant of noise and long wires.
const unsigned long IMU_RETRY_MS = 1000; // how often to retry an IMU that keeps failing

// Servos. The robot keeps all 5 joints physically; we only MOVE three.
// (0 waist, 1 wrist pitch, 2 shoulder, 3 elbow, 4 wrist roll, 5 gripper)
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
uint8_t pcaPrescale = 0;          // the PCA9685's frequency setting; changes if the chip resets

bool imuOk[NUM_IMUS];             // was the last read from each IMU good?
unsigned long nextRetry[NUM_IMUS];

// ---------------------------------------------------------------------------
// SERVO ANGLES THAT SURVIVE A RESET
// Variables in the ".noinit" memory section are NOT cleared when the Arduino
// resets - only when the power is removed. We keep the current servo angles
// there, so after a watchdog reset the arm holds its pose instead of jumping
// home. A "magic" number and a checksum tell real saved angles apart from the
// random leftovers in memory after power-up (then we use the home pose).
// ---------------------------------------------------------------------------
const uint32_t SAVED_MAGIC = 0x5E2A0D17;
struct SavedPose {
  uint32_t magic;
  int16_t  deg[NUM_JOINTS];
  uint16_t check;
};
SavedPose saved __attribute__((section(".noinit")));

uint16_t poseChecksum() {
  uint16_t c = 0xA5A5;
  for (uint8_t j = 0; j < NUM_JOINTS; j++) c = c * 31 + (uint16_t)saved.deg[j];
  return c;
}

bool savedPoseValid() {
  if (saved.magic != SAVED_MAGIC || saved.check != poseChecksum()) return false;
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    if (saved.deg[j] < 0 || saved.deg[j] > 180) return false;
  }
  return true;
}

// Convert an angle to a pulse width and send it to one channel.
void setAngle(uint8_t ch, int deg) {
  deg = constrain(deg, 0, 180);
  int us = map(deg, 0, 180, PULSE_MIN_US, PULSE_MAX_US);
  pca.writeMicroseconds(ch, us);
}

// Move controlled joint j (0 waist, 1 shoulder, 2 elbow) and remember the angle.
void setJoint(uint8_t j, int deg) {
  deg = constrain(deg, 0, 180);
  saved.deg[j] = deg;
  saved.check = poseChecksum();
  setAngle(JOINT_CH[j], deg);
}

// Send every servo its angle: the three controlled joints and the fixed ones.
void applyAllServos() {
  for (uint8_t j = 0; j < NUM_JOINTS; j++) setAngle(JOINT_CH[j], saved.deg[j]);
  for (uint8_t k = 0; k < sizeof(FIXED) / sizeof(FIXED[0]); k++) setAngle(FIXED[k].ch, FIXED[k].deg);
}

// ---------------------------------------------------------------------------
// I2C BUS
// ---------------------------------------------------------------------------

// Start (or restart) the I2C bus with our settings.
void startI2C() {
  Wire.begin();
  Wire.setClock(I2C_CLOCK);
  Wire.setWireTimeout(3000, true);   // a stuck transfer gives up after 3 ms
}

// Unstick the I2C bus. If noise interrupted a transfer, an IMU can be left
// holding the data line (SDA) low, waiting for clock pulses that never come,
// and nobody else can talk. Sending up to 9 clock pulses lets it finish its
// byte and let go; then a STOP signal tells every device the transfer is over.
void recoverBus() {
  Wire.end();
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);
  delayMicroseconds(10);
  for (uint8_t k = 0; k < 9 && digitalRead(SDA) == LOW; k++) {
    pinMode(SCL, OUTPUT);            // pull the clock low...
    digitalWrite(SCL, LOW);
    delayMicroseconds(10);
    pinMode(SCL, INPUT_PULLUP);      // ...and let it float back high
    delayMicroseconds(10);
  }
  pinMode(SDA, OUTPUT);              // STOP: data goes low -> high while clock is high
  digitalWrite(SDA, LOW);
  delayMicroseconds(10);
  pinMode(SDA, INPUT_PULLUP);
  delayMicroseconds(10);
  startI2C();
}

// ---------------------------------------------------------------------------
// SERVO DRIVER (PCA9685)
// ---------------------------------------------------------------------------

// Set up the PCA9685 and send every servo its angle.
// pca.begin() restarts the I2C bus with default settings, so we re-apply ours after it.
void setupPca() {
  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(50);
  startI2C();
  delay(10);
  pcaPrescale = pca.readPrescale();
  applyAllServos();
}

// A power dip can reset the PCA9685 without resetting the Arduino. Its
// frequency setting then returns to the factory value, so if that setting
// changed, set the chip up again.
void checkPca() {
  if (pca.readPrescale() != pcaPrescale) {
    Serial.println(F("# servo driver was reset - setting it up again"));
    setupPca();
  }
}

// ---------------------------------------------------------------------------
// IMUs
// ---------------------------------------------------------------------------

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

// Wake up and configure IMU i. Returns its WHO_AM_I value, or -1 if it didn't answer.
int configureImu(uint8_t i) {
  selectImu(i);
  int who = readReg(REG_WHO_AM_I);
  bool ok = who >= 0
         && writeReg(REG_PWR_MGMT_1, 0x01)     // wake up, use the gyro's clock (more stable)
         && writeReg(REG_CONFIG, 0x03)         // built-in low-pass filter ~44 Hz (less noise)
         && writeReg(REG_SMPLRT_DIV, 4)        // internal sample rate 200 Hz
         && writeReg(REG_GYRO_CONFIG, 0x08)    // gyro range +/-500 deg/s (arms move fast)
         && writeReg(REG_ACCEL_CONFIG, 0x08);  // accel range +/-4 g
  return ok ? who : -1;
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
  // An IMU that was reset by a power dip goes back to sleep and reads all
  // zeros, so treat that as a failure too (it needs configuring again).
  for (uint8_t k = 0; k < 6; k++) if (out[k] != 0) return true;
  return false;
}

// Read IMU i; if that fails, unstick the bus and re-configure the IMU.
// Returns true if out[] holds good data.
bool readImuWithRecovery(uint8_t i, int16_t out[6]) {
  if (readImu(i, out)) {
    if (!imuOk[i]) {
      imuOk[i] = true;
      Serial.print(F("# IMU "));
      Serial.print(i);
      Serial.println(F(": recovered"));
    }
    return true;
  }
  if (imuOk[i]) {                      // first failure: report it and retry straight away
    imuOk[i] = false;
    nextRetry[i] = millis();
    Serial.print(F("# IMU "));
    Serial.print(i);
    Serial.println(F(": read failed - recovering"));
  }
  if ((long)(millis() - nextRetry[i]) >= 0) {   // don't retry a missing IMU every sample
    nextRetry[i] = millis() + IMU_RETRY_MS;
    recoverBus();
    if (configureImu(i) >= 0 && readImu(i, out)) {
      imuOk[i] = true;
      Serial.print(F("# IMU "));
      Serial.print(i);
      Serial.println(F(": recovered"));
      return true;
    }
  }
  return false;
}

// ---------------------------------------------------------------------------
// Receiving "waist,shoulder,elbow\n" without ever blocking
// ---------------------------------------------------------------------------
char lineBuf[32];
uint8_t lineLen = 0;

void handleCommand(char *s) {
  int a[NUM_JOINTS];
  if (sscanf(s, "%d,%d,%d", &a[0], &a[1], &a[2]) == NUM_JOINTS) {
    for (uint8_t j = 0; j < NUM_JOINTS; j++) setJoint(j, a[j]);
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
unsigned long lastPcaCheck = 0;

void setup() {
  MCUSR = 0;
  wdt_disable();                       // in case we got here from a watchdog reset

  Serial.begin(115200);                // must match --baud in imu_teleop.py
  pinMode(LED_BUILTIN, OUTPUT);

#if IMU_MODE == 0
  for (uint8_t k = 0; k < NUM_IMUS; k++) {
    pinMode(AD0_PIN[k], OUTPUT);
    digitalWrite(AD0_PIN[k], LOW);
  }
#endif

  // Servo angles: the ones saved before a reset, or home after power-up.
  bool restored = savedPoseValid();
  if (!restored) {
    saved.magic = SAVED_MAGIC;
    for (uint8_t j = 0; j < NUM_JOINTS; j++) saved.deg[j] = JOINT_HOME[j];
    saved.check = poseChecksum();
  }
  setupPca();                          // also starts the I2C bus with our settings
  Serial.println(restored ? F("# restarted - holding the last servo angles")
                          : F("# power-up - servos to home"));

  delay(100);                          // IMUs need a moment after power-up
  for (uint8_t i = 0; i < NUM_IMUS; i++) {
    int who = configureImu(i);
    imuOk[i] = who >= 0;
    nextRetry[i] = 0;
    Serial.print(F("# IMU "));
    Serial.print(i);
    if (who >= 0) {
      Serial.print(F(": OK (WHO_AM_I = 0x"));
      Serial.print(who, HEX);          // 0x68 for a genuine MPU-6050; clones vary
      Serial.println(')');
    } else {
      Serial.println(F(": NOT FOUND - check its wiring"));
    }
  }

  // Tell the PC which pose the servos are holding, so it continues from there.
  Serial.print(F("P"));
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    Serial.print(',');
    Serial.print(saved.deg[j]);
  }
  Serial.println();
  Serial.println(F("# ready"));

#if USE_WATCHDOG
  wdt_enable(WDTO_500MS);              // from now on, a freeze longer than 0.5 s resets the board
#endif
}

void loop() {
#if USE_WATCHDOG
  wdt_reset();                         // "still alive" - holds off the watchdog reset
#endif
  readSerialCommands();

  unsigned long now = millis();
  if (now - lastPcaCheck >= 1000) {    // once a second: is the servo driver still set up?
    lastPcaCheck = now;
    checkPca();
  }

  if (now - lastSample >= SAMPLE_MS) {
    lastSample = now;
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));   // heartbeat: flickers while running

    // Read all three IMUs first, then print, so recovery messages never land
    // in the middle of a data line.
    int16_t v[NUM_IMUS][6];
    for (uint8_t i = 0; i < NUM_IMUS; i++) {
      if (!readImuWithRecovery(i, v[i])) {
        for (uint8_t k = 0; k < 6; k++) v[i][k] = 0;   // all zeros = "no data" to Python
      }
    }
    Serial.print('I');
    Serial.print(',');
    Serial.print(now);                 // timestamp, so Python knows the exact time step
    for (uint8_t i = 0; i < NUM_IMUS; i++) {
      for (uint8_t k = 0; k < 6; k++) {
        Serial.print(',');
        Serial.print(v[i][k]);
      }
    }
    Serial.println();
  }
}