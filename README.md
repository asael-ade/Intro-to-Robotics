# IMU-Based Arm Motion Mimicking with a 3-DOF Robot Arm

Final project for **Intro to Robotics**.

A robot arm that mimics the motion of the wearer's arm. Three MPU-6050 IMUs worn on the upper arm, forearm and torso measure how the arm moves. A Python program turns those readings into joint angles, and an Arduino Mega drives the robot's servos through a PCA9685 servo driver.

The original goal was prosthetic-style control, with the robot copying the wearer's arm pose exactly, joint for joint. In the final system the robot closely mimics the arm's movements, but does not reproduce the pose exactly (see [Results](#results)).

| Robot joint | Follows | Measured from |
|---|---|---|
| Waist (turns left/right) | Upper arm swinging left/right | Upper-arm IMU relative to the torso IMU |
| Shoulder (tips up/down) | Upper arm raising/lowering | Upper-arm IMU (gravity) |
| Elbow (bends) | Elbow bend | Angle between the upper-arm and forearm IMUs |

The torso IMU is the reference, like the socket of a prosthetic: turning your whole body does not move the robot, only moving your arm relative to your body does. The robot's wrist pitch, wrist roll and gripper are held at fixed angles.

<!-- Add a photo or GIF of the robot following an arm here, e.g. ![demo](media/demo.gif) -->

## Contents

- [How it works](#how-it-works)
- [Repository structure](#repository-structure)
- [Hardware](#hardware)
- [Wiring](#wiring)
- [Wearing the IMUs](#wearing-the-imus)
- [Software setup](#software-setup)
- [Running it](#running-it)
- [Configuration](#configuration)
- [Kinematics](#kinematics)
- [Reliability features](#reliability-features)
- [Troubleshooting](#troubleshooting)
- [Results](#results)
- [Known limitations](#known-limitations)

## How it works

```mermaid
flowchart LR
    A["3 × MPU-6050<br/>upper arm · forearm · torso"] -- I2C --> B["Arduino Mega 2560<br/>imu_arm.ino"]
    B -- "USB serial: raw IMU data, 50 Hz" --> C["Python<br/>imu_teleop.py"]
    C -- "USB serial: waist,shoulder,elbow" --> B
    B -- I2C --> D["PCA9685 servo driver"]
    D -- PWM --> E["MG996R servos"]
```

The Arduino only does input/output: it reads the IMUs, streams their raw readings to the PC, and moves the servos to the angles it receives. All of the math happens in Python, for every sample:

1. **Orientation.** Each IMU's 3-D orientation is tracked with a Mahony filter. The gyroscope gives fast, smooth motion; the accelerometer, which senses gravity, keeps correcting the tilt so it never drifts.
2. **Calibration.** Two poses tell the program how each IMU is strapped on (see [Running it](#running-it)), so the boards can be worn in any orientation.
3. **Arm angles.** From the orientations, the program computes where the upper arm points relative to the torso (left/right and up/down) and how far the elbow is bent.
4. **Servo angles.** Each arm angle maps one-to-one onto a robot joint, then is clamped to safe limits, smoothed, and speed-limited before being sent to the Arduino.

## Repository structure

```
Directory structure:
└── asael-ade-intro-to-robotics/
    ├── Final Project/
    │   ├── imu_teleop.py
    │   └── imu_arm/
    │       └── imu_arm.ino
    ├── RobotDemo3/
    │   ├── ik.h
    │   └── RobotDemo3.ino
    └── RobotDemo4/
        ├── blob_tracker.py
        └── arm_servo_pca9685/
            └── arm_servo_pca9685.ino
```

The Arduino IDE requires the sketch to live in a folder with the same name (`imu_arm/imu_arm.ino`).

## Hardware

| Part | Notes |
|---|---|
| Arduino Mega 2560 R3 | ELEGOO Mega 2560 R3 used; an Uno/Nano also works with different I2C pins |
| PCA9685 16-channel servo driver | I2C address 0x40 |
| 3 × MPU-6050 IMU (GY-521 breakout) | ShillehTek GY-521 V2 used. Solder the headers. |
| 5-DOF robot arm + gripper with MG996R servos | Only waist, shoulder and elbow are moved |
| 5–6 V servo power supply, **at least 5 A** | Powers the servos only, never through the Arduino |
| Electrolytic capacitor, 1000–2200 µF, ≥ 10 V | Across the PCA9685's V+ terminal; smooths servo current spikes |
| Straps, tape or sleeves | To hold the IMUs firmly on the body |
| *(optional)* TCA9548A I2C multiplexer | Alternative way to connect the three IMUs (see below) |

## Wiring

All four I2C boards (three IMUs and the PCA9685) share the same two signal wires.

| From | To (Arduino Mega) |
|---|---|
| SDA on all 3 IMUs and the PCA9685 | Pin **20** (SDA) |
| SCL on all 3 IMUs and the PCA9685 | Pin **21** (SCL) |
| VCC on all 3 IMUs and the PCA9685 | 5V |
| GND on all 3 IMUs and the PCA9685 | GND |
| AD0 of IMU 0 (upper arm) | Pin **2** |
| AD0 of IMU 1 (forearm) | Pin **3** |
| AD0 of IMU 2 (torso) | Pin **4** |

- On an Uno or Nano, use A4 for SDA and A5 for SCL instead of pins 20 and 21.
- The IMUs' XDA, XCL and INT pins stay unconnected.
- **Servo power:** connect the 5–6 V supply only to the PCA9685's **V+ screw terminal**. Do not connect the PCA9685's V+ header pin to the Arduino. Add the capacitor across the V+ terminal (longer leg / unstriped side to +).
- **The AD0 order matters:** the sketch and the Python program assume pin 2 = upper arm, pin 3 = forearm, pin 4 = torso.

**Why the AD0 wires?** An MPU-6050 can only use I2C address 0x68 or 0x69, so three of them would clash. Before reading an IMU, the Arduino sets that board's AD0 pin HIGH (moving it to 0x69) and the other two LOW (0x68), and only ever reads from 0x69.

**Multiplexer alternative.** Instead of the AD0 wires, a TCA9548A can give each IMU its own bus: set `IMU_MODE 1` in the sketch, connect IMUs 0–2 to its channels 0–2, and tie the multiplexer's A0 pin to 5V (address 0x71, because the PCA9685 also answers at the default 0x70).

Keep the IMU wires as short as practical and away from the servo cables. Twisting SDA and SCL each with a ground wire helps on longer runs.

## Wearing the IMUs

Place each IMU on the **middle of a body segment**, not on a joint:

- **Upper arm:** outer side, halfway between shoulder and elbow (not over the biceps).
- **Forearm:** back of the forearm, in the half closer to the wrist.
- **Torso:** flat on the middle of the chest (breastbone), away from the shoulder and collarbone.

Any orientation works; calibration works out how each board is mounted. The boards must be held firmly so they cannot slide or rotate. Re-calibrate whenever an IMU shifts.

## Software setup

### Arduino

1. Install the [Arduino IDE](https://www.arduino.cc/en/software).
2. **Tools → Manage Libraries:** install **Adafruit PWM Servo Driver Library**.
3. **Tools → Board → Boards Manager:** make sure **Arduino AVR Boards** is version 1.8.3 or newer (needed for the I2C timeout).
4. Open `imu_arm/imu_arm.ino`, select **Tools → Board → Arduino Mega or Mega 2560**, select the port, and upload.

If the computer doesn't detect the board, check the USB chip next to its USB socket: a board with a CH340 chip needs the CH340 driver on Windows.

### Python

Requires Python 3.8 or newer.

```bash
pip install pyserial numpy opencv-python
```

Find the Arduino's serial port:

```bash
python imu_teleop.py --list-ports
```

## Running it

Close the Arduino IDE's Serial Monitor first: only one program can use the port at a time.

```bash
python imu_teleop.py --port COM3                   # Windows
python imu_teleop.py --port /dev/cu.usbmodem1101   # macOS
python imu_teleop.py --port /dev/ttyACM0           # Linux
python imu_teleop.py --port COM3 --dry-run         # read the IMUs, never move the robot
```

A first run with `--dry-run` is recommended: everything works except that no servo commands are sent.

1. **Check the status window.** A window called *imu teleop* opens. All three IMUs should show **ok**, and the mode should be **FROZEN**. Click the window so it receives keypresses.
2. **Calibrate (press `c`).** Each pose has a 5-second countdown, then 2 seconds of holding still:
   - **Pose 1:** stand upright, arm **hanging straight down**, elbow straight.
   - **Pose 2:** arm **straight out in front**, level with the floor, elbow straight.

   The window shows *calibrated - press 1 to follow* when it's done. It's easiest if a teammate presses the keys.
3. **Check the arm angles.** Move your arm and watch the *your arm* row: up/down reads about −90 hanging, 0 level and 90 straight up; left/right is positive to your left; the elbow reads 0 straight and 90 at a right angle.
4. **Follow (press `1`).** The robot moves to match your arm, limited to 180°/s so it never jumps.

| Key | Action |
|---|---|
| `c` | Calibrate (two poses) |
| `1` | Follow: the robot copies your arm |
| `0` | Freeze: the robot holds still |
| `h` | Move slowly back to the home pose |
| `q` | Quit and free the serial port |

The robot starts frozen and will not follow until it has been calibrated.

## Configuration

### `imu_teleop.py`

The settings are at the top of the file.

**Matching the robot to your arm** (`ROBOT` table). Each joint has a reference posture that is easy to see on the robot:

| Joint | Reference posture | Your angle at the reference |
|---|---|---|
| Waist | Arm faces straight ahead | 0° |
| Shoulder | Upper arm points straight up | 90° |
| Elbow | Elbow bent at a right angle | 90° |

```python
ROBOT = {
    "waist":    dict(human_ref=0,  servo_at_ref=90, dir=+1, gain=1.0),
    "shoulder": dict(human_ref=90, servo_at_ref=90, dir=+1, gain=1.0),
    "elbow":    dict(human_ref=90, servo_at_ref=90, dir=+1, gain=1.0),
}
# servo angle = servo_at_ref + dir * gain * (your angle - human_ref)
```

- `servo_at_ref`: the servo angle at which **your** robot is in the reference posture. Measure this on the robot.
- `dir`: `+1` or `-1`. Flip it if a joint moves opposite to your arm. For a "mirror" setup, where the robot faces you, set the waist's `dir` to `-1`.
- `gain`: `1.0` is one-to-one. Larger values make the robot move further than your arm.

**Other settings**

| Setting | Default | Meaning |
|---|---|---|
| `HOME` | `(90, 90, 90)` | Home pose; must match `JOINT_HOME` in the sketch |
| `LIMITS` | waist 10–170, shoulder 30–150, elbow 30–150 | Software limits for each servo (degrees) |
| `MAX_SPEED` | `180.0` | Fastest any joint may move (degrees/second) |
| `SMOOTHING_TIME` | `0.03` | Smoothing time (seconds); larger is smoother but laggier |
| `DEADBAND` | `1.0` | Ignore changes smaller than this (degrees); stops servo buzz |
| `NEAR_VERTICAL_DEG` | `25` | Waist holds when the upper arm is this close to vertical |
| `CAL_COUNTDOWN` / `CAL_HOLD` | `5.0` / `2.0` | Calibration countdown and hold time (seconds) |

### `imu_arm.ino`

| Setting | Default | Meaning |
|---|---|---|
| `IMU_MODE` | `0` | `0` = AD0 select wires, `1` = TCA9548A multiplexer |
| `AD0_PIN` | `{2, 3, 4}` | AD0 pins for upper arm, forearm, torso |
| `JOINT_CH` | `{0, 2, 3}` | PCA9685 channels for waist, shoulder, elbow |
| `FIXED` | ch 1 = 90°, ch 4 = 90°, ch 5 = 60° | Held joints: wrist pitch, wrist roll, gripper |
| `JOINT_HOME` | `{90, 90, 90}` | Home pose; must match `HOME` in Python |
| `PULSE_MIN_US` / `PULSE_MAX_US` | `500` / `2500` | Servo pulse range for 0° and 180° |
| `SAMPLE_MS` | `20` | Time between IMU samples (ms); don't go below ~15 |
| `I2C_CLOCK` | `50000` | I2C speed (Hz) |
| `USE_WATCHDOG` | `1` | Auto-reset if the program freezes (see troubleshooting) |

### Serial protocol

At 115200 baud.

| Direction | Line | Meaning |
|---|---|---|
| Arduino → PC | `I,<ms>,ax0,ay0,az0,gx0,gy0,gz0,…,gz2` | Raw readings for IMUs 0–2. Accel: 8192 counts = 1 g (±4 g). Gyro: 65.5 counts = 1°/s (±500°/s). Six zeros = that IMU wasn't read. |
| Arduino → PC | `P,<waist>,<shoulder>,<elbow>` | Sent after every start or restart: the angles the servos are holding |
| Arduino → PC | `# …` | Human-readable status message |
| PC → Arduino | `<waist>,<shoulder>,<elbow>` | Target angles in whole degrees, e.g. `120,45,70` |

## Kinematics

The controlled arm is a 3-joint revolute (RRR) articulated arm. Denavit–Hartenberg parameters (standard convention):

| Link *i* | *aᵢ* | *αᵢ* | *dᵢ* | *θᵢ* |
|---|---|---|---|---|
| 1 (waist) | 0 | +90° | *d₁* | *θ₁* |
| 2 (shoulder) | *a₂* | 0 | 0 | *θ₂* |
| 3 (elbow) | *a₃* | 0 | 0 | *θ₃* |

- *d₁*: height of the shoulder axis above the base frame.
- *a₂*: upper-arm length (shoulder axis to elbow axis).
- *a₃*: forearm length (elbow axis to the wrist, or to the gripper tip if the fixed wrist is straight).
- *θ₁* = 0: facing straight ahead, positive to the left. *θ₂* = 0: upper arm horizontal, positive upward. *θ₃* = 0: arm straight, positive bends upward.

Forward kinematics of the end point:

```
x = cos θ₁ · (a₂ cos θ₂ + a₃ cos(θ₂ + θ₃))
y = sin θ₁ · (a₂ cos θ₂ + a₃ cos(θ₂ + θ₃))
z = d₁ + a₂ sin θ₂ + a₃ sin(θ₂ + θ₃)
```

The human arm is modeled with the same structure, and the program copies the joint angles directly: *θ₁* is the upper arm's left/right angle relative to the torso, *θ₂* its elevation, and *θ₃* the elbow bend. The robot therefore reproduces the **shape** of the arm, not the position of the hand.

## Reliability features

Servo motors produce electrical noise that can disturb the I2C bus. The system is built to recover on its own:

- **Failed IMU reads:** the sketch unsticks the I2C bus and re-configures the IMU on the next sample; a missing IMU is retried once per second.
- **Freezes:** a watchdog timer resets the Arduino if the program stops for 0.5 s.
- **Restarts:** the servo angles survive a watchdog reset, so the arm holds its pose instead of snapping home, and Python continues from that pose.
- **Servo driver resets:** detected within a second and set up again.
- **Missing data:** joints whose IMU has no data hold still, and every command is speed-limited.
- **Heartbeat:** the Arduino's "L" LED flickers while the program runs. If it stops, the Arduino froze.

## Troubleshooting

| Symptom | Likely cause and fix |
|---|---|
| *no data from Arduino* in the status window | The Arduino stopped sending. Check the terminal for `Arduino:` messages. Usually servo power or noise: use a supply of at least 5 A, add the capacitor, keep IMU wires away from servo cables. |
| An IMU shows **NO DATA** | That IMU isn't answering. Check its wiring, especially its AD0 wire. |
| Wrong joint reacts when moving one IMU | Two AD0 wires are swapped. Shake each IMU while watching the Serial Monitor; the first group of six numbers should be the upper arm. |
| A joint moves the opposite way | Flip its `dir` in the `ROBOT` table. |
| A joint is offset from your pose | Set its `servo_at_ref` to the servo angle of the reference posture. |
| Waist slowly creeps, or is off after a message about a data gap | The MPU-6050 has no compass, so left/right drifts and can't recover from gaps. Press `c` to re-calibrate. |
| Calibration fails with *moved during pose…* or *wasn't level* | Hold still and level during the hold time; press `c` to try again. |
| Board restarts endlessly after uploading (never prints `# ready`) | Old bootloader on some Mega clones. Unplug and replug USB, set `USE_WATCHDOG 0`, upload again. |
| Random symbols in the Serial Monitor | Set the Serial Monitor to 115200 baud. |
| *Could not open port* | Another program (often the Serial Monitor) is using it. Close it. |

## Results

The robot closely mimicked the wearer's arm movements: swinging the arm left and right, raising and lowering it, and bending the elbow all produced the matching motion on the robot. It did not, however, copy the arm's pose exactly the way a prosthetic would.

Factors that likely contribute to the difference between mimicking a motion and copying a pose exactly:

- **Robot reference angles.** One-to-one copying depends on `servo_at_ref` matching the robot's real reference postures; any error there offsets that joint.
- **Calibration accuracy.** The two calibration poses are held by a person, never perfectly, and the errors carry into every measured angle.
- **Left/right drift.** The waist angle relies on the gyroscope and slowly drifts (see [Known limitations](#known-limitations)).
- **Different proportions.** The robot's upper-arm and forearm lengths differ from a human arm's, so even with identical joint angles the two arms look different.
- **Servo behavior.** Smoothing, the speed limit and the servos' own response add lag and small position errors.

<!-- Add your own observations here: what worked well, measured errors, photos or videos -->

## Known limitations

- **Left/right drift.** Without a magnetometer, the waist angle relies on the gyroscope and drifts by a few degrees per minute of use. Gyro offsets are refined whenever an IMU is still, but re-calibration is still needed occasionally.
- **Data gaps.** Any left/right arm motion during a data gap is lost; up/down and the elbow recover from gravity.
- **Elbow plane.** The program measures how much the elbow bends, not in which direction, and the robot's elbow only bends in the vertical plane.
- **Untracked motion.** Upper-arm twist, forearm twist, the wrist and the fingers are not copied.

## Team

<!-- Add team members, roles and course/semester details here -->
