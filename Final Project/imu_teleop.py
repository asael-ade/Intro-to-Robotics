"""
Demo 5 - Prosthetic-style IMU control of a 3-DOF robot arm.

THE IDEA
    The robot arm copies YOUR arm joint for joint, like a prosthetic would:
        robot waist    <- your upper arm swinging left / right
        robot shoulder <- your upper arm raising / lowering
        robot elbow    <- how far your elbow is bent
    Point your arm 40 degrees to the left and 20 degrees up with a 60-degree
    elbow bend, and the robot takes that same pose.

    Three MPU-6050 IMUs:  0 = upper arm,  1 = forearm,  2 = torso (chest).
    The torso IMU is the reference - like the socket of a prosthetic. Your arm
    is measured RELATIVE TO YOUR BODY, so turning your whole body (or walking
    around) does not swing the robot; only moving your arm does.

WHAT HAPPENS TO EVERY SAMPLE (50 per second by default; set by SAMPLE_MS in imu_arm.ino.
All timing here uses the Arduino's timestamps, so any rate works)
    1. Raw numbers -> physical units (g and degrees/second).
    2. Each IMU's full 3-D orientation is updated with a MAHONY FILTER:
       the gyro rotates the estimate (fast and smooth), and the accelerometer,
       which feels gravity, keeps nudging "which way is up" back into place
       so tilt never drifts.
    3. From the orientations we compute your arm's direction relative to your
       torso (left/right angle and up/down angle) and your elbow bend.
    4. Those become robot servo angles (1 body degree = 1 robot degree),
       clamped to safe limits, smoothed, speed-limited and sent to the Arduino.

ONE HONEST LIMITATION
    An MPU-6050 has no compass. It can always tell up/down from gravity, but
    it can only track left/right turning by adding up gyro readings, which
    slowly drifts (a few degrees per minute is typical). We fight this three
    ways: the gyro offset is measured at calibration, it keeps being refined
    whenever an IMU is still, and the torso IMU cancels out whole-body turns.
    If the waist slowly cre
    eps, just re-calibrate (press c).

Install:   pip install pyserial numpy opencv-python
Run:       python imu_teleop.py --list-ports                 (find the Arduino's port)
           python imu_teleop.py --port COM3                  (Windows)
           python imu_teleop.py --port /dev/cu.usbmodem1101  (Mac)
           python imu_teleop.py --port /dev/ttyACM0          (Linux)
           python imu_teleop.py --port COM3 --dry-run        (read IMUs, never move the robot)

Keys (click the "imu teleop" window first so it receives keypresses):
    c = calibrate: two poses, each with a 5-second countdown, then 2 s still
        (change CAL_COUNTDOWN and CAL_HOLD to adjust).
          pose 1: stand upright, let your arm HANG STRAIGHT DOWN, elbow straight
          pose 2: same, but arm STRAIGHT OUT IN FRONT, level with the floor
                  (like pointing at something across the room)
    1 = follow (robot copies your arm)      0 = frozen (robot holds still)
    h = go home slowly                      q = quit

MOUNTING THE IMUs (straps, tape or a sleeve - they must not slide)
    Upper arm (between shoulder and elbow), forearm (between elbow and wrist),
    torso (chest or sternum). ANY orientation works: calibration pose 1 works
    out which direction of each board lies along your arm. Just re-calibrate
    whenever an IMU gets bumped or re-strapped.
"""

import argparse   # reads command-line options like --port
import math       # atan2, acos, degrees ...
import time       # Arduino reset delay, "no data" timeout

import cv2          # only used for the status window and the keyboard
import numpy as np  # vectors, quaternions, averaging

# =====================================================================
# SETTINGS YOU WILL LIKELY CHANGE
# =====================================================================

JOINT_NAMES = ("waist", "shoulder", "elbow")

# Robot pose at startup and when you press h. Must match JOINT_HOME in imu_arm.ino.
HOME = (90, 90, 90)

# Software limits so we never drive a servo into its mechanical end stop.
LIMITS = ((10, 170),   # waist
          (30, 150),   # shoulder
          (30, 150))   # elbow

# HOW YOUR ARM ANGLES BECOME SERVO ANGLES
# For each joint we pick a "reference posture" you can easily see on the robot:
#   waist:    the arm faces straight ahead                 (your arm angle: 0 = straight ahead)
#   shoulder: the upper arm points straight UP              (your arm angle: 90 = straight up)
#   elbow:    the elbow is bent at a right angle            (your arm angle: 90 = right angle)
#   servo_at_ref  the servo angle at which YOUR robot is in that posture. LOOK AT
#                 YOUR ROBOT and fix these - this is what makes its pose match yours.
#   dir           +1 or -1. Flip it if that robot joint moves opposite to yours.
#   gain          1.0 = one-to-one (prosthetic feel). 1.5 = robot moves 1.5x as far.
# Then:  servo angle = servo_at_ref + dir * gain * (your angle - your angle at reference)
ROBOT = {
    "waist":    dict(human_ref=0,  servo_at_ref=90, dir=+1, gain=1.0),
    "shoulder": dict(human_ref=90, servo_at_ref=45, dir=-1, gain=1.0),
    "elbow":    dict(human_ref=90, servo_at_ref=90, dir=+1, gain=1.0),
}

IMU_NAMES = ("upper arm", "forearm", "torso")   # IMU 0, 1, 2 in imu_arm.ino
UPPER, FORE, TORSO = 0, 1, 2

# When your upper arm points within this many degrees of straight down (or
# up), "left/right" has no clear meaning - like the North Pole has no
# direction to "east". The waist then simply holds its position.
# It also holds if your arm points more than WAIST_MAX_AZIMUTH behind you.
NEAR_VERTICAL_DEG = 25
WAIST_MAX_AZIMUTH = 120

# Responsiveness. A prosthetic should feel immediate, so these are fairly brisk.
SMOOTHING_TIME = 0.03  # seconds for the robot to close most of the gap to your arm
                        # (bigger = smoother but laggier). Works at any sample rate.
MAX_SPEED = 180.0   # fastest any joint may move, degrees per second
DEADBAND = 1.0      # ignore changes smaller than this (stops servo buzz)

# Mahony filter: how strongly gravity corrects the tilt estimate (1/seconds).
# Higher = less drift but more shaking when you move quickly.
KP = 1.0

# Gyro offset refinement: while an IMU turns slower than STILL_DPS, nudge its
# stored offset toward what it reads (that reading IS the offset when still).
STILL_DPS = 1.5
BIAS_TIME = 4.0        # seconds of stillness for the offset to mostly update

# Calibration: the two poses, and their timing in SECONDS. Timing uses the
# Arduino's own clock, so it's the same whatever SAMPLE_MS is in the sketch.
CAL_POSES = ("pose 1: arm HANGING STRAIGHT DOWN, elbow straight",
             "pose 2: arm STRAIGHT OUT IN FRONT, level")
CAL_COUNTDOWN = 5.0    # seconds to get into each pose
CAL_HOLD = 2.0         # seconds of holding still in each pose
CAL_MIN_SAMPLES = 20   # fewer samples than this in a hold = data was missing, retry
CAL_MAX_WOBBLE = 6.0   # deg/s; more gyro wobble than this = "you moved"

# Must match the ranges set in imu_arm.ino (accel +/-4 g, gyro +/-500 deg/s).
ACC_COUNTS_PER_G = 8192.0
GYRO_COUNTS_PER_DPS = 65.5
# =====================================================================

NUM_IMUS = len(IMU_NAMES)
WIN = "imu teleop"


def clamp(x, lo, hi):
    """Force x to stay between lo and hi."""
    return max(lo, min(hi, x))


def wrap(deg):
    """Wrap an angle into -180..180, so 190 becomes -170 (same direction)."""
    return (deg + 180.0) % 360.0 - 180.0


# =====================================================================
# QUATERNIONS
# A quaternion q = [w, x, y, z] stores a 3-D orientation without the
# "gimbal lock" problems of roll/pitch/yaw. Here q describes how the IMU is
# turned relative to the world (world z axis = straight up).
# You only need to know what each helper does, not the algebra inside.
# =====================================================================

def qmul(a, b):
    """Combine two rotations: first b, then a."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([aw * bw - ax * bx - ay * by - az * bz,
                     aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw])


def qconj(q):
    """The opposite rotation."""
    return np.array([q[0], -q[1], -q[2], -q[3]])


def qrotate(q, v):
    """Rotate vector v by q: turns a direction in IMU coordinates into world coordinates."""
    return qmul(qmul(q, np.r_[0.0, v]), qconj(q))[1:]


def qyaw(deg):
    """A pure turn of `deg` degrees about the vertical (world z) axis."""
    h = math.radians(deg) / 2
    return np.array([math.cos(h), 0.0, 0.0, math.sin(h)])


def q_from_gravity(acc):
    """
    An orientation that matches the accelerometer's 'up' direction, with an
    arbitrary heading (the accelerometer can't tell north from east).
    """
    a = acc / np.linalg.norm(acc)
    axis = np.cross(a, [0.0, 0.0, 1.0])      # turn the measured 'up' onto world 'up'
    s = np.linalg.norm(axis)
    if s < 1e-6:                              # already straight up, or upside down
        return np.array([1.0, 0, 0, 0]) if a[2] > 0 else np.array([0.0, 1, 0, 0])
    angle = math.atan2(s, a[2])
    return np.r_[math.cos(angle / 2), axis / s * math.sin(angle / 2)]


class IMU:
    """One IMU: keeps track of its 3-D orientation with a Mahony filter."""

    def __init__(self, name):
        self.name = name
        self.q = None                 # orientation (None until the first sample)
        self.bias = np.zeros(3)       # gyro offset when still (deg/s)
        self.ok = False               # False = no data from this IMU
        self.limb = None              # unit vector along the limb, in IMU coordinates

    def update(self, raw, dt):
        """raw = [ax, ay, az, gx, gy, gz] straight from the Arduino."""
        self.ok = any(raw)                          # the Arduino sends all zeros on a read error
        if not self.ok:
            return
        acc = np.array(raw[0:3], float) / ACC_COUNTS_PER_G            # g
        gyro = np.array(raw[3:6], float) / GYRO_COUNTS_PER_DPS - self.bias   # deg/s
        if self.q is None:                          # first sample: start from gravity
            self.q = q_from_gravity(acc)
            return

        g_total = np.linalg.norm(acc)

        # Keep refining the gyro offset while the IMU is (nearly) still.
        if np.linalg.norm(gyro) < STILL_DPS and abs(g_total - 1.0) < 0.05:
            self.bias += min(1.0, dt / BIAS_TIME) * gyro

        w = np.radians(gyro)
        # Gravity correction - only when the accelerometer reads about 1 g.
        # (If it reads much more or less, you're swinging the arm and the
        #  reading includes your own acceleration, not just gravity.)
        if abs(g_total - 1.0) < 0.3:
            measured_up = acc / g_total
            q = self.q   # where WE THINK 'up' is, in IMU coordinates:
            predicted_up = np.array([2 * (q[1] * q[3] - q[0] * q[2]),
                                     2 * (q[2] * q[3] + q[0] * q[1]),
                                     q[0] ** 2 - q[1] ** 2 - q[2] ** 2 + q[3] ** 2])
            # The cross product is a rotation that would line the two up;
            # add a little of it to the gyro reading.
            w = w + KP * np.cross(measured_up, predicted_up)

        # Rotate the orientation by the (corrected) gyro rate for dt seconds.
        self.q = self.q + 0.5 * qmul(self.q, np.r_[0.0, w]) * dt
        self.q /= np.linalg.norm(self.q)

    def direction(self):
        """World direction of the limb this IMU is strapped to (unit vector)."""
        return qrotate(self.q, self.limb)


# =====================================================================
# CALIBRATION - two poses where we know exactly where your limbs point.
#   Pose 1, arm hanging straight down: each arm IMU's accelerometer then
#     points along the limb, so we learn which direction of the board lies
#     along your arm - however the board happens to be strapped on.
#   Pose 2, arm straight out in front: the limbs point "straight ahead".
#     We give the upper-arm and forearm IMUs that SAME idea of "ahead", and
#     remember the torso's heading so we can measure body turns from it.
#   In both poses you're holding still, so the gyros should read 0: whatever
#   they read instead is their offset (bias), which we subtract from then on.
# =====================================================================

def check_still(data, pose):
    """Return an error message if any IMU is missing or moved, else None."""
    for k in range(NUM_IMUS):
        d = data[:, k, :]
        if not d.any():
            return f"no data from IMU {k} ({IMU_NAMES[k]}) - check its wiring"
        wobble = (d[:, 3:] / GYRO_COUNTS_PER_DPS).std(axis=0).max()
        if wobble > CAL_MAX_WOBBLE:
            return f"{IMU_NAMES[k]} moved during {pose} - press c to try again"
    return None


def calibrate(imus, hang_samples, forward_samples):
    """Raw readings from the two poses -> (ok, message, torso_ref)."""
    hang = np.array(hang_samples, dtype=float)          # shape: (n, NUM_IMUS, 6)
    fwd = np.array(forward_samples, dtype=float)
    for data, pose in ((hang, "pose 1"), (fwd, "pose 2")):
        err = check_still(data, pose)
        if err:
            return False, err, None

    limb, new_q = {}, []
    for k in range(NUM_IMUS):
        new_q.append(q_from_gravity(fwd[:, k, :3].mean(axis=0)))
    for k in (UPPER, FORE):
        up = hang[:, k, :3].mean(axis=0)
        limb[k] = -up / np.linalg.norm(up)              # hanging: "toward the hand" = down
        d = qrotate(new_q[k], limb[k])                  # limb direction in pose 2
        if math.hypot(d[0], d[1]) < 0.7:                # more than ~45 deg from level
            return False, (f"{IMU_NAMES[k]}: arm wasn't down in pose 1 and level in pose 2 "
                           f"- press c to try again"), None

    for k, imu in enumerate(imus):
        both = np.concatenate([hang[:, k, 3:], fwd[:, k, 3:]])
        imu.bias = both.mean(axis=0) / GYRO_COUNTS_PER_DPS
        imu.q = new_q[k]
    for k in (UPPER, FORE):
        imu = imus[k]
        imu.limb = limb[k]
        d = imu.direction()
        heading = math.degrees(math.atan2(d[1], d[0]))
        imu.q = qmul(qyaw(-heading), imu.q)             # now "straight ahead" = world +x
    return True, "calibrated - press 1 to follow", imus[TORSO].q.copy()


# =====================================================================
# YOUR ARM -> ROBOT
# =====================================================================

def body_angles(imus, torso_ref):
    """
    Your arm's angles, in degrees (None = can't be measured right now):
        torso_turn  how far your body has turned since calibration (left = +)
        azimuth     upper arm left/right of straight ahead, relative to your torso (left = +)
        elevation   upper arm up/down: -90 hanging, 0 level, +90 straight up
        elbow       elbow bend: 0 straight, 90 right angle
    """
    out = dict(torso_turn=None, azimuth=None, elevation=None, elbow=None)
    up, fore, torso = imus[UPPER], imus[FORE], imus[TORSO]

    turn = 0.0
    if torso.ok and torso.q is not None and torso_ref is not None:
        # Rotation of the torso since calibration; keep only the part about vertical.
        r = qmul(torso.q, qconj(torso_ref))
        turn = wrap(math.degrees(2 * math.atan2(r[3], r[0])))
        out["torso_turn"] = turn

    if not (up.ok and up.limb is not None):
        return out
    d_up = up.direction()
    d = qrotate(qyaw(-turn), d_up)                   # undo the body turn
    horiz = math.hypot(d[0], d[1])
    out["elevation"] = math.degrees(math.atan2(d[2], horiz))
    az = math.degrees(math.atan2(d[1], d[0]))
    if horiz > math.sin(math.radians(NEAR_VERTICAL_DEG)) and abs(az) <= WAIST_MAX_AZIMUTH:
        out["azimuth"] = az

    if fore.ok and fore.limb is not None:
        # Elbow bend = angle between the upper-arm and forearm directions.
        cos_bend = float(np.clip(np.dot(d_up, fore.direction()), -1.0, 1.0))
        out["elbow"] = math.degrees(math.acos(cos_bend))
    return out


def robot_targets(body):
    """Servo angle for each joint, or None = hold where it is."""
    values = {"waist": body["azimuth"], "shoulder": body["elevation"], "elbow": body["elbow"]}
    targets = []
    for j, name in enumerate(JOINT_NAMES):
        v = values[name]
        if v is None:
            targets.append(None)
            continue
        r = ROBOT[name]
        servo = r["servo_at_ref"] + r["dir"] * r["gain"] * (v - r["human_ref"])
        targets.append(clamp(servo, *LIMITS[j]))
    return targets


def step_toward(current, targets, dt):
    """Move each joint a smoothed, speed-limited step from current toward target."""
    max_step = MAX_SPEED * dt
    # Fraction of the gap to close this sample. Computed from the time step,
    # so the robot responds equally fast at 20 or 100 samples per second.
    fraction = 1.0 - math.exp(-dt / SMOOTHING_TIME)
    out = []
    for c, t in zip(current, targets):
        if t is None:
            out.append(c)
            continue
        step = fraction * (t - c)                   # low-pass: go part of the way
        out.append(c + clamp(step, -max_step, max_step))
    return out


class Link:
    """
    The USB serial connection to the Arduino.
    Receives "I,<ms>,<18 numbers>" lines (IMU data) and "P,<3 angles>" lines
    (the pose the servos hold after the Arduino starts or restarts).
    Sends "waist,shoulder,elbow" lines.
    """

    def __init__(self, port, baud):
        import serial   # pyserial
        # timeout=0: reads never wait, so the program never freezes on serial.
        self.ser = serial.Serial(port, baud, timeout=0)
        time.sleep(2.0)            # opening the port resets the Arduino; let it boot
        self.buf = b""
        # After power-up the Arduino holds the home pose; its "P" line corrects this.
        self.last_sent = [int(h) for h in HOME]

    def read_samples(self):
        """
        Return everything received since the last call, in order:
            (t_ms, [6 numbers per IMU])   an IMU sample
            (None, [w, s, e])             the Arduino (re)started, holding these angles
        """
        self.buf += self.ser.read(self.ser.in_waiting or 1)
        *lines, self.buf = self.buf.split(b"\n")   # last piece may be half a line
        if len(self.buf) > 1000:                    # garbage with no newline: drop it
            self.buf = b""
        samples = []
        for raw in lines:
            line = raw.decode(errors="ignore").strip()
            if line.startswith("#"):                # status message from the Arduino
                print("Arduino:", line[1:].strip())
            elif line.startswith("P,"):             # Arduino (re)started: its servo pose
                try:
                    pose = [int(p) for p in line.split(",")[1:]]
                except ValueError:
                    continue
                if len(pose) == len(HOME):
                    samples.append((None, pose))
            elif line.startswith("I,"):
                parts = line.split(",")
                if len(parts) != 2 + 6 * NUM_IMUS:  # incomplete or corrupted line
                    continue
                try:
                    nums = [int(p) for p in parts[1:]]
                except ValueError:
                    continue
                per_imu = [nums[1 + 6 * k: 7 + 6 * k] for k in range(NUM_IMUS)]
                samples.append((nums[0], per_imu))
        return samples

    def send(self, angles):
        """Send whole-degree angles, but only joints that changed by >= DEADBAND."""
        if self.last_sent is None:
            new = [int(round(a)) for a in angles]
        else:
            new = [int(round(a)) if abs(a - last) >= DEADBAND else last
                   for a, last in zip(angles, self.last_sent)]
        if new != self.last_sent:
            self.ser.write((",".join(map(str, new)) + "\n").encode())
            self.last_sent = new

    def close(self):
        self.ser.close()


def draw_status(mode_name, calibrated, cal_text, imus, body, cmd, message, stale):
    """Build the status window: IMU health, your arm angles, one bar per robot joint."""
    img = np.zeros((385, 560, 3), np.uint8)
    white, yellow, red, green, grey = (255, 255, 255), (0, 255, 255), (0, 0, 255), (0, 255, 0), (90, 90, 90)
    font = cv2.FONT_HERSHEY_SIMPLEX

    def text(s, x, y, color=white, size=0.5):
        cv2.putText(img, s, (x, y), font, size, color, 1, cv2.LINE_AA)

    text(f"mode: {mode_name}", 10, 25, yellow, 0.6)
    if cal_text:                                       # (pose instruction, countdown)
        text(cal_text[0], 10, 52, yellow, 0.55)
        text(cal_text[1], 10, 76, yellow, 0.55)
    elif not calibrated:
        text("not calibrated - press c", 10, 52, red, 0.55)

    x = 10
    for imu in imus:                                   # IMU health row
        text(imu.name + (" ok" if imu.ok else " NO DATA"), x, 105, green if imu.ok else red, 0.45)
        x += 150

    def fmt(v):
        return "--" if v is None else f"{int(round(v))}"

    text("your arm (deg)", 10, 135, grey, 0.45)
    text(f"left/right {fmt(body['azimuth'])}    up/down {fmt(body['elevation'])}    "
         f"elbow {fmt(body['elbow'])}    body turn {fmt(body['torso_turn'])}", 10, 157)

    text("robot joints (deg)", 10, 193, grey, 0.45)
    for j, name in enumerate(JOINT_NAMES):
        y = 220 + 30 * j
        lo, hi = LIMITS[j]
        x0, x1 = 120, 500                                       # bar spans 0..180 deg
        px = lambda d: int(x0 + (x1 - x0) * d / 180.0)
        cv2.rectangle(img, (x0, y - 10), (x1, y + 4), grey, 1)
        cv2.rectangle(img, (px(lo), y - 10), (px(hi), y + 4), (60, 60, 60), -1)  # allowed range
        cv2.line(img, (px(cmd[j]), y - 14), (px(cmd[j]), y + 8), green, 3)
        text(f"{name:<9}{cmd[j]:4.0f}", 10, y)

    if stale:
        text("no data from Arduino - check USB / port", 10, 360, red)
    elif message:
        text(message, 10, 360, yellow, 0.45)
    cv2.imshow(WIN, img)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="Arduino serial port, e.g. COM3 or /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--dry-run", action="store_true", help="read the IMUs but never move the robot")
    ap.add_argument("--list-ports", action="store_true", help="list serial ports and exit")
    args = ap.parse_args()

    if args.list_ports:
        from serial.tools import list_ports
        for p in list_ports.comports():
            print(f"{p.device:<25} {p.description}")
        return
    if not args.port:
        raise SystemExit("Give --port (run with --list-ports to see the choices).")

    link = Link(args.port, args.baud)
    imus = [IMU(n) for n in IMU_NAMES]
    torso_ref = None

    # cmd = where we have told the robot to be. It only ever moves in small,
    # speed-limited steps, so switching modes can never make the arm jump.
    cmd = [float(h) for h in HOME]
    body = body_angles(imus, torso_ref)

    FROZEN, FOLLOW, HOMING = "FROZEN", "FOLLOW", "HOMING"
    mode = FROZEN                 # start frozen, like the blob tracker
    if args.dry_run:
        print("Dry run: the robot will not move.")
    calibrated = False
    cal_step = None               # 0 or 1 = which calibration pose, None = not calibrating
    cal_time = 0.0                # seconds since this pose's countdown started
    cal_data = ([], [])           # raw samples from pose 1 and pose 2
    message = "press c to calibrate"
    t_prev_ms = None
    normal_dt = 0.02              # most recent normal time step between samples
    last_data = time.time()
    arduino_starts = 0            # how many "P" (start-up) lines we've seen

    cv2.namedWindow(WIN)
    try:
        while True:
            # ---- 1-4. Process every IMU sample that has arrived ----
            for t_ms, raw in link.read_samples():
                gap = time.time() - last_data
                last_data = time.time()
                if gap > 0.25 and calibrated:
                    # Any arm turning during the gap was missed. Up/down and the
                    # elbow correct themselves from gravity; left/right can't.
                    message = f"data gap of {gap:.1f} s - if left/right is now off, press c"
                    print(message)
                if t_ms is None:
                    # The Arduino just started (or restarted after a freeze) and
                    # reports the angles its servos are holding. Continue from
                    # there, so the arm never jumps.
                    cmd = [float(a) for a in raw]
                    link.last_sent = list(raw)
                    t_prev_ms = None                    # its clock restarted from 0
                    arduino_starts += 1
                    if arduino_starts > 1:
                        message = (f"Arduino restarted at {time.strftime('%H:%M:%S')} - "
                                   f"if left/right is now off, press c")
                        print(message)
                    continue
                # Time step from the Arduino's own clock (more exact than the PC's),
                # so everything below works at whatever rate the Arduino sends.
                dt = None if t_prev_ms is None else (t_ms - t_prev_ms) / 1000.0
                if dt is not None and 0.0 < dt < 0.5:
                    normal_dt = dt
                else:                                   # first sample, a gap, or a reset
                    dt = normal_dt
                t_prev_ms = t_ms

                if cal_step is not None:                # calibrating
                    cal_time += dt
                    if cal_time > CAL_COUNTDOWN:        # countdown over: collect
                        cal_data[cal_step].append(raw)
                    if cal_time >= CAL_COUNTDOWN + CAL_HOLD:
                        if len(cal_data[cal_step]) < CAL_MIN_SAMPLES:
                            message = "too little data during calibration - press c to try again"
                            print(message)
                            cal_step = None
                        elif cal_step == 0:             # pose 1 done -> pose 2
                            cal_step, cal_time = 1, 0.0
                        else:
                            ok, message, ref = calibrate(imus, *cal_data)
                            if ok:
                                calibrated, torso_ref = True, ref
                            print(message)
                            cal_step = None
                    continue

                for imu, r in zip(imus, raw):
                    imu.update(r, dt)
                if calibrated:
                    body = body_angles(imus, torso_ref)

                # ---- 5. Decide where the robot should go, then step toward it ----
                if mode == FOLLOW:
                    cmd = step_toward(cmd, robot_targets(body), dt)
                elif mode == HOMING:
                    cmd = step_toward(cmd, HOME, dt)
                    if all(abs(c - h) < 0.5 for c, h in zip(cmd, HOME)):
                        mode = FROZEN
                        message = "home"

            # ---- Send the command (Link.send skips it if nothing changed) ----
            if not args.dry_run:
                link.send(cmd)

            # ---- Status window ----
            cal_text = None
            if cal_step is not None:
                if cal_time <= CAL_COUNTDOWN:
                    secs = math.ceil(CAL_COUNTDOWN - cal_time)
                    cal_text = (CAL_POSES[cal_step], f"get into position ... {secs}")
                else:
                    cal_text = (CAL_POSES[cal_step], "HOLD STILL")
            draw_status(mode + (" (dry run)" if args.dry_run else ""), calibrated, cal_text,
                        imus, body, cmd, message, time.time() - last_data > 0.5)

            # ---- Keyboard ----
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            elif key == ord("c"):
                mode = FROZEN                           # never move while calibrating
                cal_step, cal_time, cal_data, message = 0, 0.0, ([], []), ""
            elif key == ord("1"):
                if calibrated:
                    mode = FOLLOW
                    message = "following - press 0 to freeze"
                else:
                    message = "calibrate first (press c)"
            elif key == ord("0"):
                mode = FROZEN
                message = "frozen"
            elif key == ord("h"):
                mode = HOMING
                message = "going home"
    finally:
        # Runs even after a crash or Ctrl+C: free the window and the serial port.
        cv2.destroyAllWindows()
        link.close()


if __name__ == "__main__":
    main()