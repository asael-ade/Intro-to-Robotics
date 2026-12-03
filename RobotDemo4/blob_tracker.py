"""
Demo 4 - eye-in-hand blob tracker (Python version of the MATLAB workflow).

WHAT THIS PROGRAM DOES
    The camera rides on the robot arm ("eye-in-hand"). Every frame we:
      1. grab an image from the webcam,
      2. keep only the pixels that match a chosen color (thresholding),
      3. find the biggest connected patch of those pixels (the "blob")
         and compute its centroid,
      4. measure how far that centroid is from the center of the image,
      5. turn the waist (left/right) and one tilt joint (up/down) a little
         in the direction that shrinks that distance,
      6. send the new joint angles to the Arduino over USB serial.
    Repeating this many times per second makes the arm "chase" the object
    until it is centered in the camera view.

Install:   pip install opencv-python numpy pyserial
           pip install pygrabber        (Windows only: lets you pick the camera by name)
Run:       python blob_tracker.py --port COM3                   (Windows)
           python blob_tracker.py --port /dev/cu.usbmodem1101   (Mac)
           python blob_tracker.py --port /dev/ttyACM0           (Linux)
           python blob_tracker.py --no-robot                    (vision only, for tuning)
           python blob_tracker.py --list-cams                   (show every camera, then exit)

Choosing the camera:
    By default the program looks for a camera whose name contains "USB Camera"
    (the same name MATLAB's webcam('USB Camera') uses). You can also pass a
    different name or a number:  --cam "USB Camera"   or   --cam 1
    Name lookup works on Windows (with pygrabber) and Linux. On a Mac, use
    --list-cams to see which number is the USB camera, then pass --cam <number>.

Keys (click a video window first so it receives keypresses):
    0 = robot frozen    1 = waist only (one-axis demo)    2 = waist + tilt (two-axis demo)
    h = go home         q = quit
"""

import argparse   # reads command-line options like --port and --cam
import sys        # tells us which operating system we're on (camera lookup differs)
import time       # for the Arduino reset delay and the frames-per-second readout
from pathlib import Path   # reads camera names from Linux system files

import cv2          # OpenCV: camera access, color conversion, blob finding, drawing, windows
import numpy as np  # arrays; OpenCV images are NumPy arrays

# =====================================================================
# SETTINGS YOU WILL LIKELY CHANGE
# =====================================================================

# Starting ("home") angle of each servo in degrees. These must match
# WAIST_HOME / TILT_HOME in arm_servo.ino so Python and the Arduino agree
# on where the arm starts.
WAIST_HOME, TILT_HOME = 90, 90

# Software limits so we never command a servo into its mechanical end stop
# (which can strip gears or yank the camera cable).
WAIST_LIMITS = (10, 170)
TILT_LIMITS = (30, 150)

# Direction signs. Depending on how your servos are mounted, increasing the
# angle might move the camera left or right (up or down). If the arm moves
# AWAY from the object instead of toward it, flip the sign here.
WAIST_DIR = -1
TILT_DIR = 1

# Largest change (degrees) we allow per frame for each joint. Limits speed so
# the arm doesn't whip around and blur the camera image.
MAX_STEP = 3.0

# Blobs smaller than this many pixels are treated as noise, not the object.
MIN_AREA = 150

# Requested camera resolution. Smaller images process faster, which means
# less delay between "seeing" and "moving" and therefore steadier tracking.
FRAME_W, FRAME_H = 320, 240

# Starting values for the on-screen sliders.
#   H = hue (the color itself), S = saturation (how vivid), V = value (how bright).
#   OpenCV hue runs 0-179 (MATLAB uses 0-1; multiply MATLAB's number by 180).
#   Red sits at both ends of the hue circle, so "H lo" > "H hi" means
#   "wrap around 0" - the same trick as the OR in Dr. Becker's MATLAB code.
#   "Kp x1000" is the controller gain times 1000 (sliders only hold integers).
#   "Deadband px" is how close to center (in pixels) counts as "centered".
DEFAULTS = {"H lo": 170, "H hi": 8, "S lo": 100, "S hi": 255, "V lo": 60, "V hi": 255,
            "Kp x1000": 20, "Deadband px": 12}
# =====================================================================

CTRL_WIN = "controls"   # name of the window that holds the sliders

# A small round "brush" used to clean up the mask (see the morphology step in main).
# For different object shapes consider using cv2.MORPH_RECT or cv2.MORPH_CROSS instead of cv2.MORPH_ELLIPSE.
KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))


def clamp(x, lo, hi):
    """Force x to stay between lo and hi."""
    return max(lo, min(hi, x))


# =====================================================================
# CAMERA SELECTION
# OpenCV opens cameras by NUMBER (0, 1, 2...), not by name like MATLAB.
# A laptop's built-in webcam is usually 0, so a plugged-in USB camera is
# often 1, but the order isn't guaranteed. These helpers look up each
# camera's name so we can find "USB Camera" and open the right number.
# =====================================================================

# On Windows, the DirectShow backend opens cameras quickly and uses the same
# numbering as the name list from pygrabber, so the names line up with the numbers.
BACKEND = cv2.CAP_DSHOW if sys.platform == "win32" else cv2.CAP_ANY


def camera_names():
    """
    Return {camera number: camera name}, or None if names aren't available
    on this computer.
    """
    if sys.platform == "win32":
        try:
            # pygrabber asks Windows for the video devices, in DirectShow order.
            from pygrabber.dshow_graph import FilterGraph
            return dict(enumerate(FilterGraph().get_input_devices()))
        except ImportError:
            return None   # pygrabber not installed
    if sys.platform.startswith("linux"):
        # Linux: camera N is /dev/videoN, and its name is stored in this file.
        names = {}
        for f in Path("/sys/class/video4linux").glob("video*/name"):
            names[int(f.parent.name[5:])] = f.read_text().strip()
        return names
    return None   # macOS has no simple built-in way to get names


def open_camera(cam):
    """
    Open the camera given as a number ("1") or as part of its name ("USB Camera").
    Returns (VideoCapture, number) or exits with a helpful message.
    """
    if cam.isdigit():                       # a number was given: use it directly
        index = int(cam)
    else:                                   # a name was given: look it up
        names = camera_names()
        if names is None:
            hint = "pip install pygrabber" if sys.platform == "win32" else "use --list-cams"
            raise SystemExit(f"Can't look up cameras by name here ({hint}), "
                             f"or pass a number, e.g. --cam 1")
        # Case-insensitive "contains" match, so "usb" also finds "USB Camera".
        matches = [i for i, n in sorted(names.items()) if cam.lower() in n.lower()]
        if not matches:
            found = ", ".join(f"{i}: {n}" for i, n in sorted(names.items())) or "none"
            raise SystemExit(f"No camera named {cam!r}. Cameras found -> {found}")
        index = matches[0]
        print(f"Using camera {index}: {names[index]}")

    cap = cv2.VideoCapture(index, BACKEND)
    if not cap.isOpened():
        raise SystemExit(f"Could not open camera {index}. Is another program "
                         f"(MATLAB, Zoom, the Camera app) using it? Try --list-cams.")
    return cap, index


def list_cameras(max_index=6):
    """
    Try camera numbers 0..max_index-1, print what each one is, and show a
    preview so you can SEE which number is the USB camera. Press any key in
    the preview window to move to the next camera.
    """
    names = camera_names() or {}
    found = False
    for i in range(max_index):
        cap = cv2.VideoCapture(i, BACKEND)
        ok, frame = cap.read() if cap.isOpened() else (False, None)
        if ok:
            found = True
            label = names.get(i, "(name unavailable)")
            print(f"camera {i}: {label}  {frame.shape[1]}x{frame.shape[0]}")
            title = f"camera {i}: {label} - press any key"
            cv2.imshow(title, frame)
            cv2.waitKey(0)                  # wait for a keypress
            cv2.destroyWindow(title)
        cap.release()
    if not found:
        print("No cameras found. Check the USB cable and close other camera apps.")


def build_mask(hsv, h_lo, h_hi, s_lo, s_hi, v_lo, v_hi):
    """
    Return a black-and-white mask: white (255) where a pixel's H, S and V all
    fall inside the chosen ranges, black (0) everywhere else.
    This is the Python equivalent of the colorThresholder code in the handout.
    """
    if h_lo <= h_hi:
        # Normal case (e.g. green or blue): one continuous hue range.
        # cv2.inRange checks all three channels at once.
        return cv2.inRange(hsv, np.array([h_lo, s_lo, v_lo]), np.array([h_hi, s_hi, v_hi]))

    # Wrap-around case (red): accept hues from h_lo up to 179 OR from 0 up to h_hi.
    upper = cv2.inRange(hsv, np.array([h_lo, s_lo, v_lo]), np.array([179, s_hi, v_hi]))
    lower = cv2.inRange(hsv, np.array([0, s_lo, v_lo]), np.array([h_hi, s_hi, v_hi]))
    return cv2.bitwise_or(upper, lower)   # a pixel passes if it is in either range


def largest_blob(mask, min_area):
    """
    Find the biggest connected white region in the mask.
    Returns (cx, cy, area) - its centroid in pixels and its size - or None
    if nothing big enough was found.
    Python equivalent of bwconncomp + regionprops + max(areas) in MATLAB.
    """
    # Label every connected group of white pixels. For each label we get:
    #   n         - number of labels (including the background)
    #   stats     - one row per label; the CC_STAT_AREA column is its pixel count
    #   centroids - one (x, y) row per label
    # connectivity=8 means diagonal neighbors count as connected.
    n, _, stats, centroids = cv2.connectedComponentsWithStats(mask, connectivity=8)

    if n <= 1:   # label 0 is always the background, so n == 1 means no blobs
        return None

    # Skip row 0 (background), find the row with the largest area,
    # then add 1 back to get the real label number.
    i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    area = int(stats[i, cv2.CC_STAT_AREA])

    if area < min_area:   # biggest blob is still tiny -> probably noise
        return None

    cx, cy = centroids[i]
    return float(cx), float(cy), area


class Arm:
    """
    Talks to the Arduino. Sends text lines like "93,87\\n" meaning
    "waist to 93 degrees, tilt to 87 degrees". arm_servo.ino reads these.
    """

    def __init__(self, port, baud=115200):
        import serial   # pyserial; imported here so --no-robot works without it installed
        # Open the USB serial port. baud must match Serial.begin() in the sketch.
        # timeout=0 means writes/reads never wait, so the video loop never stalls.
        self.ser = serial.Serial(port, baud, timeout=0)
        # Opening the port resets most Arduinos; give the board time to boot
        # before we send anything, or the first commands get lost.
        time.sleep(2.0)
        self.last = None   # last command sent, so we can skip repeats

    def send(self, waist, tilt):
        # Servos take whole degrees, so round before sending.
        cmd = (int(round(waist)), int(round(tilt)))
        # Only transmit when the angles actually changed. This keeps the serial
        # line from filling up with identical commands 30 times a second.
        if cmd != self.last:
            self.ser.write(f"{cmd[0]},{cmd[1]}\n".encode())   # text -> bytes
            self.last = cmd

    def close(self):
        self.ser.close()


def make_controls():
    """Create the 'controls' window with one slider per tunable setting."""
    cv2.namedWindow(CTRL_WIN)
    # Maximum value each slider can reach.
    maxima = {"H lo": 179, "H hi": 179, "S lo": 255, "S hi": 255, "V lo": 255, "V hi": 255,
              "Kp x1000": 100, "Deadband px": 80}
    for name, val in DEFAULTS.items():
        # The last argument is a callback OpenCV runs when the slider moves.
        # We don't need it (we read the sliders every frame), so it does nothing.
        cv2.createTrackbar(name, CTRL_WIN, val, maxima[name], lambda _v: None)


def get(name):
    """Read the current position of a slider."""
    return cv2.getTrackbarPos(name, CTRL_WIN)


def main():
    # ---------------- command-line options ----------------
    ap = argparse.ArgumentParser()
    ap.add_argument("--cam", default="USB Camera",
                    help='camera name (part of it is fine) or number, e.g. "USB Camera" or 1')
    ap.add_argument("--list-cams", action="store_true", help="show every camera and exit")
    ap.add_argument("--port", default=None, help="Arduino serial port")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--no-robot", action="store_true", help="vision only")
    args = ap.parse_args()

    if args.list_cams:
        list_cameras()
        return

    # ---------------- open the camera ----------------
    # Equivalent of cam = webcam('USB Camera') in MATLAB.
    cap, cam_index = open_camera(args.cam)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_H)
    # Keep at most one old frame queued, so we always process a fresh image
    # instead of one from a fraction of a second ago.
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    # ---------------- connect to the Arduino (unless vision-only) ----------------
    arm = None
    if not args.no_robot:
        if not args.port:
            raise SystemExit("Give --port (or use --no-robot).")
        arm = Arm(args.port, args.baud)
        arm.send(WAIST_HOME, TILT_HOME)   # start from a known pose

    make_controls()

    # Our running estimate of where each joint is. These are floats so that
    # small fractional steps (e.g. 0.4 degrees) add up over several frames
    # instead of being rounded away every time.
    waist, tilt = float(WAIST_HOME), float(TILT_HOME)

    # 0 = frozen, 1 = waist only, 2 = waist + tilt. Start frozen so the arm
    # doesn't lurch before you've tuned the color thresholds.
    mode = 0
    mode_names = {0: "FROZEN", 1: "WAIST ONLY", 2: "WAIST + TILT"}
    t_prev = time.time()

    try:
        # ================= MAIN LOOP: runs once per camera frame =================
        while True:
            # ---- 1. Grab an image (MATLAB: RGB = snapshot(cam)) ----
            ok, frame = cap.read()
            if not ok:
                print("Camera read failed")
                break
            h, w = frame.shape[:2]   # image height and width in pixels

            # ---- 2. Threshold by color ----
            # Convert to HSV (MATLAB: rgb2hsv). OpenCV stores color as BGR, not RGB.
            # HSV is used because "hue" stays roughly the same when lighting
            # changes, which makes a color much easier to pick out than in RGB.
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            mask = build_mask(hsv, get("H lo"), get("H hi"), get("S lo"), get("S hi"),
                              get("V lo"), get("V hi"))

            # "Opening" = erode then dilate. Erosion deletes isolated specks of
            # noise; diation grows the surviving (real) blobs back to size.
            mask = cv2.morphologyEx(mask,l cv2.MORPH_OPEN, KERNEL)

            # ---- 3. Find the largest blob and its centroid ----
            blob = largest_blob(mask, MIN_AREA)

            # Read controller settings from the sliders (they can change live).
            kp = get("Kp x1000") / 1000.0      # degrees of motion per pixel of error
            deadband = get("Deadband px")

            # ---- Display: the thresholded image (this is what the 30-pt item wants) ----
            # Convert the 1-channel mask to 3 channels so we can draw colored markers on it.
            vis = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
            # Green cross = image center = where we want the object to end up.
            for img in (vis, frame):
                cv2.drawMarker(img, (w // 2, h // 2), (0, 255, 0), cv2.MARKER_CROSS, 20, 1)

            if blob:
                cx, cy, area = blob
                # Magenta star on the centroid (same idea as the 'm*' plot in MATLAB).
                for img in (vis, frame):
                    cv2.drawMarker(img, (int(cx), int(cy)), (255, 0, 255), cv2.MARKER_STAR, 30, 2)

                # ---- 4. Error = how far the blob is from the image center ----
                # ex > 0: blob is right of center.  ey > 0: blob is below center
                # (image y-coordinates increase downward).
                ex, ey = cx - w / 2, cy - h / 2

                # ---- 5. Proportional control ----
                # Move each joint by an amount proportional to its error:
                #   step = Kp * error   (big error -> big step, small error -> small step)
                # - Deadband: if the blob is already close to center, don't move.
                #   Without this the arm jitters back and forth around the target.
                # - clamp(..., +/-MAX_STEP): cap the step so the arm stays smooth.
                # - WAIST_DIR / TILT_DIR: make sure we move TOWARD the object.
                # The waist fixes horizontal error (ex); the tilt joint fixes
                # vertical error (ey). Tilt is only used in mode 2.
                if mode >= 1 and abs(ex) > deadband:
                    waist += WAIST_DIR * clamp(kp * ex, -MAX_STEP, MAX_STEP)
                if mode >= 2 and abs(ey) > deadband:
                    tilt += TILT_DIR * clamp(kp * ey, -MAX_STEP, MAX_STEP)

                # Never go past the safe joint limits.
                waist = clamp(waist, *WAIST_LIMITS)
                tilt = clamp(tilt, *TILT_LIMITS)
            # If no blob is seen, the angles don't change, so the arm just holds still.

            # ---- 6. Send angles to the Arduino ----
            if arm and mode > 0:
                arm.send(waist, tilt)

            # ---- On-screen status text: mode, joint angles, frame rate ----
            t_now = time.time()
            fps = 1.0 / max(t_now - t_prev, 1e-6)   # 1e-6 avoids dividing by zero
            t_prev = t_now
            status = f"{mode_names[mode]}  waist {waist:.0f}  tilt {tilt:.0f}  {fps:.0f} fps"
            cv2.putText(vis, status, (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)

            # Show both windows: the normal camera view and the thresholded view.
            cv2.imshow("camera", frame)
            cv2.imshow("thresholded", vis)

            # ---- Keyboard ----
            # waitKey(1) also gives OpenCV time to redraw the windows; without it
            # nothing appears. "& 0xFF" keeps just the key code.
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            elif key in (ord("0"), ord("1"), ord("2")):
                mode = key - ord("0")          # turns the character '1' into the number 1
            elif key == ord("h"):
                waist, tilt = float(WAIST_HOME), float(TILT_HOME)
                if arm:
                    arm.send(waist, tilt)
    finally:
        # Runs even if the program crashes or you press Ctrl+C:
        # release the camera, close the windows, and free the serial port
        # so the Arduino IDE (or the next run) can use it.
        cap.release()
        cv2.destroyAllWindows()
        if arm:
            arm.close()


# Only run main() when this file is executed directly (not when imported).
if __name__ == "__main__":
    main()