"""
Vision check for Project 5 (The Musical Orientation).

Follows the project description: the camera detects the specific ArUco
marker ID on the cube and verifies its 3D pose - rotation AND position
(distance / scale) - against a saved target. One marker gives all three
angles (yaw, pitch, roll) at once.

--ids lists the marker IDs on the cube's faces (default: all six). A camera
sees at most three faces at once, so when the target is saved (T) it records
whichever of those markers are visible at that moment; the check then needs
exactly those markers visible and in pose.

The result is sent to the Pico over USB serial ~20 times per second:
    "V1\n"  -> marker(s) visible, correct ID, rotation AND position in tolerance
    "V0\n"  -> otherwise
The Pico starts the key sequence once it has received "V1" for 2 seconds.

Default: marker 446, target yaw 40 / pitch 100 / roll 100 (+/- 15 degrees per axis; 90 =
marker facing the camera upright). Use --flip y|p|r if an axis moves the wrong way, and
--target-ypr none to go back to the saved-pose (T key) check.

Usage:
    python vision/aruco_check.py --port COM3 --size 4                      (marker 446)
    python vision/aruco_check.py --port COM3 --ids 133,176,125 --size 4    (only these IDs)

Keys in the camera window:
    T  save the cube's current pose as the TARGET
    C  clear the saved target
    Q  quit
"""

import argparse
import json
import math
import os
import time

import cv2
import numpy as np

try:
    import serial
except ImportError:
    serial = None

HERE = os.path.dirname(os.path.abspath(__file__))
TARGET_FILE = os.path.join(HERE, "target_pose.json")
NEUTRAL_FILE = os.path.join(HERE, "neutral_pose.json")   # zero pose for yaw/pitch/roll (Z key)

# The marker generator used for this project (IDs up to 1023, 5x5 bits)
# matches OpenCV's original ArUco dictionary.
DICTIONARY = cv2.aruco.DICT_ARUCO_ORIGINAL


def parse_args():
    p = argparse.ArgumentParser(description="ArUco pose check for the Pico")
    p.add_argument("--port", default="COM3", help="Pico serial port (default COM3); 'none' = camera only")
    p.add_argument("--ids", default="446",
                   help="comma-separated marker IDs on the cube's faces (default 446)")
    p.add_argument("--size", type=float, default=4.0,
                   help="printed marker width in cm, black square only (default 4)")
    p.add_argument("--tol", type=float, default=10.0, help="allowed rotation error in degrees (default 10)")
    p.add_argument("--pos-tol", type=float, default=2.0,
                   help="allowed position/distance error in cm (default 2)")
    p.add_argument("--cam", type=int, default=0, help="camera index (default 0 = built-in webcam)")
    p.add_argument("--target-ypr", default="40,100,100",
                   help="target yaw,pitch,roll in servo-style degrees (90 = marker facing the camera, "
                        "upright); default 40,100,100. 'none' = compare with the saved pose (T key) instead")
    p.add_argument("--ypr-tol", type=float, default=15.0,
                   help="allowed error per axis around the yaw/pitch/roll target, degrees (default 15)")
    p.add_argument("--flip", default="",
                   help="letters of axes whose sign to invert if they move the wrong way: y, p and/or r (e.g. --flip yr)")
    return p.parse_args()


def camera_matrix(w, h):
    # Approximate intrinsics for a typical laptop webcam (~75 deg horizontal FOV).
    # Good enough because we compare against a target recorded with the same camera.
    f = 0.65 * w
    return np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]], dtype=np.float64)


def rotation_difference_deg(Ra, Rb):
    """Smallest rotation angle between two orientations, in degrees."""
    Rd = Ra.T @ Rb
    c = (np.trace(Rd) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


SMOOTH_ALPHA = 0.35   # weight of the newest reading (lower = steadier, slower)
OK_GRACE_S = 0.3      # keep sending V1 this long after the pose leaves the range / marker drops out

# Marker facing the camera head-on and upright (marker x = camera x, marker y up = camera -y).
R0 = np.diag([1.0, -1.0, -1.0])


def ypr_from_R(R, flips="", R_ref=None):
    """
    Yaw / pitch / roll of a marker in servo-style degrees: 90 / 90 / 90 = the marker faces the
    camera head-on and upright. Yaw turns about the camera's vertical axis, pitch about its
    horizontal axis, roll about its viewing axis. Returns (yaw, pitch, roll).
    """
    Rr = R @ (R0 if R_ref is None else R_ref).T
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, -Rr[1, 2]))))
    yaw = math.degrees(math.atan2(Rr[0, 2], Rr[2, 2]))
    roll = math.degrees(math.atan2(Rr[1, 0], Rr[1, 1]))
    if "y" in flips:
        yaw = -yaw
    if "p" in flips:
        pitch = -pitch
    if "r" in flips:
        roll = -roll
    return yaw + 90.0, pitch + 90.0, roll + 90.0


def ypr_to_R(yaw, pitch, roll, flips="", R_ref=None):
    """Inverse of ypr_from_R (used to pick the right solution of the marker's flip ambiguity)."""
    y, p, r = math.radians(yaw - 90.0), math.radians(pitch - 90.0), math.radians(roll - 90.0)
    if "y" in flips:
        y = -y
    if "p" in flips:
        p = -p
    if "r" in flips:
        r = -r
    ry = np.array([[math.cos(y), 0, math.sin(y)], [0, 1, 0], [-math.sin(y), 0, math.cos(y)]])
    rx = np.array([[1, 0, 0], [0, math.cos(p), -math.sin(p)], [0, math.sin(p), math.cos(p)]])
    rz = np.array([[math.cos(r), -math.sin(r), 0], [math.sin(r), math.cos(r), 0], [0, 0, 1]])
    return ry @ rx @ rz @ (R0 if R_ref is None else R_ref)


def angle_diff(a, b):
    """a - b wrapped to -180..180 degrees."""
    return (a - b + 180.0) % 360.0 - 180.0


def marker_pose(obj_pts, img_pts, K, dist, target_R=None):
    """
    Pose of one square marker. A flat marker seen nearly head-on has two
    mathematically valid poses (the 'flip' ambiguity). IPPE returns both;
    when a target exists and both fit the image about equally well, take the
    one closer to the target, otherwise the best-fitting one.
    Returns (R, rvec, tvec) or None.
    """
    n, rvecs, tvecs, errs = cv2.solvePnPGeneric(obj_pts, img_pts, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if n == 0:
        return None
    errs = np.asarray(errs).flatten()
    best = int(np.argmin(errs))
    choice = best
    if target_R is not None and n > 1:
        for i in range(n):
            if errs[i] <= errs[best] * 1.5 + 0.5:
                Ri, _ = cv2.Rodrigues(rvecs[i])
                Rc, _ = cv2.Rodrigues(rvecs[choice])
                if rotation_difference_deg(target_R, Ri) < rotation_difference_deg(target_R, Rc):
                    choice = i
    R, _ = cv2.Rodrigues(rvecs[choice])
    return R, rvecs[choice], tvecs[choice].reshape(3)


def load_target(ids):
    """Returns {marker_id: (R, t)} or None if missing / empty / saved for IDs not in `ids` / old format."""
    try:
        with open(TARGET_FILE) as f:
            data = json.load(f)["markers"]
        target = {int(k): (np.array(v["R"], dtype=np.float64), np.array(v["t"], dtype=np.float64))
                  for k, v in data.items()}
        return target if target and set(target) <= set(ids) else None
    except (OSError, ValueError, KeyError, TypeError):
        return None


def load_neutral():
    """The marker orientation saved as the 90/90/90 zero pose (Z key), or None = facing the camera."""
    try:
        with open(NEUTRAL_FILE) as f:
            return np.array(json.load(f)["R"], dtype=np.float64)
    except (OSError, ValueError, KeyError, TypeError):
        return None


def save_neutral(R):
    with open(NEUTRAL_FILE, "w") as f:
        json.dump({"R": R.tolist()}, f, indent=2)


def save_target(target):
    with open(TARGET_FILE, "w") as f:
        json.dump({"markers": {str(k): {"R": R.tolist(), "t": t.tolist()} for k, (R, t) in target.items()}},
                  f, indent=2)


def open_serial(port):
    if port.lower() == "none":
        return None
    if serial is None:
        print("pyserial not installed - running camera only (pip install pyserial)")
        return None
    try:
        s = serial.Serial(port, 115200, timeout=0, write_timeout=0.05)
        s.dtr = True
        print(f"Connected to Pico on {port}")
        return s
    except serial.SerialException as e:
        print(f"Could not open {port}: {e}")
        print("Close the VS Code serial monitor / other programs using the port, or use --port none")
        return None


def main():
    args = parse_args()
    ids_wanted = [int(x) for x in args.ids.split(",") if x.strip()]
    if not ids_wanted or len(set(ids_wanted)) != len(ids_wanted):
        raise SystemExit("--ids needs one or more distinct marker IDs, e.g. 557,176,125,948,133,75")

    cap = cv2.VideoCapture(args.cam, cv2.CAP_DSHOW)
    if not cap.isOpened():
        cap = cv2.VideoCapture(args.cam)
    if not cap.isOpened():
        raise SystemExit(f"Could not open camera {args.cam}")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)

    detector = cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(DICTIONARY), cv2.aruco.DetectorParameters()
    )

    half = args.size / 2.0
    obj_pts = np.array(  # marker corners in cm, order: TL, TR, BR, BL
        [[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]], dtype=np.float64
    )
    dist = np.zeros(5)

    ser = open_serial(args.port)
    ypr_target = None
    if args.target_ypr.strip().lower() != "none":
        ypr_target = tuple(float(v) for v in args.target_ypr.split(","))
        if len(ypr_target) != 3:
            raise SystemExit("--target-ypr needs three numbers: yaw,pitch,roll (e.g. 40,100,100)")
    ypr_mode = ypr_target is not None
    neutral = load_neutral() if ypr_mode else None
    ypr_R = ypr_to_R(*ypr_target, args.flip, neutral) if ypr_mode else None
    target = None if ypr_mode else load_target(ids_wanted)
    print("Marker(s) on the cube:", ids_wanted)
    if ypr_mode:
        print(f"Target: yaw {ypr_target[0]:.0f}  pitch {ypr_target[1]:.0f}  roll {ypr_target[2]:.0f}"
              f"   (+/- {args.ypr_tol:.0f} deg per axis)")
        print("Zero pose (90/90/90):", "saved neutral pose" if neutral is not None
              else "marker facing the camera, upright  - hold the cube in its neutral pose and press Z to change")
    else:
        print(f"Tolerances: rotation {args.tol:.0f} deg, position {args.pos_tol:.1f} cm")
        print("Target pose:", "loaded" if target is not None
              else "not set - show the cube in the target pose and press T")

    last_send = 0.0
    rx_buf = b""
    K = None
    smooth = {}            # marker id -> [yaw, pitch, roll, last_seen_time]  (smoothed angles)
    last_ok_time = 0.0     # last time the pose was inside the range
    last_log = 0.0

    while True:
        ok, frame = cap.read()
        if not ok:
            print("Camera frame failed")
            break
        h, w = frame.shape[:2]
        if K is None:
            K = camera_matrix(w, h)

        corners, ids, _ = detector.detectMarkers(frame)
        current = {}          # marker_id -> (R, t) for the cube's markers in view
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            for c, mid in zip(corners, ids.flatten()):
                mid = int(mid)
                if mid not in ids_wanted or mid in current:
                    continue
                tR = ypr_R if ypr_mode else (target[mid][0] if target is not None else None)
                pose = marker_pose(obj_pts, c.reshape(4, 2).astype(np.float64), K, dist, tR)
                if pose is not None:
                    R, rvec, t = pose
                    current[mid] = (R, t)
                    cv2.drawFrameAxes(frame, K, dist, rvec, t, args.size * 0.5)

        if ypr_mode:
            ypos = 60
            pose_ok = False
            bad_axes = []
            for mid in ids_wanted:
                if mid not in current:
                    text, col = f"ID {mid}: not visible", (0, 0, 255)
                    cv2.putText(frame, text, (10, ypos), cv2.FONT_HERSHEY_SIMPLEX, 0.65, col, 2)
                    ypos += 30
                    continue
                raw = ypr_from_R(current[mid][0], args.flip, neutral)
                tnow = time.time()
                sm = smooth.get(mid)
                if sm is None or tnow - sm[3] > 0.5:
                    sm = [raw[0], raw[1], raw[2], tnow]       # (re)start from the first reading
                else:
                    for i in range(3):                         # exponential smoothing, wrap-safe
                        sm[i] += SMOOTH_ALPHA * angle_diff(raw[i], sm[i])
                    sm[3] = tnow
                smooth[mid] = sm
                cy, cp, cr = sm[0], sm[1], sm[2]
                errs = (angle_diff(cy, ypr_target[0]), angle_diff(cp, ypr_target[1]), angle_diff(cr, ypr_target[2]))
                ok_axes = [abs(e) <= args.ypr_tol for e in errs]
                bad_axes += [n for n, ok in zip(("yaw", "pitch", "roll"), ok_axes) if not ok]
                col = (0, 200, 0) if all(ok_axes) else (0, 165, 255)
                cv2.putText(frame, f"ID {mid}: Y {cy:5.0f}  P {cp:5.0f}  R {cr:5.0f}", (10, ypos),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.65, col, 2)
                cv2.putText(frame, f"error: Y {errs[0]:+4.0f}  P {errs[1]:+4.0f}  R {errs[2]:+4.0f}   "
                                   f"(target Y {ypr_target[0]:.0f} P {ypr_target[1]:.0f} R {ypr_target[2]:.0f}"
                                   f" +/-{args.ypr_tol:.0f})", (10, ypos + 28),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2)
                ypos += 62
            visible = all(m in current for m in ids_wanted)
            raw_ok = visible and not bad_axes
            tnow = time.time()
            if raw_ok:
                last_ok_time = tnow
            # a single noisy frame outside the range must not drop the verdict
            pose_ok = raw_ok or (tnow - last_ok_time) < OK_GRACE_S
            if tnow - last_log >= 0.25 and visible:
                last_log = tnow
                m0 = ids_wanted[0]
                print(f"ypr Y{smooth[m0][0]:4.0f} P{smooth[m0][1]:4.0f} R{smooth[m0][2]:4.0f}  "
                      f"{'IN RANGE' if raw_ok else 'out: ' + ','.join(dict.fromkeys(bad_axes))}", flush=True)
            if pose_ok:
                status = "POSE OK"
            elif not visible:
                status = "ALIGN: marker not visible"
            else:
                status = "ALIGN: " + ", ".join(dict.fromkeys(bad_axes))
        else:
            # One line per marker: visible? rotation error? position error? distance?
            rot_err, pos_err = {}, {}
            y = 60
            shown = list(target) if target is not None else [m for m in ids_wanted if m in current]
            for mid in shown:
                if mid not in current:
                    text, col = f"ID {mid}: not visible", (0, 0, 255)
                else:
                    R, t = current[mid]
                    distance = float(np.linalg.norm(t))
                    if target is None:
                        text, col = f"ID {mid}: visible   distance {distance:5.1f} cm", (255, 255, 0)
                    else:
                        tR, tt = target[mid]
                        rot_err[mid] = rotation_difference_deg(tR, R)
                        pos_err[mid] = float(np.linalg.norm(t - tt))
                        good = rot_err[mid] <= args.tol and pos_err[mid] <= args.pos_tol
                        text = (f"ID {mid}: rot {rot_err[mid]:5.1f} deg  pos {pos_err[mid]:4.1f} cm  "
                                f"dist {distance:5.1f} cm {'OK' if good else ''}")
                        col = (0, 200, 0) if good else (0, 165, 255)
                cv2.putText(frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.65, col, 2)
                y += 30

            n_needed = len(target) if target is not None else 1
            all_visible = len(current) > 0 if target is None else all(m in current for m in target)
            if target is None:
                pose_ok = False
                status = "Visible - press T to save target" if all_visible else "Show a cube marker"
            elif not all_visible:
                pose_ok = False
                status = f"ALIGN: {sum(m in current for m in target)}/{n_needed} visible"
            else:
                rot_ok = all(e <= args.tol for e in rot_err.values())
                pos_ok = all(e <= args.pos_tol for e in pos_err.values())
                pose_ok = rot_ok and pos_ok
                if pose_ok:
                    status = "POSE OK"
                else:
                    status = "ALIGN: " + ("rotate" if not rot_ok else "") + \
                             (" + " if not rot_ok and not pos_ok else "") + ("move" if not pos_ok else "")

        color = (0, 200, 0) if pose_ok else (0, 0, 255)
        cv2.putText(frame, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
        footer = (f"yaw/pitch/roll target +/-{args.ypr_tol:.0f} deg    Z = set zero pose   X = clear   Q = quit" if ypr_mode else
                  f"tol: {args.tol:.0f} deg / {args.pos_tol:.1f} cm    T = save target   C = clear   Q = quit")
        cv2.putText(frame, footer, (10, h - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
        cv2.imshow("ArUco check", frame)

        # Send the verdict ~20 times per second
        now = time.time()
        if ser is not None and now - last_send >= 0.05:
            last_send = now
            try:
                ser.write(b"V1\n" if pose_ok else b"V0\n")
            except serial.SerialTimeoutException:
                pass
            except serial.SerialException as e:
                print("Serial error:", e)
                ser = None

        # Show what the Pico prints (events; the frequent angle lines are skipped)
        if ser is not None:
            try:
                rx_buf += ser.read(ser.in_waiting or 0)
                while b"\n" in rx_buf:
                    line, rx_buf = rx_buf.split(b"\n", 1)
                    text = line.decode(errors="replace").strip()
                    if text and not text.startswith("Yaw:"):
                        print("Pico:", text)
            except serial.SerialException:
                ser = None

        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), ord("Q"), 27):
            break
        if ypr_mode and key in (ord("z"), ord("Z")):
            if ids_wanted[0] in current:
                neutral = current[ids_wanted[0]][0].copy()
                save_neutral(neutral)
                ypr_R = ypr_to_R(*ypr_target, args.flip, neutral)
                smooth.clear()
                print("Zero pose saved: the cube's current pose now reads yaw 90 / pitch 90 / roll 90")
            else:
                print("Cannot set zero pose - marker is not visible")
            continue
        if ypr_mode and key in (ord("x"), ord("X")):
            neutral = None
            ypr_R = ypr_to_R(*ypr_target, args.flip, None)
            smooth.clear()
            try:
                os.remove(NEUTRAL_FILE)
            except OSError:
                pass
            print("Zero pose cleared: 90/90/90 = marker facing the camera, upright")
            continue
        if ypr_mode and key in (ord("t"), ord("T"), ord("c"), ord("C")):
            print("T/C are not used in yaw/pitch/roll mode (target comes from --target-ypr)")
            continue
        if key in (ord("t"), ord("T")):
            if current:
                target = {mid: (R.copy(), t.copy()) for mid, (R, t) in current.items()}
                save_target(target)
                print(f"Target pose saved for markers {sorted(target)} to", TARGET_FILE)
            else:
                print("Cannot save target - no cube marker is visible")
        if key in (ord("c"), ord("C")):
            target = None
            try:
                os.remove(TARGET_FILE)
            except OSError:
                pass
            print("Target cleared")

    if ser is not None:
        try:
            ser.write(b"V0\n")
        except Exception:
            pass
        ser.close()
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
