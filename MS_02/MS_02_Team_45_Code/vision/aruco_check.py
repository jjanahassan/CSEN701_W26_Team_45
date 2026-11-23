"""
Vision check for Project 5 (The Musical Orientation).

Follows the project description: the camera detects the specific ArUco
marker ID on the cube and verifies its 3D pose - rotation AND position
(distance / scale) - against a saved target. One marker gives all three
angles (yaw, pitch, roll) at once.

Optionally, three markers on three faces that meet at one corner can be
used instead (--ids 133,176,125): then all three must be visible and in pose.

The result is sent to the Pico over USB serial ~20 times per second:
    "V1\n"  -> marker(s) visible, correct ID, rotation AND position in tolerance
    "V0\n"  -> otherwise
The Pico starts the key sequence once it has received "V1" for 2 seconds.

Usage:
    python vision/aruco_check.py --port COM3 --size 4                 (one marker, ID 133)
    python vision/aruco_check.py --port COM3 --ids 133,176,125 --size 4  (three faces)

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

# The marker generator used for this project (IDs up to 1023, 5x5 bits)
# matches OpenCV's original ArUco dictionary.
DICTIONARY = cv2.aruco.DICT_ARUCO_ORIGINAL


def parse_args():
    p = argparse.ArgumentParser(description="ArUco pose check for the Pico")
    p.add_argument("--port", default="COM3", help="Pico serial port (default COM3); 'none' = camera only")
    p.add_argument("--ids", default="133",
                   help="marker ID on the cube (default 133), or three IDs for three faces: 133,176,125")
    p.add_argument("--size", type=float, default=4.0,
                   help="printed marker width in cm, black square only (default 4)")
    p.add_argument("--tol", type=float, default=10.0, help="allowed rotation error in degrees (default 10)")
    p.add_argument("--pos-tol", type=float, default=2.0,
                   help="allowed position/distance error in cm (default 2)")
    p.add_argument("--cam", type=int, default=0, help="camera index (default 0 = built-in webcam)")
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
    """Returns {marker_id: (R, t)} or None if missing / saved for other IDs / old format."""
    try:
        with open(TARGET_FILE) as f:
            data = json.load(f)["markers"]
        target = {int(k): (np.array(v["R"], dtype=np.float64), np.array(v["t"], dtype=np.float64))
                  for k, v in data.items()}
        return target if set(target) == set(ids) else None
    except (OSError, ValueError, KeyError, TypeError):
        return None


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
    if len(ids_wanted) not in (1, 3):
        raise SystemExit("--ids needs one marker ID (e.g. 133) or three (e.g. 133,176,125)")
    n_needed = len(ids_wanted)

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
    target = load_target(ids_wanted)
    print("Marker(s) on the cube:", ids_wanted)
    print(f"Tolerances: rotation {args.tol:.0f} deg, position {args.pos_tol:.1f} cm")
    print("Target pose:", "loaded" if target is not None
          else "not set - show the cube in the target pose and press T")

    last_send = 0.0
    rx_buf = b""
    K = None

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
                tR = target[mid][0] if target is not None else None
                pose = marker_pose(obj_pts, c.reshape(4, 2).astype(np.float64), K, dist, tR)
                if pose is not None:
                    R, rvec, t = pose
                    current[mid] = (R, t)
                    cv2.drawFrameAxes(frame, K, dist, rvec, t, args.size * 0.5)

        # One line per marker: visible? rotation error? position error? distance?
        rot_err, pos_err = {}, {}
        y = 60
        for mid in ids_wanted:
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

        all_visible = len(current) == n_needed
        if target is None:
            pose_ok = False
            status = "Visible - press T to save target" if all_visible else \
                     f"Show the marker{'s' if n_needed > 1 else ''} ({len(current)}/{n_needed} visible)"
        elif not all_visible:
            pose_ok = False
            status = f"ALIGN: {len(current)}/{n_needed} visible"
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
        cv2.putText(frame, f"tol: {args.tol:.0f} deg / {args.pos_tol:.1f} cm    T = save target   C = clear   Q = quit",
                    (10, h - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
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
        if key in (ord("t"), ord("T")):
            if all_visible:
                target = {mid: (R.copy(), t.copy()) for mid, (R, t) in current.items()}
                save_target(target)
                print("Target pose saved to", TARGET_FILE)
            else:
                missing = [m for m in ids_wanted if m not in current]
                print(f"Cannot save target - not visible: {missing}")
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
