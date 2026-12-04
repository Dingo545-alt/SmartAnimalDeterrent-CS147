#!/usr/bin/env python3
"""Webcam -> detect_animal() -> sends DETECT to the ESP32. Saves LOG lines to logs/events.csv.

Usage: python laptop/bridge.py --port /dev/cu.usbserial-0001   (close the Serial Monitor first)
Keys: d = fake detection, q = quit
"""
import argparse
import collections
import csv
import datetime
import pathlib
import time

import cv2
import serial

DETECT_EVERY_S = 0.5   # max two DETECTs per second (siren follows motion)
LOG_FILE = pathlib.Path(__file__).resolve().parent.parent / "logs" / "events.csv"


# Fly detection: small dark spots that move. Tune these if it misses flies or fires on noise.
FLY_MIN_PX = 4                 # smallest spot, in pixels (below this is camera noise)
FLY_MAX_FRACTION = 0.002       # biggest spot, as a fraction of the frame (bigger = not a fly)
BIG_MOTION_FRACTION = 0.01     # anything this big moving (a person) = ignore the whole frame
DARK_DELTA = 20                # spot must be this much darker than the background (0-255)
CHANGE_THRESHOLD = 25          # how much a pixel must change to count as moving (0-255)
HITS_NEEDED = 2                # spot must show up in 2 of the last 3 frames
WARMUP_FRAMES = 30             # let the camera settle (auto exposure) before detecting
_background = None
_frames_seen = 0
_recent_hits = collections.deque(maxlen=3)


def detect_animal(frame) -> bool:
    """True if a small dark spot (like a fly) moves in this BGR frame. Circles what it found.
    Big movement (a person, a hand) is ignored."""
    global _background, _frames_seen
    gray = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (3, 3), 0)  # light blur keeps tiny spots
    if _background is None:
        _background = gray.astype("float")
    background = cv2.convertScaleAbs(_background)
    cv2.accumulateWeighted(gray, _background, 0.05)   # background slowly follows lighting changes
    _frames_seen += 1
    if _frames_seen < WARMUP_FRAMES:
        return False

    diff = cv2.absdiff(gray, background)
    mask = cv2.dilate(cv2.threshold(diff, CHANGE_THRESHOLD, 255, cv2.THRESH_BINARY)[1], None, iterations=1)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    frame_px = frame.shape[0] * frame.shape[1]

    spots = []
    for c in contours:
        area = max(cv2.contourArea(c), len(c))   # tiny contours have ~0 area; count their pixels
        if area > BIG_MOTION_FRACTION * frame_px:
            spots = []                            # something big is moving: not a fly, skip frame
            break
        if not FLY_MIN_PX <= area <= FLY_MAX_FRACTION * frame_px:
            continue
        x, y, w, h = cv2.boundingRect(c)
        region = mask[y:y + h, x:x + w] > 0
        darker_by = background[y:y + h, x:x + w][region].mean() - gray[y:y + h, x:x + w][region].mean()
        if darker_by >= DARK_DELTA:              # dark spot on a lighter background
            spots.append((x + w // 2, y + h // 2, max(w, h)))

    _recent_hits.append(bool(spots))
    found = sum(_recent_hits) >= HITS_NEEDED and bool(spots)
    for cx, cy, size in spots:
        cv2.circle(frame, (cx, cy), max(size, 8), (0, 0, 255), 2)
    if found:
        cv2.putText(frame, f"FLY x{len(spots)}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
    return found


def open_log():
    LOG_FILE.parent.mkdir(exist_ok=True)
    new_file = not LOG_FILE.exists()
    f = open(LOG_FILE, "a", newline="")
    writer = csv.writer(f)
    if new_file:
        writer.writerow(["laptop_time", "device_time", "event", "detail"])
    return f, writer


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="ESP32 serial port, e.g. /dev/cu.usbserial-0001 or COM3")
    ap.add_argument("--camera", type=int, default=0, help="webcam index (default 0)")
    args = ap.parse_args()

    # Don't toggle DTR/RTS (would reset the ESP32).
    esp = serial.Serial()
    esp.port, esp.baudrate, esp.timeout = args.port, 115200, 0
    esp.dtr = esp.rts = False
    esp.open()

    cam = cv2.VideoCapture(args.camera)
    if not cam.isOpened():
        raise SystemExit("Could not open the webcam (macOS: allow camera access for your terminal app).")

    log_file, log = open_log()
    print(f"Logging to {LOG_FILE}. Keys in the camera window: d = fake detection, q = quit")

    rx = b""
    last_detect_sent = 0.0
    try:
        while True:
            # 1) Read ESP32 output
            rx += esp.read(esp.in_waiting or 1)
            while b"\n" in rx:
                raw, rx = rx.split(b"\n", 1)
                line = raw.decode(errors="replace").strip()
                if not line:
                    continue
                print(line)
                if line.startswith("LOG,"):
                    _, device_time, event, detail = (line.split(",", 3) + ["", "", ""])[:4]
                    log.writerow([datetime.datetime.now().isoformat(timespec="seconds"),
                                  device_time, event, detail])
                    log_file.flush()

            # 2) Check one frame
            found = False
            ok, frame = cam.read()
            if ok:
                found = detect_animal(frame)
                cv2.imshow("Deterrent camera (d = fake detection, q = quit)", frame)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord("d"):
                found = True

            # 3) Send DETECT
            if found and time.time() - last_detect_sent >= DETECT_EVERY_S:
                esp.write(b"DETECT\n")
                last_detect_sent = time.time()
                print(">> DETECT sent to ESP32")
    finally:
        cam.release()
        cv2.destroyAllWindows()
        log_file.close()
        esp.close()


if __name__ == "__main__":
    main()
