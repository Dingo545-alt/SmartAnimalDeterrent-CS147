#!/usr/bin/env python3
"""Webcam -> detect_animal() -> sends DETECT to the ESP32. Saves LOG lines to logs/events.csv.

Usage: python laptop/bridge.py --port /dev/cu.usbserial-0001   (close the Serial Monitor first)
Keys: d = fake detection, q = quit
"""
import argparse
import csv
import datetime
import pathlib
import time

import cv2
import serial

DETECT_EVERY_S = 1.0   # max one DETECT per second
LOG_FILE = pathlib.Path(__file__).resolve().parent.parent / "logs" / "events.csv"


def detect_animal(frame) -> bool:
    """TODO: return True if the animal is in this BGR frame."""
    return False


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
