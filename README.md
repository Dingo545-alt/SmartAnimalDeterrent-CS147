# CS147 Project: Smart Animal Deterrent

An ESP32 watches for an animal. When it sees one, it lights three LEDs and sounds a buzzer, then sends
stats to the cloud (EMQX). A web dashboard shows the stats and lets you set when the device is on.

```
Webcam ─> laptop/bridge.py ─> ESP32 ─> LED + buzzer + OLED screen
PIR, vibration, temp, light ─┘   │
                                 └─> EMQX Cloud <──> dashboard/index.html
```

## Files

| Path | What it is |
|---|---|
| `src/main.cpp` | ESP32 code |
| `include/` | Pin map, OLED, Serial setup helpers, cloud certificate |
| `laptop/bridge.py` | Runs the webcam, tells the ESP32 when an animal is seen, saves a log |
| `dashboard/index.html` | Web dashboard |
| `tools/check_secrets.sh` | Run before pushing to make sure no password is in Git |

## Wiring

| Part | ESP32 pin |
|---|---|
| BMP280 (temp), MPU6050 (vibration), BH1750 (light) | I2C: SDA 21, SCL 22 |
| PIR motion sensor | 26 (power it from 5 V / VIN, wait ~60 s after power-on) |
| LEDs (each with a 220–330 Ω resistor to GND) | 2, 15, 4 |
| Buzzer | 27 |
| OLED screen | SCK 18, MOSI 23, CS 5, DC 16, RST 17 |
| ESP32-CAM (later) | 25 (HIGH = animal) |

Type `SCAN` in the Serial Monitor to check the I2C sensors are found.

## Setup

**1. Cloud (once)**
- Make a free **Serverless** deployment at https://cloud-intl.emqx.com/console.
- Copy its address (like `abc123.ala.us-east-1.emqxsl.com`).
- Under **Access Control → Authentication**, add a username and password.

**2. ESP32**
- Open this folder in VS Code with PlatformIO and upload.
- Open the Serial Monitor (115200). The first time, it asks for Wi-Fi and EMQX login details and saves
  them on the board (they are never in the code).
- To change them later, type `PROVISION`. To erase them, type `FORGET`.
- It's working when you see `MQTT: connected over TLS`.

**3. Laptop camera**
```bash
pip install -r laptop/requirements.txt
python laptop/bridge.py --port /dev/cu.usbserial-0001   # find your port with: pio device list
```
Close the Serial Monitor first. Leave out `--port` to test the camera without the ESP32.
Keys: **c** = calibrate colour, **d** = fake detection, **q** = quit. Events are saved to `logs/events.csv`.

Pick the detector with `--mode`:
- `color` (default): looks for a brightly coloured object, like a ball or a sticker on a fingertip. Hold it in the
  centre box and press **c** to use its colour. Tune `COLOR_MIN_AREA` if it misses or fires on noise.
- `fly`: looks for small dark spots that move. Big movement (a person) is ignored.
  Tune the `FLY_*`, `DARK_DELTA` and `CHANGE_THRESHOLD` values at the top of `laptop/bridge.py`.

**4. Dashboard**
Open `dashboard/index.html` in a browser. Enter the EMQX address, port `8084`, team ID, username and password.

## How it works

- **Visit:** starts when the camera sees the animal. Motion or vibration keeps it going. It ends 5 s after
  the last sign. The time in between is the dwell time.
- **Deterrent:** LEDs + siren while the camera sees motion (at least 3 s), if the device is armed.
- **Armed:** `ON` = always, `OFF` = never, `SCHEDULE 20 6` = 8 pm to 6 am.
- **Silence:** hold the **BOOT** button for 3 s to turn off the deterrent for 30 min. This is logged
  and shown on the dashboard and OLED.
- **Stats:** visits per hour, average dwell, deterrents fired, last detection. Reset on restart.

## Serial commands

`HELP`, `STATUS`, `DETECT` (fake detection), `TEST` (test siren), `ON`, `OFF`,
`SCHEDULE <start> <end>`, `SCAN`, `PROVISION`, `FORGET`

## MQTT topics

| Topic | Use |
|---|---|
| `iot/T25/state` | Device stats (JSON), sent every 10 s |
| `iot/T25/status` | `online` / `offline` |
| `iot/T25/cmd` | Dashboard commands: `ON`, `OFF`, `SCHEDULE s e` |
