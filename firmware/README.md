# Foveated ESP32 Rover: battery-powered, Wi-Fi controlled, with live video

This folder holds two Arduino sketches for a battery-powered rover that you drive over Wi-Fi from a laptop or phone:

| Sketch | Board | What it does |
|---|---|---|
| `esp32_rover/` | ESP32 DevKit V1 / ESP32-WROOM-32 (`esp32:esp32:esp32`) | Motors, safety, telemetry (battery, ultrasonic, encoders), HTTP + serial control, OTA |
| `esp32_cam_stream/` | AI-Thinker ESP32-CAM (`esp32:esp32:esp32cam`) | Live MJPEG video on port 81, snapshots, status |

Both sketches use only libraries that ship with the ESP32 Arduino core (tested with core **4.0.0**; 3.x also works). You do not need ArduinoJson or any other third-party library. Each sketch has a `config.h` that holds your Wi-Fi details, pins and calibration, so that is the only file you need to edit.

---

## 1. Bill of materials

| Qty | Part | Notes |
|---|---|---|
| 1 | ESP32 DevKit V1 (ESP32-WROOM-32, 30 or 38 pin) | Rover brain |
| 1 | TB6612FNG motor driver (recommended) **or** L298N module | TB6612 runs cooler and wastes less voltage |
| 2 | DC gear motors (3-6 V or 6-12 V "TT"/N20/JGA25) + wheels | Plus a caster or a second pair of wheels |
| 1 | 2S 18650 Li-ion pack (7.4 V nominal, 8.4 V full) **with 2S BMS** | Use protected cells or a BMS; also buy a proper 2S charger |
| 1 | 5 V buck converter, 3 A or more (MP1584EN, LM2596, XL4015…) | Powers both ESP32 boards. **Set it to 5.0 V before you connect anything.** |
| 1 | HC-SR04 ultrasonic sensor | Optional |
| 2 | Wheel encoders (single-channel slotted-disc or hall) | Optional |
| 1 | AI-Thinker ESP32-CAM (OV2640) | Live video |
| 1 | ESP32-CAM-MB USB board **or** a 3.3 V/5 V FTDI USB-serial adapter | Only needed for the first ESP32-CAM flash |
| 1 | Slide/rocker power switch (rated ≥ 3 A) | Main power switch |
| 1 | Inline fuse holder + 3-5 A fuse (blade or glass) | Fit it right after the switch |
| — | Resistors: 100 kΩ + 33 kΩ (battery sense), 1 kΩ + 2 kΩ (echo divider), 2× 10 kΩ (encoder pull-ups), 100 nF cap | |
| — | Wires, Dupont jumpers, a 470-1000 µF electrolytic cap across the motor supply | |

---

## 2. Power wiring

```
                 +---------+     +-------+
 2S Li-ion  +----| SWITCH  |-----| FUSE  |--+-----------------------> Motor driver VM (TB6612 VM / L298N +12V)
 pack (BMS)      +---------+     | 3-5 A |  |       (470-1000uF cap across VM-GND)
 7.4 V           +---------+     +-------+  |
    |                                       +---> Buck IN+    Buck OUT+ (5.0 V) --+--> ESP32 DevKit VIN (5V pin)
    |                                       |                                     +--> ESP32-CAM 5V
    |                                       +---> R1 100k --+-- GPIO36 (VP)       +--> HC-SR04 VCC
    |                                                       |                     +--> (L298N +5V logic if jumper removed)
    |                                                      R2 33k  (100nF to GND)
    |                                                       |
    +-----------------------------------------------------------------> COMMON GROUND
                                                                       (battery -, buck IN-/OUT-, driver GND,
                                                                        ESP32 GND, ESP32-CAM GND, HC-SR04 GND)
```

Rules:

1. **All grounds must be common.** That means battery −, buck converter −, motor driver GND, both ESP32 GNDs and the sensor GNDs. Without a shared ground, the control signals don't work.
2. **Never power the motors from the ESP32's 3.3 V or 5 V pins.** Motors take power only from the battery through the driver (VM).
3. The TB6612 **VCC (logic) pin connects to ESP32 3.3 V**, and VM connects to the battery. The TB6612 VM limit is 13.5 V, so a 2S pack is fine.
4. **L298N:** feed battery voltage to `+12V`. Keep the onboard 5 V regulator jumper as it is, but **do not** use the L298N `+5V` output to power the ESP32. Use the buck converter instead. The L298N drops about 2 V, so motors run slower than on a TB6612.
5. **USB and battery at the same time:** most DevKit V1 boards have a Schottky diode between USB 5 V and VIN, so plugging in the laptop while the buck converter feeds VIN is *usually* safe. Cheap clones sometimes leave this diode out, and then two 5 V supplies fight each other and back-feed your laptop port. If you can't confirm the diode is there (look for a small SOD-123 diode next to the USB connector, marked e.g. `SS14`/`S4`/`M7`), **switch the battery off or unplug the VIN wire before you plug in USB.** You can still flash and serial-test with motors on battery by keeping only GND shared and cutting/removing the 5 V wire. The ESP32-CAM has no such diode: never feed its 5V pin from both the FTDI and the buck converter.
6. Set the buck converter to **5.0 V with nothing connected** and check it with a multimeter. If you connect it while it is still at the factory setting (often 12 V+), you will destroy both ESP32s.
7. The ESP32-CAM is a **separate board on the same battery**. It gets 5 V from the same buck converter and shares the common ground. It needs a stable 5 V supply that can deliver about 500 mA peaks. A weak supply causes `Brownout detector was triggered` resets.

---

## 3. Signal wiring (rover ESP32)

```
            ESP32 DevKit V1                         TB6612FNG                 Motors
        +---------------------+               +-----------------+
        |                 3V3 |---------------| VCC             |
        |                 GND |---------------| GND        AO1  |----+ LEFT
        |             GPIO 26 |---------------| AIN1       AO2  |----+ motor
        |             GPIO 27 |---------------| AIN2            |
        |             GPIO 25 |---------------| PWMA       BO1  |----+ RIGHT
        |             GPIO 32 |---------------| BIN1       BO2  |----+ motor
        |             GPIO 33 |---------------| BIN2            |
        |             GPIO 13 |---------------| PWMB        VM  |<--- battery (via switch+fuse)
        |              GPIO 4 |---------------| STBY       GND  |<--- common GND
        |                     |               +-----------------+
        |              GPIO 5 |----------------------------- HC-SR04 TRIG
        |             GPIO 18 |<---[1k]---+---------------- HC-SR04 ECHO (5 V!)
        |                     |           [2k]
        |                     |            |
        |                     |           GND
        |  GPIO 35 (input)    |<---+------------------------ Left encoder OUT
        |                     |   [10k] to 3V3
        |  GPIO 34 (input)    |<---+------------------------ Right encoder OUT
        |                     |   [10k] to 3V3
        |  GPIO 36 (VP)       |<--- battery divider midpoint (100k top / 33k bottom)
        |  GPIO 2             |---- onboard LED (status)
        |  VIN (5V)           |<--- buck 5.0 V
        +---------------------+
```

### Pin table (defaults in `esp32_rover/config.h`)

| Function | GPIO | TB6612FNG | L298N | Notes |
|---|---|---|---|---|
| Left IN1 | 26 | AIN1 | IN1 | |
| Left IN2 | 27 | AIN2 | IN2 | |
| Left PWM | 25 | PWMA | ENA | Remove the ENA jumper on the L298N |
| Right IN1 | 32 | BIN1 | IN3 | |
| Right IN2 | 33 | BIN2 | IN4 | |
| Right PWM | 13 | PWMB | ENB | Remove the ENB jumper on the L298N |
| Driver standby | 4 | STBY | — | TB6612 only. Set `-1` if STBY is tied to 3.3 V |
| HC-SR04 TRIG | 5 | | | GPIO5 is a strapping pin, but it's fine as an output to TRIG |
| HC-SR04 ECHO | 18 | | | **Must go through a 1 kΩ/2 kΩ divider** (5 V to 3.3 V) |
| Left encoder | 35 | | | Input-only pin with no internal pull-up: use 10 kΩ to 3.3 V |
| Right encoder | 34 | | | Same as the left encoder |
| Battery sense | 36 (VP) | | | 100 kΩ from battery+, 33 kΩ to GND, optional 100 nF to GND |
| Status LED | 2 | | | Onboard LED: solid = on Wi-Fi, slow blink = AP mode, fast blink = reconnecting |

To use the L298N, set `MOTOR_DRIVER_TB6612 0` and `MOTOR_DRIVER_L298N 1` in `config.h`. The L298N is a slow bipolar driver, so if the motors are weak or whine at 20 kHz, set `MOTOR_PWM_FREQ_HZ` to `1000`.

Avoid GPIO 0, 2, 12 and 15 for motors and sensors: they are boot-strapping pins, and GPIO 12 pulled high at boot bricks the flash voltage. GPIO 34-39 are input-only. Disable any sensor you haven't fitted by setting its pin to `-1`.

### ESP32-CAM wiring

The ESP32-CAM only needs **5V and GND** from the buck converter. It talks to the laptop over Wi-Fi and is **not wired to the rover ESP32**. Mount it facing forward. Its flash LED (GPIO 4) is off at boot.

---

## 4. Install the toolchain

**Arduino IDE 2.x:**
1. Go to *File → Preferences → Additional boards manager URLs* and add
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
2. Open *Tools → Board → Boards Manager*, search **esp32 by Espressif Systems** and install it (3.x or newer).

**arduino-cli:**
```bash
arduino-cli config init
arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index
arduino-cli core install esp32:esp32
```
(Arduino IDE 2 bundles arduino-cli at `<IDE install>/resources/app/lib/backend/resources/arduino-cli.exe`.)

---

## 5. First-time Wi-Fi setup

You have three options:

- **A. Edit `config.h`** (simplest): set `WIFI_SSID` / `WIFI_PASSWORD` in **both** `esp32_rover/config.h` and `esp32_cam_stream/config.h`, using the same network your laptop is on. A phone hotspot works.
- **B. Use the fallback access point.** Leave the SSID empty and each board creates its own network:
  - rover: `Foveated-Rover` / `rover1234` at `http://192.168.4.1/`
  - camera: `Foveated-Rover-Cam` / `rover1234` at `http://192.168.4.1/`

  Your laptop can only join one of these at a time, so option A is recommended for the full system.
- **C. Over USB serial, without recompiling.** Open the Serial Monitor at 115200 baud, set the line ending to "Newline" and send:
  ```
  {"cmd":"wifi","ssid":"MyNetwork","pass":"secret123"}
  ```
  The board saves this to flash (NVS), reboots and joins the network. These saved values override `config.h`. Send `{"cmd":"wifi_clear"}` to go back to the `config.h` values.

At boot each board tries station mode for about 12 s. If that fails, it starts its access point. It always advertises mDNS:

- rover: `foveated-rover.local` (HTTP on port 80, plus the `_arduino._tcp` OTA service)
- camera: `foveated-cam.local`

Both boards print their IP address on the serial port at boot. Windows needs Bonjour/mDNS for `.local` names; recent Windows 10/11 builds include it. If `.local` doesn't resolve, use the printed IP instead.

**If Wi-Fi drops at runtime (rover):** the motors stop immediately and the rover keeps trying to reconnect every 5 s. After 30 s without a connection (`STA_LOST_AP_FALLBACK_MS`) it also opens the `Foveated-Rover` access point, and closes it again when the home network comes back. If station mode fails at boot, the rover stays in AP-only mode until you reboot it.

---

## 6. Flashing

### 6a. Rover (ESP32 DevKit V1) over USB

Arduino IDE settings: **Board "ESP32 Dev Module"**, Partition Scheme "Default 4MB with spiffs" (this layout has room for OTA), Upload Speed 921600, and the correct COM port. Open `firmware/esp32_rover/esp32_rover.ino` and click Upload. If the upload hangs at `Connecting....`, hold the **BOOT** button.

With arduino-cli:
```bash
arduino-cli compile --fqbn esp32:esp32:esp32 firmware/esp32_rover
arduino-cli upload  --fqbn esp32:esp32:esp32 -p COM5 firmware/esp32_rover
arduino-cli monitor -p COM5 -c baudrate=115200
```

### 6b. ESP32-CAM (needs an FTDI adapter or ESP32-CAM-MB)

The ESP32-CAM has no USB port.

- **ESP32-CAM-MB board:** plug the camera into it, then hold **IO0** while you tap **RST** to enter flash mode. Many MB boards handle this automatically.
- **FTDI adapter (set to 5 V):** connect FTDI 5V to CAM 5V, GND to GND, FTDI TX to CAM U0R (GPIO3) and FTDI RX to CAM U0T (GPIO1). **Connect IO0 to GND**, then press RST. After the upload, **remove the IO0 to GND wire** and press RST again to run the sketch.

Arduino IDE settings: **Board "AI Thinker ESP32-CAM"**, **Partition Scheme "Huge APP (3MB No OTA/1MB SPIFFS)"**.

```bash
arduino-cli compile --fqbn esp32:esp32:esp32cam:PartitionScheme=huge_app firmware/esp32_cam_stream
arduino-cli upload  --fqbn esp32:esp32:esp32cam:PartitionScheme=huge_app -p COM6 firmware/esp32_cam_stream
```

### 6c. Wireless (OTA) updates for the rover

After the first USB flash, the rover can be updated over Wi-Fi:

- **Arduino IDE:** go to *Tools → Port*. A **network port** `foveated-rover at <ip>` appears; select it and click Upload. If it doesn't show up, restart the IDE and make sure the laptop and rover are on the same network.
- **arduino-cli:** `arduino-cli upload --fqbn esp32:esp32:esp32 -p <rover-ip> --protocol network firmware/esp32_rover`
- To require a password for updates, set `OTA_PASSWORD` in `config.h`.

The motors are locked for the whole update. The camera uses the Huge APP partition, which leaves no room for OTA, so re-flash it over serial. To get OTA on the camera too, you would need the "Minimal SPIFFS (1.9MB APP with OTA)" partition plus ArduinoOTA code.

---

## 7. Connecting

### Phone only (no laptop)

Open **`http://foveated-rover.local/`**, or the rover's IP, or `http://192.168.4.1/` while you are on the `Foveated-Rover` AP. The page has five hold-to-drive buttons and a speed slider. While you hold a button the page sends a command every 150 ms. Releasing the button, sliding off it, switching apps or locking the phone sends `/stop`. Even if the stop request is lost, the 600 ms deadman stops the rover.

For video only, open `http://foveated-cam.local/` (viewer page) or `http://foveated-cam.local:81/stream` directly.

### Full system (laptop bridge + website)

With the laptop, rover and camera all on the same network:

```bash
python python/waverover_bridge.py --board esp32 --rover-ip foveated-rover.local --camera-url http://foveated-cam.local:81/stream
```

Then open **http://localhost:8081/** and choose **Connect Hardware → ESP32 (Wi-Fi)**. If mDNS doesn't work on your laptop, pass the printed IPs instead, for example `--rover-ip 192.168.1.50 --camera-url http://192.168.1.51:81/stream`.

---

## 8. Protocol reference

### Rover HTTP (port 80)

Every response is JSON with `Access-Control-Allow-Origin: *`. An `OPTIONS` preflight to any path returns `204` with the Allow-Origin, Allow-Methods, Allow-Headers and Allow-Private-Network headers.

| Request | Response |
|---|---|
| `GET /status` (alias `GET /deviceInfo`) | `{"fw":"foveated-esp32-rover","ver":"1.0.0","ip":"192.168.1.50","mode":"sta","rssi":-55,"uptime_ms":123,"v":7.84,"range_cm":42.5,"left":1234,"right":1220,"tpr":20,"wheel_d_m":0.0650,"track_m":0.1500,"armed":true,"cmd_age_ms":80,"l":0.500,"r":0.500,"low_batt":false}` |
| `GET /drive?left=0.5&right=0.5` | `{"ok":true,"l":0.500,"r":0.500}`. Values are clamped to ±1 and the 0.04 deadband is applied. If `left`/`right` is missing or not a number, returns `400 {"ok":false,"error":"..."}`. If driving is refused (low battery or OTA in progress), returns `200 {"ok":false,"error":"low_batt"|"ota","l":0.000,"r":0.000}`. |
| `GET /stop` | `{"ok":true}` |
| `GET /` | Phone driving page (HTML) |

How the status fields behave:

- `v` is `null` when battery sensing is disabled.
- `range_cm` is `-1` when there is no echo or the sensor is disabled.
- `left`/`right` are signed encoder tick counts, with the sign taken from the commanded direction. Both stay `0` when encoders are disabled.
- `cmd_age_ms` is the time since the last drive command. Before the first command, it counts from boot.
- `armed` is `false` only while an OTA update is running.
- `mode` is `"ap"` only when station mode is not connected and the access point is active.

### Rover serial (USB, 115200, newline-delimited)

| Line sent | Effect |
|---|---|
| `{"cmd":"drive","left":0.5,"right":0.5}` | Drive. This also feeds the deadman. No reply (watch the status stream). |
| `{"cmd":"stop"}` | Stop |
| `{"cmd":"status"}` | Replies with one status JSON line |
| any line containing `"T":1001` or `"T":130` | Replies with **one** status JSON line (bridge handshake) |
| `{"cmd":"wifi","ssid":"…","pass":"…"}` / `{"cmd":"wifi_clear"}` / `{"cmd":"reboot"}` | Wi-Fi setup (see section 5) |

The rover also sends the status JSON on its own every 250 ms. Log lines start with `[rover]` and are not JSON.

### Camera

| Request | Response |
|---|---|
| `GET :80/` | Viewer page |
| `GET :80/capture` | One JPEG |
| `GET :80/status` | `{"fw":"foveated-esp32-cam","ver":"1.0.0","ip":"…","rssi":-60,"framesize":"VGA","fps":17.3,"mode":"sta","camera_ok":true,"psram":true,"flash":false,"uptime_ms":…,"stream_url":"http://…:81/stream"}` |
| `GET :80/flash?on=1` / `?on=0` | `{"ok":true,"flash":1}` |
| `GET :81/stream` | MJPEG, `multipart/x-mixed-replace;boundary=frame` |

The stream port serves **one client at a time**, the same as the classic CameraWebServer. Close the browser tab before you start the bridge, or the bridge will wait for the stream.

---

## 9. Safety features (rover)

- **Motors stop at boot:** the driver is held in standby and every output is low before anything else runs.
- **Deadman:** if no drive command arrives over HTTP or serial for **600 ms**, the motors stop (`l`=`r`=0, `armed` stays true).
- **Wi-Fi loss:** if the station link drops, the motors stop immediately and reconnection runs in the background.
- **Low battery:** if the voltage stays below **6.4 V** (`LOW_BATT_CUTOFF_V`) for more than 3 s, the motors stop, drive commands are refused and the status reports `"low_batt":true`. It clears after the voltage stays above 6.7 V for 3 s. Readings below 1 V count as "no battery", so you can bench-test on USB.
- **OTA:** the motors are locked during wireless updates.
- **Hardware:** fit a fuse right after the switch, and use a pack with a BMS. Never leave Li-ion charging unattended. Disconnect the battery before rewiring.
- **First test with the wheels off the ground** (rover on a block or box) until directions and stopping behaviour are confirmed.

---

## 10. Calibration

All of these settings are in `esp32_rover/config.h`.

1. **Motor direction:** put the rover on a block, open the phone page and press ▲. If a wheel spins backwards, set `LEFT_MOTOR_INVERT` / `RIGHT_MOTOR_INVERT` to `1`. If left and right are swapped, swap the motor connectors or the pin defines.
2. **Top speed:** `MOTOR_MAX_DUTY` (for example `0.8` for 6 V motors on a full 8.4 V pack).
3. **Battery reading:** measure the pack with a multimeter and set `BATT_CAL = measured / reported`. If you use different resistors, update `BATT_R1_OHMS` / `BATT_R2_OHMS`. Keep the divider output below about 3.1 V at 8.4 V.
4. **Encoders:** turn one wheel exactly 10 revolutions by hand while it is "commanded forward", then set `ENC_TICKS_PER_REV` = Δticks / 10. Easier method: drive slowly forward and compare the tick counts. Check that both counters increase.
5. **Wheel diameter:** measure across the tyre, or roll 5 revolutions and set `WHEEL_DIAMETER_M` = distance / (5·π).
6. **Track width:** measure centre-to-centre of the left and right tyres for `TRACK_WIDTH_M`. Refine it by commanding an in-place 360° turn and comparing the encoder-estimated heading.
7. **Ultrasonic:** put a box 50 cm away and compare `range_cm`.

---

## 11. Troubleshooting

| Symptom | Fix |
|---|---|
| `Brownout detector was triggered`, reboot loops | The 5 V supply is weak or wires are thin or long. Use a ≥ 3 A buck converter, short thick wires and a 470 µF cap at the board. Don't power the ESP32-CAM from the FTDI 3.3 V pin. |
| Rover resets when the motors start | Motor noise or voltage sag. Add the cap across VM, solder 100 nF caps across each motor's terminals, route motor wires away from the ESP32, and make sure grounds are common. |
| `foveated-rover.local` doesn't resolve | Use the IP printed on serial or shown in your router's client list. On Windows, install Bonjour or use the IP. Phone browsers on Android often don't support `.local`. |
| No network port for OTA in the IDE | Make sure the laptop and rover are on the same subnet and that the firewall allows UDP 5353 and TCP 3232. Restart the IDE. |
| Camera `init failed 0x105` / `0x20001` | Reseat the ribbon cable (latch, contacts facing the board) and give it a better 5 V supply. |
| Stream is choppy | Move closer to the router, lower the frame size (`CAM_FRAMESIZE` to `FRAMESIZE_QVGA`), or raise `CAM_JPEG_QUALITY` to 15-20. |
| Stream works in the browser but not in the bridge | Only one stream client at a time is allowed. Close the browser tab. |
| `range_cm` is always -1 | Check the echo divider, TRIG/ECHO pins and 5 V to the HC-SR04. Soft or angled surfaces don't echo well. |
| Encoder counts are 0 or jittery | Fit the 10 kΩ pull-ups on GPIO 34/35 and check the 3.3 V vs 5 V output level. Disable with `-1` if not fitted. |
| `low_batt` is true on a full pack | Wrong divider ratio or `BATT_CAL`. Check `v` against a multimeter. |
| Rover stops every ~0.6 s | This is the deadman working: the sender must repeat `/drive` at least every 600 ms (the web page and bridge send about every 150 ms). |
| ESP32-CAM upload fails | IO0 must be on GND during reset. Use a 5 V FTDI, and connect TX to U0R and RX to U0T. |

---

## Camera-only setup (ESP32-CAM, no rover)

1. **Flash** `esp32_cam_stream` (board *AI Thinker ESP32-CAM*, partition *Huge APP*). With an ESP32-CAM-MB or an FTDI adapter wired for auto-reset, the upload starts by itself. Otherwise hold IO0 to GND while resetting. If uploads fail with "Invalid SLIP" or "serial data stream stopped", lower the upload speed to 115200.
2. **Put it on your Wi-Fi** over USB. The password is typed by you (hidden) and stored only on the board:
   ```bash
   python firmware/set_wifi.py COM8          # prints the camera's IP and stream URL
   python firmware/set_wifi.py COM8 --clear  # forget Wi-Fi -> own hotspot again
   ```
   - The ESP32 needs **2.4 GHz**.
   - On a phone hotspot, use WPA2 or WPA2/WPA3 if WPA3-only fails.
   - Close the Arduino Serial Monitor first.
3. **Start the bridge** in camera-only mode. It won't look for a rover, and leaves the camera's USB port alone:
   ```bash
   python python/waverover_bridge.py --board esp32-cam --camera-url http://<camera-ip>:81/stream
   ```
4. **Connect from the website.** Open `http://localhost:8081/` (or the Vercel site), go to Connect Hardware → **ESP32-CAM (camera only)**, and paste the stream address → **Connect Camera**.
   - Video, detection and object distances run without a rover; drive controls stay locked.
   - In the Teleop HUD, choose *Camera Sensor Input → ESP32-CAM / Rover Camera*.
5. **Calibrate distances.** In GPS & ADAS → Collision safety → *Camera calibration*:
   1. Stand a person fully in view at a measured distance (for example 2 m).
   2. Enter it and press **📐 Calibrate from object**.
   3. The bridge solves the lens field of view (from the person's apparent height) and the lens height (from where the feet touch the floor).

## ESP32-C3 boards

`esp32_rover` also builds for the ESP32-C3 (`--fqbn esp32:esp32:esp32c3`). The pin map in `config.h` switches automatically, because the C3 only has GPIO 0–21:

| Function | C3 pin |
|---|---|
| Left IN1 / IN2 / PWM | 6 / 7 / 5 |
| Right IN1 / IN2 / PWM | 10 / 4 / 3 |
| TB6612 STBY | tie to 3.3 V |
| HC-SR04 TRIG / ECHO | 8 / 1 (ECHO via 1k/2k divider) |
| Battery sense | GPIO0 (100k / 33k divider) |
| Encoders | not available (no free pins) |

The C3 has no camera interface. For video, use an ESP32-CAM next to it.

**Backups:** before flashing a board that already had a program, back it up:
`esptool --port COMx --baud 115200 read-flash 0 ALL backup.bin`.
`firmware/backups/` is git-ignored, because backups can contain Wi-Fi passwords.
