# 07 — Autonomy on the 3 Rings: ADAS, GPS Navigation, Place Memory

How the rover now perceives, protects itself, navigates and remembers. Everything is built on the same 3-ring idea from `00_master_context.md`: **fine detail near the vehicle, coarse far away, and confidence that decays when a cell is not seen again.**

Code: `python/autonomy/` (wired into `python/waverover_bridge.py`).
Tests: `tests/test_autonomy.py`, `tests/test_ring_buffer_motion.py`.
Run the tests with `python -m unittest discover -s tests -v`.

---

## 1. One map, three jobs

The live map is `EgoRingMap` in `rings.py`:

- **Structure:** the same MLRB as `src/ring_buffer.py`. It is a world-anchored circular buffer per ring, ego-centred, and updates on motion in O(1).
- **Per cell:**
  - occupancy evidence;
  - temporal confidence, which rises by `w ← w + w_p` when the cell is seen again and decays as `w ← w·e^(−λ(1+k·v)dt)`;
  - semantic class.
- **Cell score:** `occupancy × min(1, confidence / ref)`. This is the master-context rule *score = base × mean confidence*.

| Ring | Car profile (master spec) | Rover profile | ADAS job | Navigation job |
|---|---|---|---|---|
| 0 near | 0–10 m @ 5 cm | 0–1.5 m @ 2 cm | **AEB**: brake | Highest weight in obstacle histogram |
| 1 mid | 10–30 m @ 15 cm | 1.5–5 m @ 5 cm | **ACC**: limit speed | Local path choice (VFH) |
| 2 far | 30–100 m @ 50 cm | 5–20 m @ 20 cm | **FCW**: warn only | Look-ahead; beyond it, GPS takes over |

The rover profile is the same structure, scaled. A small rover's camera or LiDAR sees about 20 m, and its stopping distance is centimetres. With the car rings, every obstacle would fall in Ring 0, and the "foveated" benefit would disappear. Select a profile with `--profile car|rover`.

## 2. ADAS — `RingGuardian` (`guardian.py`)

Every motor command passes through `RingGuardian.filter()`, whether it comes from the keyboard, the on-screen buttons, the Qwen/vision autopilot or a GPS mission. Nothing can drive the wheels around it.

1. **Predict the path.** The commanded wheel speeds give the speed `v` and turn rate `w`. The guardian sweeps the rover's footprint (half-width plus margin) along that arc through the ring map.
2. **Measure the space.** `d_free` is the distance along the path to the first obstacle.
   - Time to collision: `TTC = d_free / |v|`.
   - Stopping distance: `d_stop = v·t_react + v²/(2·a_brake)`.
3. **Decide by ring.** The thresholds are in **time**, so the zones grow with speed.

   | Condition | Zone | Action |
   |---|---|---|
   | `d_free ≤ d_stop + margin`, or TTC < 0.9 s | **BRAKE** (Ring 0) | Forward command toward the obstacle becomes 0. Reversing away and turning in place stay allowed. |
   | TTC < 2.0 s | **CAUTION** (Ring 1) | Speed is capped so that TTC stays at least 2.0 s. |
   | TTC < 3.5 s | **WARN** (Ring 2) | Warning only. |

4. **Other protections.**
   - **Deadman:** a manual command that isn't refreshed within 0.6 s stops the rover. The website now re-sends a held key every 200 ms, and stops on window blur, tab hide and pointer-leave.
   - **Stale perception:** if no sensor has been fresh for about 0.6–0.8 s:
     - the autopilot is stopped;
     - manual driving is limited to 40 % ("limp mode").
   - **Side proximity:** obstacles alongside the body raise `SIDE_LEFT` / `SIDE_RIGHT`.

You can tune everything live with `POST /api/adas/config`. The website asks for confirmation before switching AEB off.

## 3. Perception feeding the rings (`perception.py`)

- **Camera.** Detections come from YOLO on the bridge, or MediaPipe in the browser. Each one becomes metres:
  - **Flat-ground method:** `range = camera_height / tan(angle below horizon to the box bottom)`.
  - **Known-height method:** `range = H_class · f / box_height`, using typical heights (person 1.7 m, car 1.5 m, bus 3.2 m, …).
  - The **smaller** of the two is used, because being conservative is safer.
  - Set the camera with `--cam-height`, `--cam-hfov` and `--cam-pitch`.
  - This replaces the old "edge density → distance" guess.
- **LiDAR.** An LD19/LD06 decoder is built in (CRC-checked packets). RPLIDAR works through the optional `rplidar-roboticia` package. Each scan adds:
  - **hits**, which raise occupancy;
  - **free-space rays**, which lower occupancy along the beam. A person who walks away is cleared, rather than lingering until decay.
- **Range sensor.** If the firmware reports `range_cm`, `dist_cm` or `us_cm`, that reading feeds Ring 0 directly.
- **Per-sensor trust (borrowed from DRUM).** DRUM (Kim et al., AAAI 2027) learns *where* each sensor can be trusted. It uses independent sigmoid gates, not a softmax, so one sensor's trust is never "paid for" by another.
  - We keep that idea without the neural network. Each sensor's trust is `sigmoid(k·(quality − q0))`:
    - camera quality comes from exposure and sharpness;
    - LiDAR quality comes from the number of returns.
  - Every inserted point's confidence is multiplied by its sensor's trust.
  - DRUM's code is licensed CC BY-NC-SA (non-commercial). Only the idea is used; no code was copied.

## 4. GPS navigation (`navigation.py`)

- **Mission:** you drop waypoints on the website map, then start. Each waypoint gives a distance and bearing (great-circle), with an arrival radius (default 2.5 m).
- **Position source,** best first:
  1. serial NMEA GPS (`--gps COMx`);
  2. a phone or laptop location pushed from the website;
  3. odometry only.
- **Heading.** GPS bearings are relative to north, but odometry yaw starts at an arbitrary 0. `HeadingFusion` learns the offset from any of these:
  - GPS course over ground (when moving faster than 0.3 m/s);
  - **GPS track**: the bearing between fixes 3–8 m apart while driving straight, which works at rover speed;
  - a phone compass;
  - an IMU.
  - Until the heading is known, the rover creeps straight to learn it, and that creep is still guarded.
- **Local planning.** A Vector Field Histogram over Rings 0–1 (5° sectors, ±90°) picks the free direction closest to the goal. A blocked front holds the rover with state `BLOCKED`. The guardian still filters every command, so the planner can never override braking.

GPS (2–5 m accuracy) only answers *which way and how far*. The rings answer *what is right in front of me*. That split is the 3-ring idea applied to navigation.

## 5. Place memory — remember, forget, recall (`memory.py`)

Memory is kept in three tiers, mirroring the rings (fine and hot near, coarse and cold far):

| Tier | Where | Lifetime |
|---|---|---|
| **Hot** | Live `EgoRingMap` (~1 MB for the rover profile) | Seconds. Unobserved cells decay and are cleared: the master-context decay model. |
| **Warm** | LRU of 8 recent place tiles in RAM | Until evicted |
| **Cold** | Compressed `.npz` tiles in `results/place_memory/`, or **on the user's own device** (download from the website, upload later) | Up to 500 tiles, least-recently-used first |

- **Tile key:**
  - with a GPS fix, a geohash at precision 7 (about 153 × 153 m);
  - without GPS, a 25 m grid in odometry coordinates, valid for the current session only.
- **Leaving a tile** saves its confident *occupied* cells. Free space is never saved.
- **Entering a tile** recalls those cells:
  - as a prior, with confidence aged by `e^(−age/τ)` (τ = 3 days) and capped below live data;
  - flagged `mem`, so the website draws them as hollow purple squares.
- **Safety rule:** memory can only add caution. A stale "it was free here" can never make the rover less careful. This is the failure mode the master context warns about ("stale safe regions getting reused").

## 6. Hardware the bridge now handles

| Board | How it's detected | Command format |
|---|---|---|
| Waveshare WAVE ROVER, factory ESP32 firmware | Replies `{"T":1001,…}` to `{"T":130}`, or `--board esp32` / the wizard choice | `{"T":1,"L":±0.5,"R":±0.5}`, keep-alive `{"T":130}` |
| Arduino Uno Q / Arduino with `arduino/wave_rover_controller` | `ARDUINO_WAVE_ROVER_READY` banner or `{"v","left","right"}` reply | `{"T":1,"L":±255,"R":±255}` |
| Custom board | Any JSON reply, or `--board custom` | `{"cmd":"drive","left":±1,"right":±1}` |
| Raspberry Pi / Jetson | Runs the bridge itself (`--host 0.0.0.0`); talks to the ESP32 over `/dev/serial0` or USB | — |

Fixes that made non-Uno-Q boards fail before:

- **ESP32 kept in reset.** The serial port was opened with DTR/RTS asserted, which resets or bootloader-locks ESP32 boards on CP210x/CH340 USB chips.
- **Wrong speed units.** The ESP32 was driven with ±255 values on a command that expects ±0.5.
- **Wrong board chosen.** The bridge latched onto the first COM port that would open (Bluetooth ports included), with no handshake.
- **Board choice ignored.** The website never told the bridge which board was selected.
- **Pi bridge crashed at start.** The Pi guide's `--host` option didn't exist.
- **Pi unreachable from the public site.** HTTPS GitHub Pages can't call `http://<pi-ip>`. The bridge now serves the dashboard itself, and `--cert/--key` enable HTTPS.

## 7. Recommendations — where a different approach is better, and why

1. **Rings in metres for resolution, time for decisions.** Keep the fixed metric rings for *map resolution* (memory and accuracy), but decide ADAS actions by **time-to-collision** (implemented).
   - *Why:* a fixed 10 m brake ring is far too big for a rover at 0.5 m/s and too small for a car at 30 m/s. TTC zones mean the same thing at every speed and on every platform.
2. **A rover-scaled profile instead of the car spec on the rover** (implemented).
   - *Why:* with car rings, the rover's whole world sits inside Ring 0, which wastes 400×400×3 cells and loses the near/far split that foveation is for.
3. **Fit a real range sensor for reliable ADAS:** an LD19 LiDAR (about ₹3–4k) or at least a front ultrasonic/ToF sensor.
   - *Why:* a single camera infers distance. The flat-ground estimate is decent near the robot but fails on slopes, steps and objects it doesn't recognise. A plain wall or a cardboard box is invisible to YOLO.
   - The guardian works with any sensor, but braking is only as good as the range data it gets.
4. **Use a serial GPS module (NEO-6M/M8N) rather than phone GPS for missions.**
   - *Why:* browsers only share location with HTTPS or localhost pages, and phone GPS updates at about 1 Hz with 5–10 m error under trees or near buildings.
   - The phone option works, but a module on the bridge is steadier and has no browser restrictions.
5. **The "Qwen3-VL" navigator does not run a Qwen model.**
   - Its distances came from Canny edge density, which is now replaced by detection plus geometry and the ring map.
   - The real Qwen-VL (through the existing Ollama URL) is too slow for collision safety, at seconds per frame. If used, it belongs in **Ring 2 / mission level** (scene understanding, "is this a road or grass?"), never in the braking loop.

## 8. Run it

```bash
# Laptop + Wave Rover over USB (factory ESP32 firmware)
python python/waverover_bridge.py --board esp32

# Raspberry Pi on the rover, with LiDAR and GPS; open http://<pi-ip>:8081/
python python/waverover_bridge.py --board esp32 --port /dev/serial0 \
       --lidar /dev/ttyUSB1 --lidar-type ld19 --gps /dev/ttyACM0 --cam-height 0.15

# HTTPS for phone GPS on the LAN (cert from e.g. `mkcert <pi-ip>`)
python python/waverover_bridge.py --cert cert.pem --key key.pem
```

**API** (all under the bridge, default `:8081`):

| Method | Endpoints |
|---|---|
| GET | `/api/adas/state`, `/api/map/rings`, `/api/nav/state`, `/api/memory/tiles`, `/api/memory/export?key=…`, `/api/bridge/info` |
| POST | `/api/adas/config`, `/api/nav/mission`, `/api/nav/start`, `/api/nav/stop`, `/api/nav/gps`, `/api/nav/compass`, `/api/memory/import`, `/api/memory/forget`, `/api/memory/config` |

## 9. Known limits (honest)

- **Odometry:** without wheel encoders, odometry is integrated from the *executed* commands, so drift grows with distance. GPS and place-memory alignment depend on it between fixes. Encoder or IMU fusion is the next step.
- **Monocular range:** camera range assumes flat ground and a known camera height. Calibrate `--cam-height`, `--cam-hfov` and `--cam-pitch` for your mount.
- **Rear blind spot:** reversing is only checked against what the sensors have seen. A front-only camera can't see behind.
- **Not road-certified:** this is a research and education system, not a certified automotive ADAS.
