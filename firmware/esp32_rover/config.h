// =============================================================================
//  Foveated ESP32 Rover - user configuration
//  Edit ONLY this file for Wi-Fi, pins and calibration.
//  Board: ESP32 DevKit V1 / ESP32-WROOM-32  (FQBN esp32:esp32:esp32)
// =============================================================================
#pragma once

// ---------------------------------------------------------------- Wi-Fi ----
// Station mode: the rover joins your home / phone-hotspot network.
// Leave WIFI_SSID empty ("") to always start the rover's own access point.
// Credentials saved over USB serial ({"cmd":"wifi",...}) override these.
#define WIFI_SSID          ""
#define WIFI_PASSWORD      ""
#define WIFI_CONNECT_TIMEOUT_MS  12000UL   // give up on STA at boot after this

// Fallback access point (used when STA fails at boot or SSID is empty).
#define AP_SSID            "Foveated-Rover"
#define AP_PASSWORD        "rover1234"     // >= 8 chars (WPA2)
#define AP_CHANNEL         6

// If an established STA link stays down this long, ALSO open the fallback AP
// (STA keeps retrying; AP closes again once STA is back). 0 = never.
#define STA_LOST_AP_FALLBACK_MS  30000UL

#define HOSTNAME           "foveated-rover"   // -> http://foveated-rover.local/
#define OTA_PASSWORD       ""                 // "" = no password for ArduinoOTA

// --------------------------------------------------------- Motor driver ----
// Choose exactly ONE driver.
#define MOTOR_DRIVER_TB6612   1
#define MOTOR_DRIVER_L298N    0

// Left motor  (TB6612: AIN1/AIN2/PWMA,  L298N: IN1/IN2/ENA)
#define PIN_LEFT_IN1     26
#define PIN_LEFT_IN2     27
#define PIN_LEFT_PWM     25
// Right motor (TB6612: BIN1/BIN2/PWMB,  L298N: IN3/IN4/ENB)
#define PIN_RIGHT_IN1    32
#define PIN_RIGHT_IN2    33
#define PIN_RIGHT_PWM    13
// TB6612 standby pin (ignored for L298N). -1 if STBY is tied to 3.3 V.
#define PIN_MOTOR_STBY    4

#define MOTOR_PWM_FREQ_HZ   20000   // 20 kHz = inaudible. (L298N: 1000-2000 often works better)
#define MOTOR_PWM_RES_BITS  10      // 10-bit -> duty 0..1023
#define MOTOR_MAX_DUTY      1.00f   // 0..1, caps top speed (e.g. 0.8 for 7.4 V on 6 V motors)
#define MOTOR_DEADBAND      0.04f   // |cmd| below this -> 0
#define MOTOR_BRAKE_ON_STOP 1       // 1 = short-brake on stop, 0 = coast
#define LEFT_MOTOR_INVERT   0       // set 1 if the left wheel spins backwards
#define RIGHT_MOTOR_INVERT  0       // set 1 if the right wheel spins backwards

// ---------------------------------------------------------------- Safety ----
#define DEADMAN_MS              600UL   // no drive cmd for this long -> stop
#define LOW_BATT_CUTOFF_V       6.4f    // 2S Li-ion: 3.2 V/cell
#define LOW_BATT_HOLD_MS        3000UL  // must stay below cutoff this long
#define LOW_BATT_RECOVER_V      0.3f    // hysteresis: clears above cutoff + this
#define BATT_PRESENT_MIN_V      1.0f    // below this = no battery sensed (USB bench) -> cutoff ignored

// -------------------------------------------------------------- Sensors ----
// HC-SR04 ultrasonic. ECHO is 5 V -> use a 1k/2k divider to 3.3 V! -1 disables.
#define PIN_US_TRIG       5
#define PIN_US_ECHO      18
#define US_PERIOD_MS     60UL     // ping at most every 60 ms
#define US_TIMEOUT_US 25000UL     // no echo within 25 ms -> -1

// Single-channel wheel encoders (GPIO 34/35 are input-only: add 10k pull-ups
// to 3.3 V). -1 disables.
#define PIN_ENC_LEFT     35
#define PIN_ENC_RIGHT    34
#define ENC_TICKS_PER_REV  20      // ticks per WHEEL revolution (after gearbox)
#define WHEEL_DIAMETER_M   0.065f
#define TRACK_WIDTH_M      0.15f   // distance between left/right wheel centres

// Battery sense: battery+ -> R1 -> GPIO36 -> R2 -> GND.  -1 disables.
#define PIN_BATT_ADC     36
#define BATT_R1_OHMS     100000.0f   // top resistor
#define BATT_R2_OHMS      33000.0f   // bottom resistor
#define BATT_CAL          1.000f     // fine-tune: multimeter_V / reported_V

// Status LED (on-board blue LED on most DevKit V1 boards). -1 disables.
#define PIN_STATUS_LED    2

// --------------------------------------------------------------- Serial ----
#define SERIAL_BAUD          115200
#define SERIAL_STATUS_MS     250UL    // status JSON line period on USB serial
