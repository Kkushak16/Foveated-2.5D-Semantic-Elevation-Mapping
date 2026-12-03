// =============================================================================
//  Foveated ESP32 Rover - user configuration
//  Edit ONLY this file for Wi-Fi, pins and calibration.
//  Boards: ESP32 DevKit V1 / ESP32-WROOM-32  (FQBN esp32:esp32:esp32)
//          ESP32-C3 DevKit (CP2102 USB)     (FQBN esp32:esp32:esp32c3)
//  The pin map below is picked automatically for the chip you compile for.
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

#if defined(CONFIG_IDF_TARGET_ESP32C3)
// ---------------------------------------------- ESP32-C3 pin map ----------
// The C3 only has GPIO 0-21. Avoided: 2 and 9 (boot-mode straps), 18/19 (USB),
// 20/21 (UART0 to the CP2102 = the USB serial you flash and debug with).
// GPIO 8 is a boot strap too but is only sampled in download mode, so it is
// safe as an OUTPUT (ultrasonic trigger). Tie TB6612 STBY to 3.3 V on the C3.
#define PIN_LEFT_IN1      6
#define PIN_LEFT_IN2      7
#define PIN_LEFT_PWM      5
#define PIN_RIGHT_IN1    10
#define PIN_RIGHT_IN2     4
#define PIN_RIGHT_PWM     3
#define PIN_MOTOR_STBY   -1   // wire STBY to 3.3 V
#define PIN_US_TRIG       8
#define PIN_US_ECHO       1   // through a 1k/2k divider (HC-SR04 echo is 5 V)
#define PIN_ENC_LEFT     -1   // not enough free pins on the C3 with all of the above
#define PIN_ENC_RIGHT    -1
#define PIN_BATT_ADC      0   // ADC1_CH0: battery+ -> 100k -> GPIO0 -> 33k -> GND
#define PIN_STATUS_LED   -1   // DevKitM-1 LED on GPIO8 is an addressable RGB LED
#else
// ---------------------------------------------- classic ESP32 pin map -----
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
#define PIN_US_TRIG       5
#define PIN_US_ECHO      18
#define PIN_ENC_LEFT     35   // 34/35 are input-only: add 10k pull-ups to 3.3 V
#define PIN_ENC_RIGHT    34
#define PIN_BATT_ADC     36   // battery+ -> R1 -> GPIO36 -> R2 -> GND
#define PIN_STATUS_LED    2
#endif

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
#define US_PERIOD_MS     60UL     // ping at most every 60 ms
#define US_TIMEOUT_US 25000UL     // no echo within 25 ms -> -1

// Single-channel wheel encoders (GPIO 34/35 are input-only: add 10k pull-ups
// to 3.3 V). -1 disables.
#define ENC_TICKS_PER_REV  20      // ticks per WHEEL revolution (after gearbox)
#define WHEEL_DIAMETER_M   0.065f
#define TRACK_WIDTH_M      0.15f   // distance between left/right wheel centres

// Battery sense divider (pin set in the chip map above). -1 pin disables.
#define BATT_R1_OHMS     100000.0f   // top resistor
#define BATT_R2_OHMS      33000.0f   // bottom resistor
#define BATT_CAL          1.000f     // fine-tune: multimeter_V / reported_V


// --------------------------------------------------------------- Serial ----
#define SERIAL_BAUD          115200
#define SERIAL_STATUS_MS     250UL    // status JSON line period on USB serial
