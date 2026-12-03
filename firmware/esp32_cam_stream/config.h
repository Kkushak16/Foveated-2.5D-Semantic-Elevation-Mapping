// =============================================================================
//  Foveated ESP32-CAM stream - user configuration
//  Board: AI-Thinker ESP32-CAM (FQBN esp32:esp32:esp32cam, Partition "Huge APP")
// =============================================================================
#pragma once

// ---------------------------------------------------------------- Wi-Fi ----
// Use the SAME network as the rover. Empty SSID -> always start own AP.
// Credentials saved over serial ({"cmd":"wifi",...}) override these.
#define WIFI_SSID          ""
#define WIFI_PASSWORD      ""
#define WIFI_CONNECT_TIMEOUT_MS  12000UL

#define AP_SSID            "Foveated-Rover-Cam"
#define AP_PASSWORD        "rover1234"
#define AP_CHANNEL         11

#define HOSTNAME           "foveated-cam"      // -> http://foveated-cam.local/

// Wi-Fi transmit power, quarter-dBm (34 = 8.5 dBm ... 78 = 19.5 dBm). 0 = core default.
// Lower it if the stream crawls on a USB/FTDI-powered board. Changeable over serial:
// {"cmd":"txpower","qdbm":34}
#define CAM_WIFI_TX_QDBM   0

// --------------------------------------------------------------- Camera ----
// With PSRAM (all genuine AI-Thinker boards): these settings.
#define CAM_FRAMESIZE        FRAMESIZE_VGA     // 640x480
#define CAM_JPEG_QUALITY     12                // 0-63, lower = better/larger
#define CAM_FB_COUNT         1
// 0 = capture only when a frame is requested (no background capture competing with
//     Wi-Fi for the shared PSRAM bus); 1 = always keep the newest frame (lower latency).
#define CAM_GRAB_LATEST      0
// Without PSRAM (fallback):
#define CAM_FRAMESIZE_NOPSRAM    FRAMESIZE_QVGA   // 320x240
#define CAM_JPEG_QUALITY_NOPSRAM 15

#define CAM_XCLK_HZ          10000000          // 10 MHz: 20 MHz overflows the frame buffers (cam_hal FB-OVF) on core 3.x/4.x
#define CAM_VFLIP            0                 // set 1 if the image is upside-down
#define CAM_HMIRROR          0                 // set 1 if the image is mirrored

#define PIN_FLASH_LED        4                 // bright white LED, OFF at boot
#define PIN_STATUS_LED      33                 // small red LED on the back (active LOW)

#define HTTP_PORT            80
#define STREAM_PORT          81
