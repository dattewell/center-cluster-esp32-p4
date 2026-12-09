#pragma once

// Wi-Fi file server: download the SD card's files from a phone or laptop
// without pulling the card.
//
// Turn it on with the Wi-Fi switch on the Settings screen. The dash then runs
// its own Wi-Fi network: join it, and open http://192.168.4.1 in a browser.
// It's off at every boot.
//
// The Wi-Fi radio is on the module's ESP32-C6, which the P4 drives over SDIO
// (esp_hosted / esp_wifi_remote).

#define WIFI_FILES_SSID      "MMdash"
#define WIFI_FILES_PASSWORD  "dashrpm1"   // WPA2: at least 8 characters

// Wires up the Settings3 screen's Wi-Fi switch and status line (ui_WifiSwitch,
// ui_WifiStatus, made in SquareLine). Call with the LVGL lock held, after ui_init().
void wifi_files_ui_init(void);
