// Headlight sense (GPIO50) - see headlights.h.

#include "headlights.h"
#include "pins.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "HEADLIGHTS";

// A bad earth or a flash-to-pass must not flicker the display, so a change
// only counts once the pin has held steady this long.
#define HEADLIGHT_DEBOUNCE_MS  300

// Written and read only on the LVGL task (gauge_timer, slider callbacks).
static bool s_on = false;

void headlights_init(void) {
    // Open-collector opto with an external pull-up already on board (R18),
    // so this internal one is redundant when the carrier board is connected.
    // It matters on the bench with the carrier board unplugged: without it
    // GPIO50 floats and can read LOW, which looks like "headlights on" and
    // forces night mode during dev/debug.
    gpio_set_direction(HEADLIGHT_GPIO, GPIO_MODE_INPUT);
    gpio_set_pull_mode(HEADLIGHT_GPIO, GPIO_PULLUP_ONLY);
}

void headlights_update(void) {
    static bool raw_last = false;
    static int64_t steady_since_ms = 0;

    int64_t now_ms = esp_timer_get_time() / 1000;
    bool raw_on = (gpio_get_level(HEADLIGHT_GPIO) == 0);   // active LOW

    if (raw_on != raw_last) {
        raw_last = raw_on;
        steady_since_ms = now_ms;
    }
    if (raw_on != s_on && (now_ms - steady_since_ms) >= HEADLIGHT_DEBOUNCE_MS) {
        s_on = raw_on;
        ESP_LOGI(TAG, "headlights %s", s_on ? "on" : "off");
    }
}

bool headlights_on(void) {
    return s_on;
}
