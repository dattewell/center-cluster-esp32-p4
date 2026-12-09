// AFR gauge on the RPMAFR screen: the value, the mixture-quality dot and the
// sensor-temperature status word. The only thing it asks afr.c is
// afr_link_up(); all Spartan protocol work stays there.
// Called from gauge_timer on the LVGL task.
#include "afr_display.h"
#include "afr.h"
#include "gauge_ui.h"
#include "day_night.h"
#include "ui.h"
#include "esp_log.h"
#include <string.h>
#include <stdio.h>
#include "debug_level.h"

static const char *TAG_AFR = "AFR_SENSOR";

#define AFR_STATUS_COLOR_GOOD    0x14A604
#define AFR_STATUS_COLOR_BAD     0xF80303
#define AFR_STATUS_COLOR_WARNING 0xE0954B
#define AFR_STATUS_COLOR_COLD    0x1E88E5
// The orange above is too faint on the day palette's cream background
// (day_night.h), so the status text uses this instead in day mode.
#define AFR_STATUS_COLOR_WARNING_DAY 0xB06010

static const char *afr_temp_state_word(afr_temp_state_t state) {
    switch (state) {
        case AFR_TEMP_STATE_COLD:        return "Cold";
        case AFR_TEMP_STATE_HEATING:      return "Heating";
        case AFR_TEMP_STATE_OPERATING:    return "Operating";
        case AFR_TEMP_STATE_WARNING_HOT:  return "Warning Hot";
        default:                          return "Too Hot";
    }
}

static uint32_t afr_temp_state_color(afr_temp_state_t state) {
    switch (state) {
        case AFR_TEMP_STATE_OPERATING:   return AFR_STATUS_COLOR_GOOD;
        case AFR_TEMP_STATE_WARNING_HOT:
        case AFR_TEMP_STATE_HEATING:
            return day_night_is_day() ? AFR_STATUS_COLOR_WARNING_DAY : AFR_STATUS_COLOR_WARNING;
        case AFR_TEMP_STATE_COLD:        return AFR_STATUS_COLOR_COLD;
        default:                         return AFR_STATUS_COLOR_BAD;  // Too Hot
    }
}

// Mixture-quality bands for ui_AFRDoT (green/orange/red indicator dot) -
// distinct from the AFR_TEMP_* constants above, which classify the LSU
// sensor's own heater temperature, not the AFR reading itself. Centered on
// stoichiometric petrol (14.7, CLAUDE.md Sec.7): a bit rich-to-lean of that
// is fine for a road-driven car, wider excursions either way are worth
// noticing (getting rich/lean) or a real concern (fouling risk if very
// rich, detonation/engine damage risk if very lean).
#define AFR_GOOD_LOW    13.0f
#define AFR_GOOD_HIGH   15.5f
#define AFR_BAD_LOW     12.0f
#define AFR_BAD_HIGH    16.5f

typedef enum {
    AFR_QUALITY_GOOD,
    AFR_QUALITY_POOR,
    AFR_QUALITY_BAD,
} afr_quality_t;

static afr_quality_t afr_classify_quality(float afr) {
    if (afr >= AFR_GOOD_LOW && afr <= AFR_GOOD_HIGH) return AFR_QUALITY_GOOD;
    if (afr < AFR_BAD_LOW || afr > AFR_BAD_HIGH) return AFR_QUALITY_BAD;
    return AFR_QUALITY_POOR;
}

static uint32_t afr_quality_color(afr_quality_t q) {
    switch (q) {
        case AFR_QUALITY_GOOD: return AFR_STATUS_COLOR_GOOD;
        case AFR_QUALITY_BAD:  return AFR_STATUS_COLOR_BAD;
        default:                return AFR_STATUS_COLOR_WARNING;
    }
}

// Shows or hides the AFR value, status and "AFR" label together.
static void set_afr_widgets_visible(bool visible) {
    static int last = -1;
    if ((int)visible == last) return;
    last = (int)visible;
    lv_obj_set_hidden(ui_AfrV2, !visible);
    lv_obj_set_hidden(ui_AFRStatus, !visible);
    lv_obj_set_hidden(ui_AFRLabel, !visible);
    ESP_LOGI(TAG_AFR, "AFR link %s", visible ? "up - showing AFR" : "down - hiding AFR");
}

void update_afr(float new_value, afr_temp_state_t afr_state) {
    // Tracks the dot's own last-applied color separately from the value
    // label's text dedup, since AFR_QUALITY_* is a different concern (mixture
    // quality) computed from the same value - avoids calling
    // lv_obj_set_style_bg_color() every 10ms tick when the band hasn't
    // actually changed.
    static int last_quality = -1;

    bool comms_ok = afr_link_up();
    set_afr_widgets_visible(comms_ok);
    if (!comms_ok) {
        lv_obj_set_hidden(ui_AFRDoT, true);
        last_quality = -1;
        return;
    }

    if (afr_state != AFR_TEMP_STATE_OPERATING && afr_state != AFR_TEMP_STATE_WARNING_HOT) {
        set_label_if_changed(ui_AfrV2, "");
        lv_obj_set_hidden(ui_AFRDoT, true);
        last_quality = -1;
        return;
    }

    char buf[12];
    snprintf(buf, sizeof(buf), "%.1f", new_value);
    if (set_label_if_changed(ui_AfrV2, buf)) {
        LOG_NOISY("AFR", "value=%.1f", new_value);
    }

    lv_obj_set_hidden(ui_AFRDoT, false);
    afr_quality_t quality = afr_classify_quality(new_value);
    if ((int)quality != last_quality) {
        lv_obj_set_style_bg_color(ui_AFRDoT, lv_color_hex(afr_quality_color(quality)), LV_PART_MAIN | LV_STATE_DEFAULT);
        last_quality = (int)quality;
    }
}

// ui_AFRStatus: one word per band, colored to match (Cold blue, Heating and
// Warning Hot orange, Too Hot red) - blank during normal Operating range or
// when force_blank is set. Keeps its own text-dedup cache as a local static.
static void update_afr_status_label(afr_temp_state_t state, bool force_blank) {
    static char last_status_text[24] = "";
    static bool last_day = false;

    char status_text[24];
    if (force_blank || state == AFR_TEMP_STATE_OPERATING) {
        status_text[0] = '\0';
    } else {
        snprintf(status_text, sizeof(status_text), "%s", afr_temp_state_word(state));
    }
    // Also redraw when day/night flips, so the colour follows the palette.
    bool day = day_night_is_day();
    if (strcmp(status_text, last_status_text) != 0 || day != last_day) {
        last_day = day;
        lv_label_set_text(ui_AFRStatus, status_text);
        if (!force_blank) {
            lv_obj_set_style_text_color(ui_AFRStatus, lv_color_hex(afr_temp_state_color(state)), LV_PART_MAIN | LV_STATE_DEFAULT);
        }
        strncpy(last_status_text, status_text, sizeof(last_status_text) - 1);
        last_status_text[sizeof(last_status_text) - 1] = '\0';
    }
}

// Drives the AFR sensor-temperature status label (above). Blanked while the
// AFR link is down (afr_link_up() - update_afr() hides the label itself),
// so stale text never reappears when the link comes back. Takes the already-classified state
// (see gauge_timer) since update_afr() needs the same classification - no
// need to derive it twice per tick.
void update_afr_status(float temp_c, afr_temp_state_t state) {
    static afr_temp_state_t last_state = (afr_temp_state_t)-1;
    // Starts true so the very first call (link still down at boot) forces an
    // initial blank, clearing SquareLine's design-time
    // placeholder text ("Heating") instead of leaving it on-screen until the
    // sensor happens to cycle enabled->disabled once.
    static bool was_enabled = true;

    bool comms_ok = afr_link_up();
    if (valid_state_dropped(&was_enabled, comms_ok)) {
        update_afr_status_label(state, true);
        last_state = (afr_temp_state_t)-1;
    }
    if (!comms_ok) return;

    if (state != last_state) {
        ESP_LOGI(TAG_AFR, "temp state %d -> %d (%.0fC)", last_state, state, temp_c);
    }
    last_state = state;

    update_afr_status_label(state, false);
}
