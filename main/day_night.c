// Day/night colouring for the RPMAFR screen - see day_night.h.

#include "day_night.h"
#include "headlights.h"
#include "lvgl.h"
#include "ui.h"
#include "esp_log.h"

static const char *TAG = "DAY_NIGHT";

#define DAY_BG_COLOR       0xF0DCA8   // cream
#define DAY_TEXT_COLOR     0x391F0F   // dark brown: values and line art
#define DAY_CAPTION_COLOR  0x8B6B4A   // lighter brown: "AFR", "KM/H", degree sign

// Value labels (SquareLine: cream F2E6B0) and captions (SquareLine: grey
// B5B5B5). Their night colours are read from the widgets at init, so a
// change in SquareLine carries through without touching this file.
#define N_VALUES    4
#define N_CAPTIONS  3
static lv_obj_t *s_values[N_VALUES];
static lv_obj_t *s_captions[N_CAPTIONS];
static lv_color_t s_night_value_color[N_VALUES];
static lv_color_t s_night_caption_color[N_CAPTIONS];
static lv_color_t s_night_bg_color;

// Starts true to match headlights.c, which starts in day mode (headlights
// off) until the first debounced reading says otherwise.
static bool s_is_day = true;
static bool s_applied = false;

bool day_night_is_day(void) {
    return s_is_day;
}

void day_night_init(void) {
    lv_obj_t *values[N_VALUES]     = { ui_AfrV2, ui_SpeedV2, ui_TimeV2, ui_TempV2 };
    lv_obj_t *captions[N_CAPTIONS] = { ui_SpeedType, ui_AFRLabel, ui_deg };
    for (int i = 0; i < N_VALUES; i++) {
        s_values[i] = values[i];
        s_night_value_color[i] = lv_obj_get_style_text_color(values[i], LV_PART_MAIN);
    }
    for (int i = 0; i < N_CAPTIONS; i++) {
        s_captions[i] = captions[i];
        s_night_caption_color[i] = lv_obj_get_style_text_color(captions[i], LV_PART_MAIN);
    }
    s_night_bg_color = lv_obj_get_style_bg_color(ui_RPMAFR, LV_PART_MAIN);
}

// Tints a single-colour image (line art on transparent) to `color`, or
// restores its own colours when `tint` is false.
static void tint_image(lv_obj_t *img, bool tint, lv_color_t color) {
    lv_obj_set_style_image_recolor(img, color, LV_PART_MAIN);
    lv_obj_set_style_image_recolor_opa(img, tint ? LV_OPA_COVER : LV_OPA_TRANSP, LV_PART_MAIN);
}

static void apply(bool day) {
    const lv_style_selector_t sel = LV_PART_MAIN | LV_STATE_DEFAULT;

    lv_obj_set_style_bg_color(ui_RPMAFR, day ? lv_color_hex(DAY_BG_COLOR) : s_night_bg_color, sel);
    for (int i = 0; i < N_VALUES; i++) {
        lv_obj_set_style_text_color(s_values[i],
            day ? lv_color_hex(DAY_TEXT_COLOR) : s_night_value_color[i], sel);
    }
    for (int i = 0; i < N_CAPTIONS; i++) {
        lv_obj_set_style_text_color(s_captions[i],
            day ? lv_color_hex(DAY_CAPTION_COLOR) : s_night_caption_color[i], sel);
    }
    // The tach scale has its own artwork for each palette (SquareLine:
    // TachScaleDay / TachScaleNight, same position) - show one, hide the other.
    lv_obj_set_hidden(ui_TachScaleDay, !day);
    lv_obj_set_hidden(ui_TachScaleNight, day);
    // The thermometer icon has one image, tinted brown for day.
    tint_image(ui_TempOulineDM, day, lv_color_hex(DAY_TEXT_COLOR));

    ESP_LOGI(TAG, "RPMAFR palette -> %s", day ? "day" : "night");
}

void day_night_update(void) {
    bool day = !headlights_on();
    if (s_applied && day == s_is_day) return;
    s_is_day = day;
    s_applied = true;
    apply(day);
}
