#include "gauge_ui.h"
#include "build_config.h"
#include "esp_log.h"
#include <string.h>
#include <stdio.h>
#include "debug_level.h"

void set_needle_rotation(lv_obj_t *needle, int16_t angle) {
    if (lv_obj_check_type(needle, &lv_image_class)) {
        lv_image_set_rotation(needle, angle);
    } else {
        lv_obj_set_style_transform_rotation(needle, angle, LV_PART_MAIN);
    }
}

void update_gauge_channel(const gauge_channel_t *ch, float new_value, int16_t angle) {
    char buf[12];
    snprintf(buf, sizeof(buf), "%.*f", ch->decimals, new_value);

    // Only update text if changed
    const char *old_text = lv_label_get_text(ch->value_label);
    if (strcmp(old_text, buf) == 0) return;

    lv_label_set_text(ch->value_label, buf);
    if (ch->mirror_label) lv_label_set_text(ch->mirror_label, buf);

    if (angle > ch->angle_max) angle = ch->angle_max;
    if (angle < ch->angle_min) angle = ch->angle_min;
    #if ENABLE_LOGS
        LOG_NOISY(ch->log_tag, "value=%.1f angle=%d", new_value, angle);
    #endif

    set_needle_rotation(ch->needle, angle);
}

bool valid_state_dropped(bool *was_valid, bool is_valid_now) {
    bool dropped = !is_valid_now && *was_valid;
    *was_valid = is_valid_now;
    return dropped;
}
