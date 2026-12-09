#include "gauge_ui.h"
#include <string.h>

void set_needle_rotation(lv_obj_t *needle, int16_t angle) {
    if (lv_obj_check_type(needle, &lv_image_class)) {
        lv_image_set_rotation(needle, angle);
    } else {
        lv_obj_set_style_transform_rotation(needle, angle, LV_PART_MAIN);
    }
}

bool set_label_if_changed(lv_obj_t *label, const char *text) {
    if (label == NULL || strcmp(lv_label_get_text(label), text) == 0) return false;
    lv_label_set_text(label, text);
    return true;
}

bool valid_state_dropped(bool *was_valid, bool is_valid_now) {
    bool dropped = !is_valid_now && *was_valid;
    *was_valid = is_valid_now;
    return dropped;
}
