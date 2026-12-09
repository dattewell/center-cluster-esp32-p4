// Applies UI_OFFSET_X/Y (ui_offset.h) to every SquareLine screen without
// touching the generated files in main/ui/.
//
// How: each screen's *direct* children get a translate_x/y style. Nested
// children move with their parents, so there's no recursion. Translate is
// added after alignment, so it works whatever alignment each object uses.
// Neither SquareLine nor this firmware uses translate anywhere else, so
// nothing overwrites it. If a SquareLine animation ever starts using
// translate, switch to lv_obj_get_x_aligned()/lv_obj_get_y_aligned() + offset.
//
// Objects on lv_layer_top() (demo badge, CPU stats) aren't on a screen, so
// they don't move.

#include "ui_offset.h"
#include "lvgl.h"
#include "ui/ui.h"

// SquareLine puts a screen's background picture on the screen itself
// (bg_image_src), not in a child, so translate can't move it, and LVGL has no
// style to offset a background image. Move it into a centred image child at
// the back of the screen instead, where the loop below shifts it like
// everything else. The screen's black bg_color still fills the uncovered edge.
static void background_to_child(lv_obj_t *scr) {
    const void *src = lv_obj_get_style_bg_image_src(scr, LV_PART_MAIN);
    if (src == NULL) return;

    lv_obj_t *bg = lv_image_create(scr);
    lv_image_set_src(bg, src);
    lv_obj_set_align(bg, LV_ALIGN_CENTER);   // same placement LVGL uses for bg images
    lv_obj_set_clickable(bg, false);         // touches/swipes still reach the screen
    lv_obj_move_to_index(bg, 0);             // draw behind every other child
    lv_obj_set_style_bg_image_src(scr, NULL, LV_PART_MAIN);
}

// Setting a translate style replaces the old value rather than adding to it,
// so a screen can never be shifted twice. Checking the first child just skips
// the redundant work on every later load.
static void offset_screen(lv_obj_t *scr) {
    if (scr == NULL) return;
    lv_obj_t *first = lv_obj_get_child(scr, 0);
    if (first != NULL &&
        lv_obj_get_style_translate_x(first, LV_PART_MAIN) == UI_OFFSET_X &&
        lv_obj_get_style_translate_y(first, LV_PART_MAIN) == UI_OFFSET_Y) {
        return;   // already offset
    }

    background_to_child(scr);
    uint32_t n = lv_obj_get_child_count(scr);
    for (uint32_t i = 0; i < n; i++) {
        lv_obj_t *child = lv_obj_get_child(scr, i);
        lv_obj_set_style_translate_x(child, UI_OFFSET_X, LV_PART_MAIN);
        lv_obj_set_style_translate_y(child, UI_OFFSET_Y, LV_PART_MAIN);
    }
}

// Safety net: today ui_init() builds every screen up front, but
// _ui_screen_change() creates a screen on demand if its pointer is NULL. A
// screen created that way, or deleted and rebuilt, gets offset as it loads.
static void screen_load_start_cb(lv_event_t *e) {
    offset_screen((lv_obj_t *)lv_event_get_param(e));
}

void ui_offset_init(void) {
    lv_obj_t *screens[] = {
        ui_BootScreen, ui_MainSpeedo, ui_RPMAFR, ui_SetOdo,
        ui_Settings1, ui_Settings2, ui_Settings3,
    };
    for (size_t i = 0; i < sizeof(screens) / sizeof(screens[0]); i++) {
        offset_screen(screens[i]);
    }

    lv_display_add_event_cb(lv_display_get_default(), screen_load_start_cb,
                            LV_EVENT_SCREEN_LOAD_START, NULL);
}
