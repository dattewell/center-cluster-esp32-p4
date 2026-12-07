#include "cpu_stats.h"
#include "demo.h"
#include "ui.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/idf_additions.h"
#include "esp_timer.h"

// Real per-core CPU load. LVGL's own perf-monitor overlay (LV_USE_PERF_MONITOR
// in lv_conf.h) only measures lv_timer_handler()'s own busy/idle time - i.e.
// taskLVGL alone, which is now pinned to core 0 - so it says nothing about
// core 1, where gps_task/afr_task/adc_task/demo_task/save_miles_task/
// debug_log_writer_task all run. This reads FreeRTOS's own per-core idle-task
// run-time counters instead (needs CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS +
// CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER, both already on in
// sdkconfig.defaults) for an independent, genuine reading of each core.
static lv_obj_t *s_cpu_label = NULL;

static void cpu_stats_timer_cb(lv_timer_t *timer) {
    LV_UNUSED(timer);
    static uint32_t prev_idle0, prev_idle1;
    static int64_t prev_time_us;
    static bool first_call = true;

    uint32_t idle0 = ulTaskGetIdleRunTimeCounterForCore(0);
    uint32_t idle1 = ulTaskGetIdleRunTimeCounterForCore(1);
    int64_t now_us = esp_timer_get_time();

    if (first_call) {
        prev_idle0 = idle0;
        prev_idle1 = idle1;
        prev_time_us = now_us;
        first_call = false;
        return;
    }

    int64_t elapsed_us = now_us - prev_time_us;
    if (elapsed_us <= 0) return;

    // Unsigned subtraction wraps correctly even across the u32 counter's
    // overflow (CONFIG_FREERTOS_RUN_TIME_COUNTER_TYPE_U32), same as the RPM
    // pcnt/tick-delta pattern used elsewhere.
    uint32_t delta_idle0 = idle0 - prev_idle0;
    uint32_t delta_idle1 = idle1 - prev_idle1;
    prev_idle0 = idle0;
    prev_idle1 = idle1;
    prev_time_us = now_us;

    int idle0_pct = (int)((uint64_t)delta_idle0 * 100 / (uint64_t)elapsed_us);
    int idle1_pct = (int)((uint64_t)delta_idle1 * 100 / (uint64_t)elapsed_us);
    int cpu0_pct = LV_CLAMP(0, 100 - idle0_pct, 100);
    int cpu1_pct = LV_CLAMP(0, 100 - idle1_pct, 100);

    lv_label_set_text_fmt(s_cpu_label, "C0 %d%%  C1 %d%%", cpu0_pct, cpu1_pct);
}

// Built on lv_layer_top() (see demo_badge_init()) so it shows over every
// screen. Top-mid, directly below the DEMO badge (which only occupies that
// spot when g_demo_mode is on) and clear of LVGL's own FPS/CPU overlay
// (bottom-mid).
void cpu_stats_init(void) {
    s_cpu_label = lv_label_create(lv_layer_top());
    lv_obj_set_style_bg_color(s_cpu_label, lv_color_hex(0x000000), LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_bg_opa(s_cpu_label, 140, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(s_cpu_label, lv_color_hex(0x00FF00), LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_text_font(s_cpu_label, &lv_font_montserrat_14, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_pad_hor(s_cpu_label, 6, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_style_pad_ver(s_cpu_label, 2, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_label_set_text(s_cpu_label, "C0 --%  C1 --%");
    // Anchored to the (fixed-position, independently hidden/shown) DEMO
    // badge rather than the layer directly, so the two never overlap
    // whether or not g_demo_mode is currently on.
    lv_obj_align_to(s_cpu_label, demo_badge_widget(), LV_ALIGN_OUT_BOTTOM_MID, 0, 4);
    lv_timer_create(cpu_stats_timer_cb, 1000, NULL);
}

void cpu_stats_set_visible(bool visible) {
    if (s_cpu_label) lv_obj_set_hidden(s_cpu_label, !visible);
}
