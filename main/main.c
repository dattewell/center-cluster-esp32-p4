#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_err.h"
#include "bsp/esp-bsp.h"
#include "bsp/display.h"
#include "bsp_board_extra.h"
#include "lvgl.h"
#include "ui.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "gps_wrapper.h"
#include <time.h>

#include "build_config.h"
#include "shared_state.h"
#include "gauge_ui.h"
#include "afr.h"
#include "gps.h"
#include "sensors.h"
#include "speedo.h"
#include "brightness.h"
#include "demo.h"
#include "ui_state.h"
#include "cpu_stats.h"
#include "debug_log.h"
#include "odometer/odometer.h"

// Application entry point and orchestration only - each subsystem lives in
// its own module (shared_state/gauge_ui/afr/gps/sensors/speedo/brightness/
// demo/ui_state/cpu_stats/debug_log); this file wires them together and
// owns app_main()'s boot sequence plus the one 10ms timer (gauge_timer)
// that ties their outputs to the screen each tick.

static const char *TAG_SDCARD = "SDCARD";

// Shared UART setup for the two gauge transmit ports and the GPS receive
// port.  Unused pins are passed as UART_PIN_NO_CHANGE.
static void uart_init(uart_port_t uart_num, int txPin, int rxPin, int bufSize, int baud) {
    uart_config_t cfg = {
        .baud_rate = baud,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };

    ESP_ERROR_CHECK(uart_driver_install(
        uart_num,
        bufSize,   // RX buffer
        0,         // TX buffer
        0,
        NULL,
        0
    ));

    ESP_ERROR_CHECK(uart_param_config(uart_num, &cfg));

    ESP_ERROR_CHECK(uart_set_pin(
        uart_num,
        txPin,
        rxPin,
        UART_PIN_NO_CHANGE,
        UART_PIN_NO_CHANGE
    ));
}

void gauge_timer(lv_timer_t * t) {
    // UI-only timer.  Sensor tasks update shared state; this timer formats the
    // values for LVGL and smooths visual movement such as the RPM arc.

    //update ODOMETER
    int miles = odometer_get_miles();
    update_odometer(miles);

    // update brightness (headlight sense)
    update_brightness();

    gauge_data_t gd = gauge_data_snapshot();

    // update AFR
    afr_temp_state_t afr_state = afr_classify_temp(gd.afr_temp_c);
    update_afr(gd.afr, afr_state);
    update_afr_status(gd.afr_temp_c, afr_state);

    //update temp
    update_water_temp(gd.water_temp_c, gd.water_temp_valid);

    //update speed
    update_speedo(gd.speed_mph, g_demo_mode ? true : gps_has_fix());

    //update RPM
    update_rpm(gd.rpm);

    //update GPS time
    update_gps_time_display();
}

void app_main(void) {
    // CLAUDE.md Sec.11 step 1: AFR heater IN (GPIO51) and PROFET DEN (GPIO49)
    // are driven LOW before anything else. Level is written before the pin
    // is switched to an output, so a HIGH latched in the output register
    // from before a soft reset can never be driven onto the pin, even
    // briefly. Both stay low until update_afr_power_gate() raises them.
    gpio_set_level(AFR_ENABLE_GPIO, 0);
    gpio_set_direction(AFR_ENABLE_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(AFR_DEN_GPIO, 0);
    gpio_set_direction(AFR_DEN_GPIO, GPIO_MODE_OUTPUT);

    // Then: display/LVGL, hardware inputs, persistent odometer state, UI
    // construction, UARTs, and finally the data-source tasks.
    setenv("TZ", NZ_TZ, 1);
    tzset();

    // Waveshare BSP 3.x drives LVGL through esp_lvgl_adapter (not
    // esp_lvgl_port, which BSP 0.0.1 used). Same settings as the BSP's own
    // bsp_display_start(), except the LVGL task is pinned to core 0 alongside
    // app_main (fixed there by CONFIG_ESP_MAIN_TASK_AFFINITY=0x0) instead of
    // floating (-1, the default). That keeps core 1 free for the
    // UART/ADC/sensor tasks below.
    //
    // TRIPLE_FULL, not the BSP default TRIPLE_PARTIAL: PARTIAL needs an extra
    // 80 KB draw buffer in internal RAM, which isn't there (LVGL's 200 KB
    // pool + IRAM fast-mem use it) - boot-looped with "alloc partial draw
    // buffer 80000 bytes failed". FULL renders straight into the 3 PSRAM
    // panel frame buffers (CONFIG_BSP_LCD_DPI_BUFFER_NUMS=3), no extra buffer.
    bsp_display_cfg_t cfg = {
        .lv_adapter_cfg = ESP_LV_ADAPTER_DEFAULT_CONFIG(),
        .rotation = ESP_LV_ADAPTER_ROTATE_0,
        .tear_avoid_mode = ESP_LV_ADAPTER_TEAR_AVOID_MODE_TRIPLE_FULL,
        .touch_flags = { .swap_xy = 0, .mirror_x = 0, .mirror_y = 0 },
    };
    cfg.lv_adapter_cfg.task_core_id = 0;
    if (bsp_display_start_with_config(&cfg) == NULL) {
        ESP_LOGE(TAG_SDCARD, "Display/LVGL init failed - halting boot here rather than "
                 "running UI code against a display that doesn't exist");
        return;
    }

    // bsp_display_backlight_off() is just bsp_display_brightness_set(0) - the
    // same call update_brightness() (via gauge_timer, created below) also
    // makes. Setting it here, before gauge_timer exists, means there's only
    // ever one writer to brightness at a time: 0% now to hide any initial
    // garbage frame, then update_brightness() takes over completely once it
    // starts ticking and brings it up to the correct day/night level itself.
    bsp_display_backlight_off();
    vTaskDelay(pdMS_TO_TICKS(100));

    adc_global_init();
    odometer_init();

    // SD card is best-effort - no card-detect pin, so a failed mount (no card,
    // or a card fault) just means the two features below silently don't run.
    #if SD_FEATURES_ENABLED
        {
            esp_err_t sd_err = bsp_sdcard_mount();
            if (sd_err == ESP_OK) {
                relay_coredump_to_sd();
                #if ENABLE_LOGS
                    debug_log_to_sd_init();
                #endif
            } else {
                ESP_LOGW(TAG_SDCARD, "Mount failed (%s) - no card, wrong format, or card fault. "
                         "Crash-dump relay and debug log-to-SD won't run this boot. "
                         "Card must be FAT32/exFAT with an MBR partition table (not GPT).",
                         esp_err_to_name(sd_err));
            }
        }
    #endif

    // Headlight sense input - open-collector opto with an external pull-up
    // already on board (R18), so this internal one is redundant when the
    // carrier board is connected. It matters on the bench with the carrier
    // board unplugged: without it GPIO50 floats and can read LOW, which looks
    // like "headlights on" and forces night brightness during dev/debug.
    gpio_set_direction(HEADLIGHT_GPIO, GPIO_MODE_INPUT);
    gpio_set_pull_mode(HEADLIGHT_GPIO, GPIO_PULLUP_ONLY);

    rpm_pcnt_init();

    // taskLVGL (started inside bsp_display_start_with_config() above) can
    // already be actively rendering by this point - LVGL is not thread-safe,
    // and every call from here through the last lv_timer_create() below is
    // an LVGL API call made from this (main) task, not taskLVGL. Without
    // this lock, that's a genuine data race: confirmed on the bench as a
    // permanent hang in lv_inv_area() (lv_refr.c's own
    // LV_ASSERT_MSG(!disp->rendering_in_progress, ...) tripping into
    // LV_ASSERT_HANDLER's while(1)) once boot timing happened to line up
    // badly enough to actually hit the window.
    //
    // The timeout must be -1 (wait forever), NOT 0: since BSP 3.x this goes
    // to esp_lv_adapter_lock(), where 0 means "don't wait" - it would return
    // ESP_ERR_TIMEOUT whenever taskLVGL happened to hold the lock and carry on
    // unlocked, silently reintroducing the race above. (BSP 0.0.1's
    // lvgl_port_lock treated 0 as wait-forever.) Recursive mutex, so it's safe
    // if something already holds it.
    ESP_ERROR_CHECK(bsp_display_lock((uint32_t)-1));

    ui_init();
    demo_badge_init();
    cpu_stats_init();
    ui_state_init();
    brightness_prefs_load();
    brightness_ui_init();
    ui_state_wire_screen_events();
    demo_ui_wire_events();

    lv_timer_create(gauge_timer, 10, NULL);
    lv_timer_create(boot_to_last_screen_cb, 2000, NULL);

    bsp_display_unlock();


    // Core 1 is otherwise idle (app_main and taskLVGL are both pinned to
    // core 0 - see cfg.lv_adapter_cfg.task_core_id above), so the
    // UART/ADC/NVS-write tasks below run there instead of contending with
    // rendering for core 0's cycles.
    xTaskCreatePinnedToCore(save_miles_task, "save_miles_task", 4096, NULL, 4, NULL, 1);

    // All four always run now - g_demo_mode (runtime, via ui_DemoSwitch) picks
    // which one's writes actually reach the shared gauge data, not which
    // tasks exist. See adc_task/gps_task/afr_task/demo_task for the
    // per-field gating.
    xTaskCreatePinnedToCore(demo_task, "demo_task", 4096, NULL, 5, NULL, 1);

    xTaskCreatePinnedToCore(adc_task, "adc_task", 4096, NULL, 5, NULL, 1);

    uart_init(GPS_UART_NUM, GPS_TX_PIN, GPS_RX_PIN, (GPS_BUF_SIZE*2), GPS_BAUD_RATE);
    gps_ubx_query_chip_info(GPS_UART_NUM);
    xTaskCreatePinnedToCore(gps_task, "gps_task", 4096, NULL, 5, NULL, 1);

    uart_init(AFR_UART_NUM, AFR_TX_PIN, AFR_RX_PIN, 256, AFR_BAUD_RATE);
    xTaskCreatePinnedToCore(afr_task, "afr_task", 4096, NULL, 5, NULL, 1);
}
