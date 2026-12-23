#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_system.h"
#include "esp_app_desc.h"
#include "bsp/esp-bsp.h"
#include "bsp/display.h"
#include "bsp_board_extra.h"
#include "voice_alert.h"
#include "lvgl.h"
#include "ui.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "gps_wrapper.h"

#include "build_config.h"
#include "pins.h"
#include "shared_state.h"
#include "gauge_ui.h"
#include "afr.h"
#include "afr_display.h"
#include "gps.h"
#include "gps_display.h"
#include "sensors.h"
#include "engine_display.h"
#include "speedo.h"
#include "headlights.h"
#include "brightness.h"
#include "ui_state.h"
#include "ui_offset.h"
#include "display_units.h"
#include "day_night.h"
#include "wifi_files.h"
#include "debug_level.h"
#include "timezone.h"
#include "odo_set.h"
#include "cpu_stats.h"
#include "debug_log.h"
#include "fuel_check.h"
#include "health.h"
#include "odometer/odometer.h"

// Application entry point.
//
// Each subsystem lives in its own file (afr.c, gps.c, sensors.c, speedo.c,
// brightness.c, ui_state.c, cpu_stats.c, debug_log.c, odometer.c).
// This file only does two things:
//   1. app_main()    - the boot sequence, at the bottom of this file. Read
//                      that first; it is a list of named steps.
//   2. gauge_timer() - runs every 10 ms and copies the latest sensor values
//                      onto the screen.
//
// How data flows while running:
//   sensor tasks (adc_task, gps_task, afr_task)  --write-->  shared_state.c
//   gauge_timer (here)                           --reads-->  shared_state.c
//                                                --draws-->  LVGL widgets

static const char *TAG_BOOT = "BOOT";

// Settings shared by every background task started in start_background_tasks().
#define TASK_STACK_BYTES 4096
#define TASK_PRIO_SENSOR 5   // adc / gps / afr
#define TASK_PRIO_SAVE   4   // odometer flash writes - slightly lower

#define GAUGE_REFRESH_MS       10     // how often gauge_timer() runs
#define BOOT_SCREEN_SHOW_MS    2000   // how long the boot screen stays up
#define AFR_UART_RX_BUF_BYTES  256

// Sets up one serial port (8 data bits, no parity, 1 stop bit, no flow
// control). Used for both the GPS and the AFR controller.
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

// Runs every GAUGE_REFRESH_MS on the LVGL task. It does no measuring itself:
// the sensor tasks keep the shared data up to date, and this copies one
// consistent snapshot of it onto the screen.
void gauge_timer(lv_timer_t * t) {
    health_lvgl_beat();     // proves the LVGL task (and the DSI link it waits on) is alive

    update_odometer(odometer_get_meters());

    // Headlights on = night: dimmer backlight and the RPMAFR night palette.
    headlights_update();    // debounced headlight state, used by the next two
    update_brightness();
    day_night_update();

    gauge_data_t gd = gauge_data_snapshot();

    // The AFR sensor's own temperature decides whether its reading can be
    // trusted yet, so it is worked out once and used by both AFR updates.
    afr_temp_state_t afr_state = afr_classify_temp(gd.afr_temp_c);
    update_afr(gd.afr, afr_state);
    update_afr_status(gd.afr_temp_c, afr_state);

    update_water_temp(gd.water_temp_c, gd.water_temp_valid);

    update_speedo(gd.speed_mph, gps_has_fix());

    update_rpm(gd.rpm);

    update_gps_time_display();
    update_gps_debug_label();
}

//------------------------------ boot steps ------------------------------//
// Each function below is one step of app_main(), in the order it is called.

// Makes sure the AFR sensor heater is OFF before anything else happens.
static void force_afr_heater_off(void) {
    // CLAUDE.md Sec.11 step 1: AFR heater IN (GPIO51) and PROFET DEN (GPIO49)
    // are driven LOW before anything else. Level is written before the pin
    // is switched to an output, so a HIGH latched in the output register
    // from before a soft reset can never be driven onto the pin, even
    // briefly. Both stay low until update_afr_power_gate() raises them.
    gpio_set_level(AFR_ENABLE_GPIO, 0);
    gpio_set_direction(AFR_ENABLE_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(AFR_DEN_GPIO, 0);
    gpio_set_direction(AFR_DEN_GPIO, GPIO_MODE_OUTPUT);
}

// Starts the LCD and the LVGL graphics library. Returns false if the display
// could not be started.
static bool start_display(void) {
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
    cfg.lv_adapter_cfg.task_core_id = CORE_DISPLAY;
    if (bsp_display_start_with_config(&cfg) == NULL) {
        return false;
    }

    // bsp_display_backlight_off() is just bsp_display_brightness_set(0) - the
    // same call update_brightness() (via gauge_timer, created below) also
    // makes. Setting it here, before gauge_timer exists, means there's only
    // ever one writer to brightness at a time: 0% now to hide any initial
    // garbage frame, then update_brightness() takes over completely once it
    // starts ticking and brings it up to the correct day/night level itself.
    bsp_display_backlight_off();
    vTaskDelay(pdMS_TO_TICKS(100));
    return true;
}

// Mounts the SD card and starts the two features that use it: copying a saved
// crash report to the card, and mirroring the debug log to a file.
static void start_sd_card_features(void) {
    // SD card is best-effort - no card-detect pin, so a failed mount (no card,
    // or a card fault) just means the two features below silently don't run.
    #if SD_FEATURES_ENABLED
        {
            esp_err_t sd_err = bsp_sdcard_mount();
            if (sd_err == ESP_OK) {
                relay_coredump_to_sd();
                debug_log_to_sd_init();
            } else {
                ESP_LOGW(TAG_BOOT, "Mount failed (%s) - no card, wrong format, or card fault. "
                         "Crash-dump relay and debug log-to-SD won't run this boot. "
                         "Card must be FAT32/exFAT with an MBR partition table (not GPT).",
                         esp_err_to_name(sd_err));
            }
        }
    #endif
}

// Writes down why the chip last restarted. Called just after the SD log
// starts, so the answer is in every dashrpm_debug_NNNN.log. This is what tells
// a power problem from a firmware crash when the dash resets on the road.
static void log_reset_reason(void) {
    const char *why;
    switch (esp_reset_reason()) {
        case ESP_RST_POWERON:    why = "power was switched on (or lost completely and came back)"; break;
        case ESP_RST_BROWNOUT:   why = "BROWNOUT - the supply voltage dipped too low"; break;
        case ESP_RST_PANIC:      why = "PANIC - the firmware crashed (look for a new coredump file)"; break;
        // The ones on the car in December 2026 were ignition interference,
        // not a firmware lockup: their coredumps showed the cores idle with
        // every task waiting normally.
        case ESP_RST_INT_WDT:    why = "INTERRUPT WATCHDOG - interrupts stopped (Dec 2026 cause: ignition interference, CLAUDE.md section 12)"; break;
        case ESP_RST_TASK_WDT:   why = "TASK WATCHDOG - a task stopped running (look for a new coredump file)"; break;
        case ESP_RST_WDT:        why = "WATCHDOG - a hardware watchdog fired"; break;
        case ESP_RST_SW:         why = "the firmware restarted itself on purpose"; break;
        case ESP_RST_EXT:        why = "the reset pin was pulled"; break;
        case ESP_RST_USB:        why = "USB - restarted over the USB port (flashing or a serial monitor)"; break;
        case ESP_RST_JTAG:       why = "JTAG - restarted by a debugger"; break;
        case ESP_RST_PWR_GLITCH: why = "POWER GLITCH - the chip saw a glitch on its supply"; break;
        case ESP_RST_CPU_LOCKUP: why = "CPU LOCKUP - the processor locked up (double exception)"; break;
        case ESP_RST_EFUSE:      why = "EFUSE - eFuse error"; break;
        case ESP_RST_SDIO:       why = "SDIO - reset over SDIO"; break;
        case ESP_RST_DEEPSLEEP:  why = "woke from deep sleep"; break;
        default:                 why = "unknown"; break;
    }
    ESP_LOGW(TAG_BOOT, "Reset reason %d: %s", (int)esp_reset_reason(), why);
}

// Which build is running. A coredump file names the build it came from by
// the first 9 characters of its ELF's SHA-256 - match them to "ELF" here and
// decode the dump with that build's .elf. Builds of the same commit on the
// Mac and on the laptop differ (different paths), so keep the .elf of
// whichever build was flashed.
static void log_firmware_version(void) {
    const esp_app_desc_t *app = esp_app_get_description();
    char elf_sha[10];   // 9 hex characters, as in the coredump
    esp_app_get_elf_sha256(elf_sha, sizeof(elf_sha));
    ESP_LOGW(TAG_BOOT, "Firmware %s, built %s %s, ELF %s",
             app->version, app->date, app->time, elf_sha);
}

// Builds every screen and starts the timers that keep them updated.
static void build_ui(void) {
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
    ui_offset_init();   // shift every screen to line up with the bezel (ui_offset.h)
    cpu_stats_init();
    ui_state_init();
    brightness_prefs_load();
    brightness_ui_init();
    debug_level_init();     // Settings > Debug Level (needs ui_state + cpu_stats)
    wifi_files_ui_init();   // Settings > Wi-Fi switch
    timezone_init();        // Settings > Time Zone (needs ui_state)
    odo_set_init();         // Settings > OdoButton + Set Odo screen
    display_units_init();   // Settings > Speed / Odometer units (needs ui_state)
    day_night_init();       // RPMAFR day/night palette (needs ui_init)
    ui_state_wire_screen_events();

    lv_timer_create(gauge_timer, GAUGE_REFRESH_MS, NULL);
    lv_timer_create(boot_to_last_screen_cb, BOOT_SCREEN_SHOW_MS, NULL);

    bsp_display_unlock();
}

// Starts the background tasks that read the sensors and save the odometer.
// All of them run on CORE_SENSORS (see build_config.h).
static void start_background_tasks(void) {
    xTaskCreatePinnedToCore(odometer_save_task, "odometer_save", TASK_STACK_BYTES, NULL, TASK_PRIO_SAVE, NULL, CORE_SENSORS);

    // Settings > Debug Level > Fuel Check logger (idle at other levels).
    // Before the sensor tasks, which wake it with each new reading.
    xTaskCreatePinnedToCore(fuel_check_task, "fuel_check", TASK_STACK_BYTES, NULL, TASK_PRIO_SAVE, NULL, CORE_SENSORS);

    // Coolant temperature + RPM.
    xTaskCreatePinnedToCore(adc_task, "adc_task", TASK_STACK_BYTES, NULL, TASK_PRIO_SENSOR, NULL, CORE_SENSORS);

    // GPS: speed, time and odometer distance.
    uart_init(GPS_UART_NUM, GPS_TX_PIN, GPS_RX_PIN, (GPS_BUF_SIZE*2), GPS_BAUD_RATE);
    gps_ubx_query_chip_info(GPS_UART_NUM);
    gps_ubx_configure_output(GPS_UART_NUM, GPS_FIX_INTERVAL_MS);
    xTaskCreatePinnedToCore(gps_task, "gps_task", TASK_STACK_BYTES, NULL, TASK_PRIO_SENSOR, NULL, CORE_SENSORS);

    // AFR (air/fuel ratio) controller.
    uart_init(AFR_UART_NUM, AFR_TX_PIN, AFR_RX_PIN, AFR_UART_RX_BUF_BYTES, AFR_BAUD_RATE);
    xTaskCreatePinnedToCore(afr_task, "afr_task", TASK_STACK_BYTES, NULL, TASK_PRIO_SENSOR, NULL, CORE_SENSORS);
}

//------------------------------ entry point ------------------------------//

// The boot sequence. The ORDER MATTERS - in particular the heater must be
// forced off first, and the sensor tasks must start last (CLAUDE.md Sec.11).
void app_main(void) {
    force_afr_heater_off();

    if (!start_display()) {
        // Without a display there is nothing useful to run. Restart and try
        // again, in case the failure was a one-off at power-up. (The pause
        // leaves time for the message to reach the log.)
        ESP_LOGE(TAG_BOOT, "Display/LVGL init failed - restarting to try again");
        vTaskDelay(pdMS_TO_TICKS(2000));
        esp_restart();
    }

    adc_global_init();          // analog inputs (coolant temperature)
    odometer_init();            // also starts flash storage (NVS), which the UI settings below rely on

    start_sd_card_features();
    log_reset_reason();
    log_firmware_version();
    health_report_last_restart();   // why the health check restarted us, if it did
    headlights_init();
    rpm_init();                 // ignition spark timing (RPM)
    voice_alert_init();         // speaker, for the spoken coolant warning

    build_ui();
    start_background_tasks();
    health_monitor_start();     // heartbeat checks: frozen screen -> restart (health.h)
}
