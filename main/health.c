#include "health.h"
#include "build_config.h"
#include "shared_state.h"
#include "odometer/odometer.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

static const char *TAG_HEALTH = "HEALTH";

#define HEALTH_CHECK_PERIOD_MS  500
// gauge_timer beats every 10 ms, so 3 s is 300 missed beats - no screen load
// or redraw takes anywhere near that.
#define HEALTH_LVGL_STALL_MS    3000
// The writer wakes at least once a second even with nothing to write.
// Allows for a slow fsync during the card's own housekeeping.
#define HEALTH_SD_STALL_MS      5000

#define HEALTH_NVS_NAMESPACE    "health"
#define HEALTH_NVS_KEY          "last_restart"

// Times of the last beat (ms since boot), 0 = no beat yet. Each is a single
// aligned 32-bit value written by one task, so reads never tear.
static volatile uint32_t s_lvgl_beat_ms;
static volatile uint32_t s_sd_beat_ms;

static uint32_t now_ms32(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

void health_lvgl_beat(void) {
    static bool subscribed;
    if (!subscribed) {
        // Runs on the LVGL task, so this subscribes that task. The watchdog
        // (CONFIG_ESP_TASK_WDT_PANIC) then panics and saves a coredump if
        // it stops beating for CONFIG_ESP_TASK_WDT_TIMEOUT_S - normally the
        // monitor below restarts first, so this only fires if it can't.
        subscribed = esp_task_wdt_add(NULL) == ESP_OK;
    }
    if (subscribed) esp_task_wdt_reset();
    uint32_t now = now_ms32();
    s_lvgl_beat_ms = now ? now : 1;
}

void health_sd_beat(void) {
    uint32_t now = now_ms32();
    s_sd_beat_ms = now ? now : 1;
}

// Saves the reason to NVS, then restarts through abort() rather than
// esp_restart(), so the panic handler writes a coredump first. That dump
// holds every task's stack, LVGL's included, and shows exactly what it was
// blocked on (DSI frame wait, a lock, rendering). Costs about 1 s extra and
// the next boot reports reset reason PANIC, followed by the HEALTH line.
// The SD log is no use here - it may be what's stuck - so NVS carries the
// reason to the next boot's log.
static void restart_with_reason(const char *reason) {
    ESP_LOGE(TAG_HEALTH, "%s - restarting", reason);
    nvs_handle_t h;
    if (nvs_open(HEALTH_NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, HEALTH_NVS_KEY, reason);
        nvs_commit(h);
        nvs_close(h);
    }
    odometer_force_save();              // keep the distance since the last 100 m save
    vTaskDelay(pdMS_TO_TICKS(100));     // let the message reach the serial port
    abort();                            // panic -> coredump to flash -> reboot
}

static void health_monitor_task(void *arg) {
    bool sd_reported = false;
    bool jump_reported = false;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(HEALTH_CHECK_PERIOD_MS));

        // Beats first, then the clock, so in normal running a beat can never
        // be newer than 'now' and a negative age can only mean the chip's
        // timer jumped backwards. That happened just before an interrupt
        // watchdog crash on 2026-12-22 (ignition interference, CLAUDE.md
        // section 12): worked out unsigned, the -7558 ms came out as
        // "SD log writer stuck for 4294959738 ms".
        uint32_t lvgl = s_lvgl_beat_ms;   // 0 = no beat yet: check not armed
        uint32_t sd = s_sd_beat_ms;
        uint32_t now = now_ms32();
        int32_t lvgl_age = (int32_t)(now - lvgl);
        int32_t sd_age = (int32_t)(now - sd);

        int32_t jump = 0;
        if (lvgl && lvgl_age < jump) jump = lvgl_age;
        if (sd && sd_age < jump) jump = sd_age;
        if (jump < 0) {
            if (!jump_reported) {
                ESP_LOGE(TAG_HEALTH, "Chip timer jumped back %ld ms - electrical interference?",
                         (long)-jump);
                jump_reported = true;
            }
            continue;   // no verdict from a clock that just misbehaved; the
                        // beats catch up within a second
        }
        jump_reported = false;

        // Only armed once the LVGL task has beaten at least once, so a slow
        // boot is never mistaken for a freeze.
        if (lvgl && lvgl_age >= HEALTH_LVGL_STALL_MS) {
            gauge_data_t d = gauge_data_snapshot();
            char reason[128];
            snprintf(reason, sizeof(reason),
                     "Screen frozen: LVGL task stalled %ld ms (uptime %lu s, rpm %d, %.0f mph)",
                     (long)lvgl_age, (unsigned long)(now / 1000),
                     d.rpm, d.speed_mph);
            restart_with_reason(reason);
        }

        // Only armed once file logging has started (no SD card = no beats).
        if (sd) {
            if (sd_age >= HEALTH_SD_STALL_MS && !sd_reported) {
                ESP_LOGE(TAG_HEALTH, "SD log writer stuck for %ld ms - SD log is not being written",
                         (long)sd_age);
                sd_reported = true;
            } else if (sd_age < HEALTH_SD_STALL_MS && sd_reported) {
                ESP_LOGW(TAG_HEALTH, "SD log writer running again");
                sd_reported = false;
            }
        }
    }
}

void health_report_last_restart(void) {
    nvs_handle_t h;
    if (nvs_open(HEALTH_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return;
    char reason[128];
    size_t len = sizeof(reason);
    if (nvs_get_str(h, HEALTH_NVS_KEY, reason, &len) == ESP_OK) {
        ESP_LOGW(TAG_HEALTH, "Last restart was by the health check: %s", reason);
        nvs_erase_key(h, HEALTH_NVS_KEY);
        nvs_commit(h);
    }
    nvs_close(h);
}

void health_monitor_start(void) {
    // Above the sensor tasks (5), so a busy sensor core can't delay the check.
    xTaskCreatePinnedToCore(health_monitor_task, "health", 3072, NULL, 6, NULL, CORE_SENSORS);
}
