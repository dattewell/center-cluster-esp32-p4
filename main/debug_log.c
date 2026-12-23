#include <string.h>
#include <time.h>
#include "debug_log.h"
#include "health.h"
#include "build_config.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_core_dump.h"
#include "esp_flash.h"
#include "esp_timer.h"
#include "bsp/esp-bsp.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_heap_caps.h"
#include <stdio.h>
#include <unistd.h>

static const char *TAG_COREDUMP = "COREDUMP";
static const char *TAG_DEBUGLOG = "DEBUGLOG";

//-------------------------SD card: crash-dump relay + debug log mirroring-------------------------//
// No card-detect pin on this hardware (see CLAUDE.md's open hardware items), so
// "mounted" is determined purely by bsp_sdcard_mount()'s return code - every
// caller here must tolerate it failing (no card inserted, or a card fault) and
// just skip the SD-dependent feature rather than block boot on it.

// Debug log files are named dashrpm_debug_NNNN.log (NNNN = a persistent NVS
// boot counter, own namespace/key from the crash-dump relay's "crashlog"/
// "seq" so this - which increments every boot, not just on a crash -
// doesn't perturb that one). There's no RTC, and the clock is only set once
// GPS reports the time (gps.c), long after the file has to be opened - so
// the name uses a counter, not a date. See debug_log_to_sd_init() for the
// matching keep-last-N cleanup.
#define DEBUG_LOG_RETAIN_COUNT 50

// Reads-and-increments a persistent NVS "seq" counter, used to give
// successive files unique names (crash dumps, debug logs) so a later one
// never overwrites an earlier one. Shared by relay_coredump_to_sd() and
// debug_log_to_sd_init() below, which differ only in which NVS namespace
// they use. On any NVS failure, returns whatever seq last held (0 if it was
// never read) rather than a value implying persistence succeeded.
static uint32_t nvs_next_seq(const char *ns, const char *log_tag) {
    uint32_t seq = 0;
    nvs_handle_t nvs;
    esp_err_t nvs_err = nvs_open(ns, NVS_READWRITE, &nvs);
    if (nvs_err == ESP_OK) {
        nvs_get_u32(nvs, "seq", &seq);
        seq++;
        esp_err_t set_err = nvs_set_u32(nvs, "seq", seq);
        esp_err_t commit_err = nvs_commit(nvs);
        nvs_close(nvs);
        if (set_err != ESP_OK || commit_err != ESP_OK) {
            ESP_LOGW(log_tag, "Failed to persist sequence number (set=%s commit=%s) in NVS namespace \"%s\" - "
                     "next file may overwrite this one", esp_err_to_name(set_err), esp_err_to_name(commit_err), ns);
        }
    } else {
        ESP_LOGW(log_tag, "Failed to open \"%s\" NVS namespace (%s) - sequence number stays at %lu "
                 "and may overwrite an existing file", ns, esp_err_to_name(nvs_err), (unsigned long)seq);
    }
    return seq;
}

// Copies a pending flash core dump out to a uniquely-numbered file on the SD
// card, then erases it from flash so it isn't copied again next boot. The
// dump itself is captured to the dedicated "coredump" flash partition (see
// partitions.csv) at crash time, not directly to SD - flash is always present
// and doesn't depend on a card happening to be inserted, or on SDMMC/FATFS
// being in a working state right after a crash. This function only runs the
// one-time "relay it somewhere retrievable" step, well after boot succeeds.
void relay_coredump_to_sd(void) {
    if (esp_core_dump_image_check() != ESP_OK) return;   // nothing pending

    size_t addr = 0, size = 0;
    if (esp_core_dump_image_get(&addr, &size) != ESP_OK || size == 0) return;

    // Sequence number so successive crash dumps don't overwrite each other -
    // stored in NVS since flash survives when the SD card doesn't.
    uint32_t seq = nvs_next_seq("crashlog", TAG_COREDUMP);

    char path[64];
    snprintf(path, sizeof(path), BSP_SD_MOUNT_POINT "/coredump_%04lu.elf", (unsigned long)seq);

    FILE *f = fopen(path, "wb");
    if (!f) {
        ESP_LOGW(TAG_COREDUMP, "Found a pending core dump but couldn't open %s to relay it", path);
        return;
    }

    uint8_t buf[512];
    size_t remaining = size;
    bool ok = true;
    while (remaining > 0) {
        size_t chunk = remaining < sizeof(buf) ? remaining : sizeof(buf);
        if (esp_flash_read(esp_flash_default_chip, buf, addr, chunk) != ESP_OK ||
            fwrite(buf, 1, chunk, f) != chunk) {
            ok = false;
            break;
        }
        addr += chunk;
        remaining -= chunk;
    }
    fclose(f);

    if (ok) {
        ESP_LOGW(TAG_COREDUMP, "Relayed a crash dump to %s", path);
        esp_core_dump_image_erase();   // clear the flash slot now it's safely on SD
    } else {
        ESP_LOGW(TAG_COREDUMP, "Relay to %s failed partway through - leaving flash copy intact", path);
        remove(path);
    }
}

static FILE *s_debug_log_file = NULL;

// Held while the writer task touches s_debug_log_file, and by
// debug_log_suspend()/resume() while they close or reopen it - so the file
// can be closed safely for the web page's "Format SD card" (wifi_files.c).
static SemaphoreHandle_t s_file_lock = NULL;

// Queue of formatted log lines, drained by debug_log_writer_task() below.
// debug_log_tee_vprintf() runs synchronously on whatever task calls
// ESP_LOGx - including taskLVGL itself, from LVGL event callbacks like
// screen_loaded_cb(). Doing the actual SD write there
// directly (even throttled) blocks that task on the write for however long
// it takes - confirmed on the bench as touch/swipe becoming unresponsive
// for a long stretch (and, once, an apparent full lockup) right at the
// moment a log line landed on the ~1s fsync() window. SD cards can stall
// for hundreds of ms to seconds during internal wear-leveling/GC, and
// there's no way to bound that from the caller's side - so instead the
// hook only ever does a cheap, non-blocking queue push (drops the line if
// the queue's full, rather than ever blocking the caller), and a dedicated
// low-priority task owns all the actual file I/O.
// Longer lines are cut short in the file (not on the serial console). A
// FUELSUM line with all five phases is ~210 characters - it was 160 before
// 2026-12-22, which cut those off.
#define DEBUG_LOG_LINE_MAX   256
// 256 lines (64 KB, in PSRAM) rides out several seconds of SD card stall at
// the Fuel Check level's ~40 lines/s. It was 32 (internal RAM) before
// 2026-12-21, which overflowed in under a second at that rate.
#define DEBUG_LOG_QUEUE_DEPTH 256
static QueueHandle_t s_debug_log_queue = NULL;
static volatile uint32_t s_dropped_lines;   // queue full: line not written to SD

uint32_t debug_log_dropped(void) { return s_dropped_lines; }
void debug_log_reset_dropped(void) { s_dropped_lines = 0; }

// esp_log_set_vprintf() installs debug_log_tee_vprintf as the live log hook
// and returns the previous one in the same call - there's an inherent window
// on SMP where another task can already be inside the new hook before that
// return value lands in s_original_vprintf below. Defaulting to plain libc
// vprintf (instead of NULL) means a log line hitting that window still goes
// out on the console instead of crashing on a NULL call.
static vprintf_like_t s_original_vprintf = vprintf;

// Tees every line that goes through the IDF log system (ESP_LOGx, plus IDF's
// own internal logging) to both the normal UART console and the SD card
// file, exactly mirroring what idf.py monitor shows. Never touches the SD
// card itself (see s_debug_log_queue's comment) - just a non-blocking queue
// push of the formatted line, so this is always cheap regardless of what
// the writer task is doing.
static int debug_log_tee_vprintf(const char *fmt, va_list args) {
    va_list args_copy;
    va_copy(args_copy, args);
    int ret = s_original_vprintf(fmt, args);
    if (s_debug_log_queue) {
        char line[DEBUG_LOG_LINE_MAX];
        vsnprintf(line, sizeof(line), fmt, args_copy);
        // 0 timeout: drop the line rather than ever block the calling task -
        // losing an occasional debug line is fine, stalling taskLVGL (or any
        // other task) on a full queue is not.
        if (xQueueSend(s_debug_log_queue, line, 0) != pdTRUE) s_dropped_lines++;
    }
    va_end(args_copy);
    return ret;
}

// Clock times before this mean the clock hasn't been set from GPS yet
// (gps.c set_clock_from_gps_once()) - it starts at 1970 on every power-up.
#define CLOCK_SET_AFTER  1704067200   // 2024-01-01

// Writes one log line, starting it with the local time ("14:32:07", in the
// Settings > Time Zone zone) once GPS has set the clock. Before that, lines only have the usual time since boot, so a
// guessed time can never be mistaken for a real one. A log call doesn't always
// end in a newline, so only text that starts a new line gets the time.
static void write_line_with_time(const char *line) {
    static bool at_line_start = true;
    time_t now = time(NULL);
    if (at_line_start && now > CLOCK_SET_AFTER) {
        struct tm t;
        localtime_r(&now, &t);
        fprintf(s_debug_log_file, "%02d:%02d:%02d ", t.tm_hour, t.tm_min, t.tm_sec);
    }
    fputs(line, s_debug_log_file);
    size_t len = strlen(line);
    at_line_start = (len > 0 && line[len - 1] == '\n');
}

// Owns all SD file I/O for the debug log - the only place that ever calls
// vfprintf()/fflush()/fsync() on s_debug_log_file, entirely off whatever
// task actually logged (see debug_log_tee_vprintf()). Low priority: this is
// a best-effort debug artifact, never something the rest of the app should
// wait on.
static void debug_log_writer_task(void *arg) {
    char line[DEBUG_LOG_LINE_MAX];
    int64_t last_flush_us = 0;

    while (1) {
        // Blocks here for up to 1s - either a line arrives (write it) or the
        // wait times out (fall through to the periodic flush/sync check
        // below regardless, so a quiet period still gets synced promptly).
        bool got = xQueueReceive(s_debug_log_queue, line, pdMS_TO_TICKS(1000)) == pdTRUE;
        health_sd_beat();   // stops if the last write/fsync below never returned
        xSemaphoreTake(s_file_lock, portMAX_DELAY);
        if (s_debug_log_file == NULL) {          // suspended for a format: drop the line
            xSemaphoreGive(s_file_lock);
            continue;
        }
        if (got) write_line_with_time(line);

        // fflush() alone isn't enough: it only pushes C stdio's buffer down
        // to FATFS, not FATFS's own dirty sectors and directory entry (file
        // size) out to the physical card. This file is never closed during
        // normal operation (no clean-shutdown signal exists - same gap
        // noted for the odometer in CLAUDE.md Sec.9), so without an
        // explicit fsync() the card can show a 0-byte file even after many
        // fflush()es - confirmed on the bench, file existed but was empty.
        int64_t now_us = esp_timer_get_time();
        if (now_us - last_flush_us >= 1000000) {
            fflush(s_debug_log_file);
            fsync(fileno(s_debug_log_file));
            last_flush_us = now_us;
        }
        xSemaphoreGive(s_file_lock);
    }
}

// New uniquely-numbered log file each boot (see DEBUG_LOG_RETAIN_COUNT's
// comment for why a boot counter, not a calendar date). Deletes whichever
// file just aged out past the retention window, so the card doesn't
// accumulate debug logs forever - a plain remove() on a file that was never
// created (gaps from boots with no SD card, or older history predating this
// scheme) just fails harmlessly, no need to check existence first.
static char s_current_name[32];

const char *debug_log_current_name(void) {
    return s_current_name;
}

// Opens this boot's (or, after a format, the next) numbered log file and
// removes the one that just aged out. False if the file couldn't be opened.
static bool open_new_log_file(void) {
    uint32_t seq = nvs_next_seq("dbglog", TAG_DEBUGLOG);

    char path[64];
    snprintf(path, sizeof(path), BSP_SD_MOUNT_POINT "/dashrpm_debug_%04lu.log", (unsigned long)seq);

    if (seq > DEBUG_LOG_RETAIN_COUNT) {
        char old_path[64];
        snprintf(old_path, sizeof(old_path), BSP_SD_MOUNT_POINT "/dashrpm_debug_%04lu.log",
                 (unsigned long)(seq - DEBUG_LOG_RETAIN_COUNT));
        remove(old_path);
    }

    s_debug_log_file = fopen(path, "w");
    if (!s_debug_log_file) {
        ESP_LOGW(TAG_DEBUGLOG, "Couldn't open %s - continuing without file logging", path);
        return false;
    }
    snprintf(s_current_name, sizeof(s_current_name), "dashrpm_debug_%04lu.log", (unsigned long)seq);
    return true;
}

void debug_log_to_sd_init(void) {
    s_file_lock = xSemaphoreCreateMutex();
    if (!s_file_lock || !open_new_log_file()) return;
    s_debug_log_queue = xQueueCreateWithCaps(DEBUG_LOG_QUEUE_DEPTH, DEBUG_LOG_LINE_MAX,
                                             MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_debug_log_queue) {
        ESP_LOGW(TAG_DEBUGLOG, "Couldn't create log queue - continuing without file logging");
        fclose(s_debug_log_file);
        s_debug_log_file = NULL;
        return;
    }
    // Low priority, alongside the other I/O tasks (build_config.h).
    xTaskCreatePinnedToCore(debug_log_writer_task, "debug_log_writer", 4096, NULL, 2, NULL, CORE_SENSORS);
    s_original_vprintf = esp_log_set_vprintf(debug_log_tee_vprintf);
}

void debug_log_suspend(void) {
    if (!s_file_lock) return;
    xSemaphoreTake(s_file_lock, portMAX_DELAY);
    if (s_debug_log_file) {
        fflush(s_debug_log_file);
        fsync(fileno(s_debug_log_file));
        fclose(s_debug_log_file);
        s_debug_log_file = NULL;
    }
    s_current_name[0] = '\0';
    xSemaphoreGive(s_file_lock);
}

void debug_log_resume(void) {
    if (!s_file_lock || !s_debug_log_queue) return;   // file logging never started
    xSemaphoreTake(s_file_lock, portMAX_DELAY);
    if (!s_debug_log_file) open_new_log_file();
    xSemaphoreGive(s_file_lock);
}
