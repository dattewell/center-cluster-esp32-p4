// Odometer: keeps the total distance in metres and stores it in flash (NVS)
// so it survives power-off.
//
// How the storage works, in plain terms:
//   - The total is stored in TWO places in flash, "slot A" and "slot B".
//   - Each save goes to the slot that was NOT written last time. If power is
//     cut halfway through a save, the other slot still holds the previous good
//     value, so the most that can be lost is one save interval.
//   - Each stored copy carries a version number (goes up by one per save, so
//     the higher number is the newer copy) and a checksum (detects a copy that
//     was only half written or has been corrupted).
//   - At boot both slots are read, and the newest one with a good checksum wins.

#include "odometer.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_crc.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <stddef.h>
#include <string.h>
#include "debug_level.h"

#define ODO_NAMESPACE   "odometer"
#define ODO_KEY_A       "odo_a"
#define ODO_KEY_B       "odo_b"

// Write to flash once this much new distance has built up. Flash wears out
// with every write, so this trades wear against how much distance can be lost
// if power is cut without warning.
#define SAVE_INTERVAL_M 100

// Like the original mechanical odometer, the total rolls over to 0 at
// 1,000,000 in the unit shown (the speedo shows 6 digits): miles or km, per
// Settings1 > Odometer (odometer_set_unit_km()).
#define ODO_ROLLOVER_MILES_M  1609344000ULL   // 1,000,000 miles in metres
#define ODO_ROLLOVER_KM_M     1000000000ULL   // 1,000,000 km in metres

// Starting value used ONLY when flash holds no valid odometer record (a brand
// new or erased module). Once a record has been saved, changing this number
// has no effect - the saved value always wins.
#define DEFAULT_ODOMETER_MILES 0

static const char *TAG = "ODOMETER";

// One stored copy of the odometer, exactly as it is laid out in flash.
// Do not reorder or resize these fields: existing saved records would no
// longer be readable.
typedef struct {
    uint64_t meters;    // total distance
    uint32_t version;   // goes up by one per save; higher = newer
    uint32_t crc;       // checksum of the two fields above
} odo_record_t;

static nvs_handle_t odo_handle;

// Lock protecting every variable below. The GPS task adds distance while a
// different task (on the other CPU core) saves it; without the lock a save
// could read the 64-bit total halfway through an update and store garbage.
// It also stops two saves running at once (the periodic save and the
// shutdown save).
static SemaphoreHandle_t odo_mutex;

static uint64_t total_meters = (uint64_t)(DEFAULT_ODOMETER_MILES * METERS_PER_MILE);
static uint64_t last_saved_meters = 0;
static uint64_t rollover_m = ODO_ROLLOVER_MILES_M;   // locked with odo_mutex
static uint32_t current_version = 0;
static bool next_save_goes_to_slot_a = true;

static void lock(void)
{
    xSemaphoreTake(odo_mutex, portMAX_DELAY);
}

static void unlock(void)
{
    xSemaphoreGive(odo_mutex);
}

/* ===============================
   Checksum
   =============================== */

static uint32_t calculate_crc(const odo_record_t *rec)
{
    // Covers everything before the crc field (meters + version), not the crc
    // field itself.
    return esp_crc32_le(0, (const uint8_t *)rec, offsetof(odo_record_t, crc));
}

/* ===============================
   Reading a slot
   =============================== */

// Reads one slot from flash. Returns true only if the slot exists and its
// checksum is correct, i.e. the record can be trusted.
static bool load_slot(const char *key, odo_record_t *rec)
{
    size_t size = sizeof(*rec);

    if (nvs_get_blob(odo_handle, key, rec, &size) != ESP_OK) {
        return false;
    }
    return calculate_crc(rec) == rec->crc;
}

/* ===============================
   INIT
   =============================== */

void odometer_init(void)
{
    odo_mutex = xSemaphoreCreateMutex();

    // Start the flash storage system. These two errors mean the storage area
    // is full or was written by a different firmware layout; the standard fix
    // is to erase it and start again.
    esp_err_t err = nvs_flash_init();

    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    ESP_ERROR_CHECK(nvs_open(ODO_NAMESPACE, NVS_READWRITE, &odo_handle));

    odo_record_t rec_a = {0};
    odo_record_t rec_b = {0};

    bool valid_a = load_slot(ODO_KEY_A, &rec_a);
    bool valid_b = load_slot(ODO_KEY_B, &rec_b);

    if (!valid_a && !valid_b) {
        // Nothing usable in flash: keep the compiled-in default.
        ESP_LOGW(TAG, "No valid record found. Using default: %llu meters",
                 total_meters);
        current_version = 1;
    } else {
        // Use slot A if it is the only good one, or if both are good and A is
        // at least as new as B. Otherwise use slot B.
        bool newest_is_a = valid_a && (!valid_b || rec_a.version >= rec_b.version);
        const odo_record_t *newest = newest_is_a ? &rec_a : &rec_b;

        total_meters = newest->meters;
        current_version = newest->version;

        // The next save overwrites the OTHER slot, so the newest good copy is
        // never the one at risk.
        next_save_goes_to_slot_a = !newest_is_a;

        if (valid_a && valid_b) {
            ESP_LOGI(TAG, "Loaded dual copy: %llu meters (v%u)",
                     total_meters, current_version);
        } else {
            // Only one slot was readable - the other was probably interrupted
            // mid-write by a power cut. Nothing is lost beyond that one save.
            ESP_LOGW(TAG, "Recovered from slot %s only", newest_is_a ? "A" : "B");
        }
    }

    last_saved_meters = total_meters;

    // Save once more whenever the firmware restarts itself (update, software
    // reset), so those restarts lose nothing.
    // This does NOT run when the ignition simply cuts 12 V: the board has no
    // signal that warns of power going away (see CLAUDE.md, open hardware
    // items), so switching off can still lose up to SAVE_INTERVAL_M.
    esp_err_t sh_err = esp_register_shutdown_handler(odometer_force_save);
    if (sh_err != ESP_OK) {
        ESP_LOGW(TAG, "Couldn't register odometer shutdown handler (%s) - "
                 "up to %d m may be lost on a software reboot", esp_err_to_name(sh_err), SAVE_INTERVAL_M);
    }
}

static void save_record(void);

/* ===============================
   ADD DISTANCE
   =============================== */

void odometer_add_meters(uint32_t meters)
{
    lock();
    total_meters += meters;
    if (total_meters >= rollover_m) total_meters -= rollover_m;
    unlock();
}

/* ===============================
   SET (Settings > Set Odo screen)
   =============================== */

void odometer_set_meters(uint64_t meters)
{
    lock();
    uint64_t was = total_meters;
    total_meters = meters % rollover_m;
    save_record();
    unlock();
    // W so it's in the log at every Debug Level.
    ESP_LOGW(TAG, "Odometer set by hand: %llu m (was %llu m)",
             (unsigned long long)meters, (unsigned long long)was);
}

/* ===============================
   ROLLOVER UNIT (Settings1 > Odometer)
   =============================== */

void odometer_set_unit_km(bool km)
{
    lock();
    rollover_m = km ? ODO_ROLLOVER_KM_M : ODO_ROLLOVER_MILES_M;
    // Switching miles -> km with more than 1,000,000 km on the clock (only
    // possible between 1,000,000 km and 1,000,000 miles) rolls it over now,
    // as if it had been driven past 999,999 km.
    if (total_meters >= rollover_m) {
        uint64_t was = total_meters;
        total_meters %= rollover_m;
        save_record();
        ESP_LOGW(TAG, "Odometer rolled over for km: %llu m -> %llu m",
                 (unsigned long long)was, (unsigned long long)total_meters);
    }
    unlock();
}

/* ===============================
   INTERNAL SAVE
   =============================== */

// Writes the current total to flash. The caller must already hold the lock.
static void save_record(void)
{
    odo_record_t rec;

    rec.meters = total_meters;
    rec.version = ++current_version;
    rec.crc = calculate_crc(&rec);

    const char *key = next_save_goes_to_slot_a ? ODO_KEY_A : ODO_KEY_B;

    // A failed write must not crash the dash mid-drive. On failure nothing
    // below is updated, so the next periodic save simply tries the same slot
    // again instead of believing the value was stored.
    esp_err_t err = nvs_set_blob(odo_handle, key, &rec, sizeof(rec));
    if (err == ESP_OK) {
        err = nvs_commit(odo_handle);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Odometer save to %s failed (%s) - will retry", key, esp_err_to_name(err));
        return;
    }

    next_save_goes_to_slot_a = !next_save_goes_to_slot_a;
    last_saved_meters = total_meters;

    LOG_NOISY(TAG, "Saved %llu meters (v%u) to %s",
             total_meters, rec.version, key);
}

/* ===============================
   PERIODIC SAVE
   =============================== */

void odometer_periodic_save(void)
{
    lock();
    if ((total_meters - last_saved_meters) >= SAVE_INTERVAL_M) {
        save_record();
    }
    unlock();
}

/* ===============================
   FORCE SAVE
   =============================== */

void odometer_force_save(void)
{
    lock();
    save_record();
    unlock();
}

/* ===============================
   GETTERS
   =============================== */

uint64_t odometer_get_meters(void)
{
    lock();
    uint64_t meters = total_meters;
    unlock();
    return meters;
}

void odometer_save_task(void *arg) {
    // Persisting every meter would wear NVS quickly. odometer_periodic_save()
    // only commits after its distance threshold; this task gives it regular
    // chances to check.
    while (1) {
        odometer_periodic_save();
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}
