// Wi-Fi file server - see wifi_files.h.
//
// Switching Wi-Fi on brings up the ESP32-C6 over SDIO and can take a second
// or two, so the Settings switch never does it directly: it only posts a
// request to wifi_task, and LVGL keeps drawing meanwhile.

#include <ctype.h>
#include <dirent.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "esp_crc.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_vfs_fat.h"
#include "bsp/esp-bsp.h"
#include "bsp/display.h"
#include "lvgl.h"
#include "ui.h"
#include "wifi_files.h"
#include "build_config.h"
#include "debug_log.h"

static const char *TAG = "wifi_files";

#define AP_CHANNEL        6
#define AP_MAX_CLIENTS    2
#define FILE_URI_PREFIX   "/file/"
#define LOGS_ZIP_URI      "/logs.zip"
#define SEND_CHUNK_BYTES  (16 * 1024)

static QueueHandle_t s_requests;   // bool: true = turn on, false = turn off
static httpd_handle_t s_server;
static bool s_wifi_ready;          // esp_wifi_init() done (only ever once)

//------------------------------ web pages ------------------------------//

// The card's files, newest first. File dates on the card can't be trusted
// (the clock is only set once GPS has the time, and log files are opened at
// boot before that), so "newest" comes from the sequence number in the name
// (dashrpm_debug_0042.log, coredump_0003.elf). Each kind of file is listed
// together, newest first within it.
#define MAX_LISTED_FILES  512

typedef struct { char *name; long size; } file_entry_t;

// Compares like a person would: digit runs by value, so 10000 sorts after 9999.
static int natural_cmp(const char *a, const char *b) {
    while (*a && *b) {
        if (isdigit((unsigned char)*a) && isdigit((unsigned char)*b)) {
            unsigned long na = strtoul(a, (char **)&a, 10);
            unsigned long nb = strtoul(b, (char **)&b, 10);
            if (na != nb) return na < nb ? -1 : 1;
        } else {
            if (*a != *b) return (unsigned char)*a - (unsigned char)*b;
            a++; b++;
        }
    }
    return (unsigned char)*a - (unsigned char)*b;
}

static int newest_first(const void *x, const void *y) {
    return natural_cmp(((const file_entry_t *)y)->name, ((const file_entry_t *)x)->name);
}

// Reads the card's top folder into a newly allocated, sorted list.
// Returns the count, or -1 if there's no card. Free with free_files().
static int read_files(file_entry_t **out) {
    DIR *dir = opendir(BSP_SD_MOUNT_POINT);
    if (dir == NULL) return -1;

    file_entry_t *files = heap_caps_calloc(MAX_LISTED_FILES, sizeof(*files), MALLOC_CAP_SPIRAM);
    int n = 0;
    char path[300];
    struct dirent *e;
    while (files && n < MAX_LISTED_FILES && (e = readdir(dir)) != NULL) {
        if (e->d_type == DT_DIR) continue;
        snprintf(path, sizeof(path), BSP_SD_MOUNT_POINT "/%s", e->d_name);
        struct stat st;
        files[n].name = strdup(e->d_name);
        files[n].size = (stat(path, &st) == 0) ? (long)st.st_size : -1;
        if (files[n].name) n++;
    }
    closedir(dir);

    if (files) qsort(files, n, sizeof(*files), newest_first);
    *out = files;
    return files ? n : 0;
}

static void free_files(file_entry_t *files, int n) {
    for (int i = 0; i < n; i++) free(files[i].name);
    free(files);
}

// GET /  - lists every file on the card, newest first, each one a download
// link, with a button to delete all but the newest few of each kind.
static esp_err_t list_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");   // always show the card as it is now
    httpd_resp_sendstr_chunk(req,
        "<!doctype html><html><head><meta charset=utf-8>"
        "<meta name=viewport content='width=device-width,initial-scale=1'>"
        "<title>MMdash files</title><style>"
        "body{font-family:sans-serif;margin:1em}"
        "td{padding:.4em .8em}td:last-child{text-align:right}"
        "button{font-size:1em;padding:.5em 1em;margin:.5em 0}"
        "</style></head><body><h2>MMdash SD card</h2>");

    // After a clear, clear_handler sends the browser back here with ?deleted=N.
    char query[32], deleted[8];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "deleted", deleted, sizeof(deleted)) == ESP_OK) {
        char msg[64];
        snprintf(msg, sizeof(msg), "<p><b>Deleted %s file(s).</b></p>", deleted);
        httpd_resp_sendstr_chunk(req, msg);
    }
    // After a format, format_handler sends the browser back with ?formatted=ok|failed.
    char formatted[8];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "formatted", formatted, sizeof(formatted)) == ESP_OK) {
        httpd_resp_sendstr_chunk(req, strcmp(formatted, "ok") == 0
            ? "<p><b>SD card formatted.</b></p>"
            : "<p><b>Format FAILED - see the log. Try formatting the card on a computer.</b></p>");
    }

    file_entry_t *files;
    int n = read_files(&files);
    if (n < 0) {
        httpd_resp_sendstr_chunk(req, "<p>No SD card found.</p></body></html>");
        return httpd_resp_sendstr_chunk(req, NULL);
    }

    char line[640];
    httpd_resp_sendstr_chunk(req,
             "<form method=get action=" LOGS_ZIP_URI ">"
             "<button>Download all logs and crash dumps (.zip)</button></form>"
             "<form method=post action=/clear onsubmit=\"return confirm("
             "'Delete every file on the SD card? (The log being written now is kept.)')\">"
             "<button>Clear SD card</button></form>"
             "<form method=post action=/format onsubmit=\"return confirm("
             "'Format the SD card? Everything on it is erased and the file system is "
             "rebuilt. Takes a few seconds.')\">"
             "<button>Format SD card</button></form><table>");

    for (int i = 0; i < n; i++) {
        snprintf(line, sizeof(line),
                 "<tr><td><a href='" FILE_URI_PREFIX "%s' download>%s</a></td>"
                 "<td>%ld KB</td></tr>",
                 files[i].name, files[i].name, (files[i].size + 1023) / 1024);
        httpd_resp_sendstr_chunk(req, line);
    }
    free_files(files, n);

    httpd_resp_sendstr_chunk(req, "</table></body></html>");
    return httpd_resp_sendstr_chunk(req, NULL);
}

// POST /clear  - deletes every file on the card except the debug log being
// written right now (deleting an open file would damage the card's file
// system; it goes at the next clear after a reboot).
static esp_err_t clear_handler(httpd_req_t *req) {
    file_entry_t *files;
    int n = read_files(&files);
    const char *keep = debug_log_current_name();
    int deleted = 0;
    char path[300];
    for (int i = 0; i < n; i++) {
        if (strcmp(files[i].name, keep) == 0) continue;
        snprintf(path, sizeof(path), BSP_SD_MOUNT_POINT "/%s", files[i].name);
        if (remove(path) == 0) deleted++;
    }
    if (n >= 0) free_files(files, n);
    ESP_LOGW(TAG, "Clear SD card: deleted %d file(s)", deleted);   // W: logged at every Debug Level

    char location[32];
    snprintf(location, sizeof(location), "/?deleted=%d", deleted);
    httpd_resp_set_status(req, "303 See Other");
    httpd_resp_set_hdr(req, "Location", location);
    return httpd_resp_send(req, NULL, 0);
}

// POST /format  - rebuilds the card's FAT file system from scratch, which
// also repairs damage a plain delete can't (e.g. after the power cuts of
// 2026-12). The debug log is closed first and a new one started after.
static esp_err_t format_handler(httpd_req_t *req) {
    debug_log_suspend();
    esp_err_t err = (bsp_sdcard != NULL)
        ? esp_vfs_fat_sdcard_format(BSP_SD_MOUNT_POINT, bsp_sdcard)
        : ESP_ERR_INVALID_STATE;
    debug_log_resume();
    // Logged after resume, so it is the first line of the new log.
    ESP_LOGW(TAG, "Format SD card: %s", esp_err_to_name(err));

    httpd_resp_set_status(req, "303 See Other");
    httpd_resp_set_hdr(req, "Location", err == ESP_OK ? "/?formatted=ok" : "/?formatted=failed");
    return httpd_resp_send(req, NULL, 0);
}

// GET /file/<name>  - sends one file from the SD card as a download. A file
// that's still being written (the current debug log) is sent as far as it
// had been saved to the card when the download started.
static esp_err_t file_handler(httpd_req_t *req) {
    const char *name = req->uri + strlen(FILE_URI_PREFIX);
    // Only plain file names in the card's top folder - no paths, no "..".
    if (*name == '\0' || strchr(name, '/') || strchr(name, '?') || strstr(name, "..")) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad file name");
    }

    char path[300];
    snprintf(path, sizeof(path), BSP_SD_MOUNT_POINT "/%s", name);
    FILE *f = fopen(path, "rb");
    if (f == NULL) {
        return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "No such file");
    }

    char *buf = heap_caps_malloc(SEND_CHUNK_BYTES, MALLOC_CAP_SPIRAM);
    if (buf == NULL) {
        fclose(f);
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    }

    char disposition[300];
    snprintf(disposition, sizeof(disposition), "attachment; filename=\"%s\"", name);
    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_set_hdr(req, "Content-Disposition", disposition);

    esp_err_t err = ESP_OK;
    size_t n;
    while ((n = fread(buf, 1, SEND_CHUNK_BYTES, f)) > 0) {
        err = httpd_resp_send_chunk(req, buf, n);
        if (err != ESP_OK) break;   // browser gave up
    }
    fclose(f);
    free(buf);
    return (err == ESP_OK) ? httpd_resp_send_chunk(req, NULL, 0) : err;
}

//------------------------------ all logs as one zip ------------------------------//
// GET /logs.zip  - every debug log and crash dump on the card in one zip, built while it is
// sent: nothing extra is written to the card and only one file's chunk is in
// memory at a time.
//
// Files are stored, not compressed. Each file's checksum and size go in a
// "data descriptor" after its data rather than in the header before it, so
// every file is read only once - and the debug log still being written comes
// out consistent, as far as it had been saved when its turn came. Plain zip
// (not zip64), so the whole download must stay under 4 GB; files that would
// take it past that are left out.

typedef struct { uint32_t crc, size, offset; } zip_entry_t;

// Debug logs (dashrpm_debug_NNNN.log) and crash dumps (coredump_NNNN.elf,
// debug_log.c).
static bool is_zipped_file(const char *name) {
    size_t n = strlen(name);
    return n > 4 && (strcasecmp(name + n - 4, ".log") == 0 ||
                     strcasecmp(name + n - 4, ".elf") == 0);
}

static uint8_t *put16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; return p + 2; }
static uint8_t *put32(uint8_t *p, uint32_t v) {
    p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; return p + 4;
}

// The files' date in the zip: now if the clock has been set from GPS, else
// 1980-01-01 (the earliest a zip can hold). Card dates aren't used - see
// read_files().
static void zip_dos_time(uint16_t *dos_time, uint16_t *dos_date) {
    time_t now = time(NULL);
    struct tm t;
    localtime_r(&now, &t);
    if (t.tm_year + 1900 < 2024) {
        *dos_time = 0;
        *dos_date = (0 << 9) | (1 << 5) | 1;
        return;
    }
    *dos_time = (t.tm_hour << 11) | (t.tm_min << 5) | (t.tm_sec / 2);
    *dos_date = ((t.tm_year + 1900 - 1980) << 9) | ((t.tm_mon + 1) << 5) | t.tm_mday;
}

// Fields shared by a file's local header and its central-directory entry,
// from "version needed" up to "file name length".
static uint8_t *put_zip_common(uint8_t *p, uint16_t tm, uint16_t dt,
                               uint32_t crc, uint32_t size, uint16_t name_len) {
    p = put16(p, 20);        // version needed to extract (2.0)
    p = put16(p, 0x0008);    // flags: sizes and checksum in the data descriptor
    p = put16(p, 0);         // method: stored
    p = put16(p, tm);
    p = put16(p, dt);
    p = put32(p, crc);
    p = put32(p, size);      // compressed size (same: stored)
    p = put32(p, size);
    p = put16(p, name_len);
    p = put16(p, 0);         // extra field length
    return p;
}

static esp_err_t zip_send(httpd_req_t *req, const void *data, size_t len, uint32_t *total) {
    *total += len;
    return httpd_resp_send_chunk(req, data, len);
}

static esp_err_t logs_zip_handler(httpd_req_t *req) {
    file_entry_t *files;
    int n = read_files(&files);
    if (n < 0) return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "No SD card found");

    zip_entry_t *entries = heap_caps_calloc(n > 0 ? n : 1, sizeof(*entries), MALLOC_CAP_SPIRAM);
    char *buf = heap_caps_malloc(SEND_CHUNK_BYTES, MALLOC_CAP_SPIRAM);
    if (entries == NULL || buf == NULL) {
        free(entries);
        free(buf);
        free_files(files, n);
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    }

    uint16_t tm, dt;
    zip_dos_time(&tm, &dt);
    httpd_resp_set_type(req, "application/zip");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"mmdash_logs.zip\"");

    esp_err_t err = ESP_OK;
    uint32_t total = 0;
    uint8_t hdr[64];
    char path[300];
    int count = 0;
    for (int i = 0; i < n && err == ESP_OK; i++) {
        zip_entry_t *e = &entries[i];
        e->offset = UINT32_MAX;   // marks "not in the zip"
        if (!is_zipped_file(files[i].name)) continue;
        uint16_t name_len = strlen(files[i].name);
        if (files[i].size < 0 || (uint64_t)total + files[i].size + name_len + 256 > 0xFFF00000ULL) continue;
        snprintf(path, sizeof(path), BSP_SD_MOUNT_POINT "/%s", files[i].name);
        FILE *f = fopen(path, "rb");
        if (f == NULL) continue;

        e->offset = total;
        uint8_t *p = put32(hdr, 0x04034b50);   // local file header
        p = put_zip_common(p, tm, dt, 0, 0, name_len);
        err = zip_send(req, hdr, p - hdr, &total);
        if (err == ESP_OK) err = zip_send(req, files[i].name, name_len, &total);

        size_t got;
        while (err == ESP_OK && (got = fread(buf, 1, SEND_CHUNK_BYTES, f)) > 0) {
            e->crc = esp_crc32_le(e->crc, (const uint8_t *)buf, got);
            e->size += got;
            err = zip_send(req, buf, got, &total);
        }
        fclose(f);

        p = put32(hdr, 0x08074b50);            // data descriptor
        p = put32(p, e->crc);
        p = put32(p, e->size);
        p = put32(p, e->size);
        if (err == ESP_OK) err = zip_send(req, hdr, p - hdr, &total);
        count++;
    }

    // Central directory: one entry per file, then the end record.
    uint32_t cd_start = total;
    for (int i = 0; i < n && err == ESP_OK; i++) {
        zip_entry_t *e = &entries[i];
        if (e->offset == UINT32_MAX) continue;
        uint16_t name_len = strlen(files[i].name);
        uint8_t *p = put32(hdr, 0x02014b50);
        p = put16(p, 20);                      // version made by (2.0, MS-DOS)
        p = put_zip_common(p, tm, dt, e->crc, e->size, name_len);
        p = put16(p, 0);                       // file comment length
        p = put16(p, 0);                       // disk number
        p = put16(p, 0);                       // internal attributes
        p = put32(p, 0);                       // external attributes
        p = put32(p, e->offset);
        err = zip_send(req, hdr, p - hdr, &total);
        if (err == ESP_OK) err = zip_send(req, files[i].name, name_len, &total);
    }
    if (err == ESP_OK) {
        uint8_t *p = put32(hdr, 0x06054b50);   // end of central directory
        p = put16(p, 0);
        p = put16(p, 0);
        p = put16(p, count);
        p = put16(p, count);
        p = put32(p, total - cd_start);
        p = put32(p, cd_start);
        p = put16(p, 0);                       // comment length
        err = zip_send(req, hdr, p - hdr, &total);
    }

    free(buf);
    free(entries);
    free_files(files, n);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Logs zip: download stopped part way (%s)", esp_err_to_name(err));
        return err;   // browser gave up
    }
    ESP_LOGI(TAG, "Logs zip: sent %d file(s), %lu bytes", count, (unsigned long)total);
    return httpd_resp_send_chunk(req, NULL, 0);
}

static esp_err_t start_server(void) {
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.uri_match_fn = httpd_uri_match_wildcard;
    cfg.stack_size = 8192;
    ESP_RETURN_ON_ERROR(httpd_start(&s_server, &cfg), TAG, "httpd_start");

    static const httpd_uri_t list = { .uri = "/", .method = HTTP_GET, .handler = list_handler };
    static const httpd_uri_t file = { .uri = FILE_URI_PREFIX "*", .method = HTTP_GET, .handler = file_handler };
    static const httpd_uri_t clear = { .uri = "/clear", .method = HTTP_POST, .handler = clear_handler };
    static const httpd_uri_t format = { .uri = "/format", .method = HTTP_POST, .handler = format_handler };
    static const httpd_uri_t logs_zip = { .uri = LOGS_ZIP_URI, .method = HTTP_GET, .handler = logs_zip_handler };
    httpd_register_uri_handler(s_server, &list);
    httpd_register_uri_handler(s_server, &file);
    httpd_register_uri_handler(s_server, &clear);
    httpd_register_uri_handler(s_server, &logs_zip);
    httpd_register_uri_handler(s_server, &format);
    return ESP_OK;
}

//------------------------------ Wi-Fi on/off ------------------------------//

static esp_err_t wifi_first_init(void) {
    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "netif");
    esp_err_t err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;   // already made is fine
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&init), TAG, "esp_wifi_init");
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG, "storage");
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_AP), TAG, "mode");

    wifi_config_t ap = {
        .ap = {
            .ssid           = WIFI_FILES_SSID,
            .ssid_len       = sizeof(WIFI_FILES_SSID) - 1,
            .password       = WIFI_FILES_PASSWORD,
            .channel        = AP_CHANNEL,
            .max_connection = AP_MAX_CLIENTS,
            .authmode       = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_AP, &ap), TAG, "config");
    s_wifi_ready = true;
    return ESP_OK;
}

static esp_err_t wifi_on(void) {
    if (!s_wifi_ready) ESP_RETURN_ON_ERROR(wifi_first_init(), TAG, "init");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "esp_wifi_start");
    return start_server();
}

static void wifi_off(void) {
    if (s_server) {
        httpd_stop(s_server);
        s_server = NULL;
    }
    if (s_wifi_ready) esp_wifi_stop();
}

static void show_status(const char *text, bool on) {
    bsp_display_lock((uint32_t)-1);
    lv_label_set_text(ui_WifiStatus, text);
    if (on) lv_obj_add_state(ui_WifiSwitch, LV_STATE_CHECKED);
    else    lv_obj_remove_state(ui_WifiSwitch, LV_STATE_CHECKED);
    bsp_display_unlock();
}

static void wifi_task(void *arg) {
    bool want_on;
    for (;;) {
        xQueueReceive(s_requests, &want_on, portMAX_DELAY);
        if (want_on && s_server == NULL) {
            show_status("Starting Wi-Fi...", true);
            esp_err_t err = wifi_on();
            if (err == ESP_OK) {
                ESP_LOGI(TAG, "Wi-Fi on: join %s, open http://192.168.4.1", WIFI_FILES_SSID);
                show_status(WIFI_FILES_SSID "  /  " WIFI_FILES_PASSWORD "\nhttp://192.168.4.1", true);
            } else {
                ESP_LOGE(TAG, "Wi-Fi failed to start: %s", esp_err_to_name(err));
                wifi_off();
                show_status("Wi-Fi failed - see log", false);
            }
        } else if (!want_on && s_server != NULL) {
            wifi_off();
            ESP_LOGI(TAG, "Wi-Fi off");
            show_status("", false);
        }
    }
}

//------------------------------ Settings UI ------------------------------//

// Runs in the LVGL task: just pass the request on, never block here.
static void switch_changed_cb(lv_event_t *e) {
    bool on = lv_obj_has_state(ui_WifiSwitch, LV_STATE_CHECKED);
    xQueueSend(s_requests, &on, 0);
}

// The switch (ui_WifiSwitch) and status line (ui_WifiStatus) are designed in
// SquareLine on the Settings3 screen; this only wires them up.
void wifi_files_ui_init(void) {
    lv_label_set_text(ui_WifiStatus, "");
    lv_obj_add_event_cb(ui_WifiSwitch, switch_changed_cb, LV_EVENT_VALUE_CHANGED, NULL);

    s_requests = xQueueCreate(4, sizeof(bool));
    xTaskCreatePinnedToCore(wifi_task, "wifi_files", 4096, NULL, 2, NULL, CORE_SENSORS);
}
