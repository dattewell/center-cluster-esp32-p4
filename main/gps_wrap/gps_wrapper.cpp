#include <math.h>
#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "TinyGPS++.h"
#include "gps_wrapper.h"

static const char *TAG_GPS = "GPS_SENSOR";

static TinyGPSPlus gps;

// Guards every access to `gps` above. gps_encode_char() (the writer) runs on
// gps_task, now pinned to core 1; several getters here (gps_has_fix() in
// particular) are read every 10ms by gauge_timer, which runs on taskLVGL,
// pinned to core 0 - a genuine cross-core race with no synchronization
// before this. A plain spinlock is enough since every critical section below
// is a short, non-blocking TinyGPS++ call with no I/O in it (same reasoning
// as main.c's g_gauge_data_mux). Does NOT cover the UBX parser state below -
// gps_ubx_feed_byte()/gps_ubx_query_chip_info() are only ever called from
// gps_task, so that state never crosses tasks.
static portMUX_TYPE gps_mux = portMUX_INITIALIZER_UNLOCKED;

// Minimal streaming UBX frame parser, run alongside the NMEA parser on the
// same raw byte stream. It only exists to catch a UBX-MON-VER (class 0x0A,
// id 0x04) reply to gps_ubx_query_chip_info() and log its version/extension
// strings as clean text instead of a raw binary dump; every other UBX
// message class is parsed just enough to validate and skip. Harmless to run
// on non-UBX streams - it just never finds a 0xB5 0x62 sync and does nothing.
typedef enum {
    UBX_WAIT_SYNC1,
    UBX_WAIT_SYNC2,
    UBX_CLASS,
    UBX_ID,
    UBX_LEN_LO,
    UBX_LEN_HI,
    UBX_PAYLOAD,
    UBX_CK_A,
    UBX_CK_B,
} ubx_parse_state_t;

#define UBX_MAX_PAYLOAD 220  // fixed 40-byte MON-VER body + up to 6 extension strings

static ubx_parse_state_t ubx_state = UBX_WAIT_SYNC1;
static uint8_t  ubx_class, ubx_id, ubx_ck_a, ubx_ck_b;
static uint16_t ubx_len, ubx_payload_idx;
static uint8_t  ubx_payload[UBX_MAX_PAYLOAD];

// UBX-MON-VER payload: 30-byte swVersion, 10-byte hwVersion, then zero or
// more 30-byte extension strings - each field null-padded/terminated ASCII.
static void ubx_log_mon_ver(const uint8_t *payload, uint16_t len) {
    if (len < 40) {
        ESP_LOGW(TAG_GPS, "UBX-MON-VER payload too short (%d bytes)", len);
        return;
    }
    char sw[31] = {0};
    char hw[11] = {0};
    memcpy(sw, payload, 30);
    memcpy(hw, payload + 30, 10);
    ESP_LOGI(TAG_GPS, "GPS chip swVersion: %s", sw);
    ESP_LOGI(TAG_GPS, "GPS chip hwVersion: %s", hw);

    for (uint16_t off = 40; (uint16_t)(off + 30) <= len; off += 30) {
        char ext[31] = {0};
        memcpy(ext, payload + off, 30);
        ESP_LOGI(TAG_GPS, "GPS chip extension: %s", ext);
    }
}

extern "C" {
// Thin C ABI around TinyGPS++ so the C application code can consume the C++
// parser without knowing about C++ types or name mangling.

void gps_encode_char(char c){
    // Feed one raw NMEA byte from the UART stream into TinyGPS++.
    taskENTER_CRITICAL(&gps_mux);
    gps.encode(c);
    taskEXIT_CRITICAL(&gps_mux);
}

/* =======================
   SPEED
   ======================= */

int gps_speed_updated(void){
    taskENTER_CRITICAL(&gps_mux);
    int updated = gps.speed.isUpdated();
    taskEXIT_CRITICAL(&gps_mux);
    return updated;
}

float gps_get_speed_mph(void){
    taskENTER_CRITICAL(&gps_mux);
    float mph = gps.speed.isValid() ? gps.speed.mph() : 0.0f;
    taskEXIT_CRITICAL(&gps_mux);
    return mph;
}

/* =======================
   FIX STATUS
   ======================= */

bool gps_has_fix(void){
    // Treat stale locations as no fix so the UI does not keep showing old data
    // after GPS reception drops out.
    taskENTER_CRITICAL(&gps_mux);
    bool fix = gps.location.isValid() && gps.location.age() < 2000;
    taskEXIT_CRITICAL(&gps_mux);
    return fix;
}

int gps_sats_used(void){
    taskENTER_CRITICAL(&gps_mux);
    int sats = gps.satellites.isValid() ? gps.satellites.value() : 0;
    taskEXIT_CRITICAL(&gps_mux);
    return sats;
}

float gps_hdop(void){
    taskENTER_CRITICAL(&gps_mux);
    float hdop = gps.hdop.isValid() ? gps.hdop.hdop() : -1.0f;
    taskEXIT_CRITICAL(&gps_mux);
    return hdop;
}

/* =======================
   LOCATION ACCESS
   ======================= */

bool gps_location_updated(void){
    taskENTER_CRITICAL(&gps_mux);
    bool updated = gps.location.isUpdated();
    taskEXIT_CRITICAL(&gps_mux);
    return updated;
}

bool gps_location_valid(void){
    taskENTER_CRITICAL(&gps_mux);
    bool valid = gps.location.isValid();
    taskEXIT_CRITICAL(&gps_mux);
    return valid;
}

double gps_get_lat(void){
    taskENTER_CRITICAL(&gps_mux);
    double lat = gps.location.lat();
    taskEXIT_CRITICAL(&gps_mux);
    return lat;
}

double gps_get_lon(void){
    taskENTER_CRITICAL(&gps_mux);
    double lon = gps.location.lng();
    taskEXIT_CRITICAL(&gps_mux);
    return lon;
}
// Altitude above mean sea level from GGA. NAN when not valid.
float gps_get_altitude_m(void){
    taskENTER_CRITICAL(&gps_mux);
    float m = gps.altitude.isValid() ? (float)gps.altitude.meters() : NAN;
    taskEXIT_CRITICAL(&gps_mux);
    return m;
}

float gps_get_course_deg(void){
    taskENTER_CRITICAL(&gps_mux);
    float deg = gps.course.isValid() ? gps.course.deg() : 0.0f;
    taskEXIT_CRITICAL(&gps_mux);
    return deg;
}

/* =======================
   TIME (UTC)
   ======================= */

bool gps_time_valid(void){
    taskENTER_CRITICAL(&gps_mux);
    bool valid = gps.time.isValid();
    taskEXIT_CRITICAL(&gps_mux);
    return valid;
}

int gps_get_hour(void){
    taskENTER_CRITICAL(&gps_mux);
    int hour = gps.time.isValid() ? gps.time.hour() : -1;
    taskEXIT_CRITICAL(&gps_mux);
    return hour;
}

int gps_get_minute(void){
    taskENTER_CRITICAL(&gps_mux);
    int minute = gps.time.isValid() ? gps.time.minute() : -1;
    taskEXIT_CRITICAL(&gps_mux);
    return minute;
}

int gps_get_second(void){
    taskENTER_CRITICAL(&gps_mux);
    int second = gps.time.isValid() ? gps.time.second() : -1;
    taskEXIT_CRITICAL(&gps_mux);
    return second;
}

bool gps_date_valid(void){
    taskENTER_CRITICAL(&gps_mux);
    bool valid = gps.date.isValid();
    taskEXIT_CRITICAL(&gps_mux);
    return valid;
}

int gps_get_year(void){
    taskENTER_CRITICAL(&gps_mux);
    int year = gps.date.isValid() ? gps.date.year() : -1;
    taskEXIT_CRITICAL(&gps_mux);
    return year;
}

int gps_get_month(void){
    taskENTER_CRITICAL(&gps_mux);
    int month = gps.date.isValid() ? gps.date.month() : -1;
    taskEXIT_CRITICAL(&gps_mux);
    return month;
}

int gps_get_day(void){
    taskENTER_CRITICAL(&gps_mux);
    int day = gps.date.isValid() ? gps.date.day() : -1;
    taskEXIT_CRITICAL(&gps_mux);
    return day;
}

/* =======================
   UBX (u-blox binary protocol)
   ======================= */

void gps_ubx_feed_byte(uint8_t b) {
    switch (ubx_state) {
        case UBX_WAIT_SYNC1:
            ubx_state = (b == 0xB5) ? UBX_WAIT_SYNC2 : UBX_WAIT_SYNC1;
            break;
        case UBX_WAIT_SYNC2:
            ubx_state = (b == 0x62) ? UBX_CLASS : UBX_WAIT_SYNC1;
            break;
        case UBX_CLASS:
            ubx_class = b;
            ubx_state = UBX_ID;
            break;
        case UBX_ID:
            ubx_id = b;
            ubx_state = UBX_LEN_LO;
            break;
        case UBX_LEN_LO:
            ubx_len = b;
            ubx_state = UBX_LEN_HI;
            break;
        case UBX_LEN_HI:
            ubx_len |= ((uint16_t)b << 8);
            ubx_payload_idx = 0;
            if (ubx_len == 0) {
                ubx_state = UBX_CK_A;
            } else if (ubx_len > UBX_MAX_PAYLOAD) {
                // Bigger than anything we care about (not a MON-VER reply) - resync.
                ubx_state = UBX_WAIT_SYNC1;
            } else {
                ubx_state = UBX_PAYLOAD;
            }
            break;
        case UBX_PAYLOAD:
            ubx_payload[ubx_payload_idx++] = b;
            if (ubx_payload_idx >= ubx_len) {
                ubx_state = UBX_CK_A;
            }
            break;
        case UBX_CK_A:
            ubx_ck_a = b;
            ubx_state = UBX_CK_B;
            break;
        case UBX_CK_B:
            ubx_ck_b = b;
            {
                uint8_t calc_a = 0, calc_b = 0;
                uint8_t hdr[4] = {ubx_class, ubx_id, (uint8_t)(ubx_len & 0xFF), (uint8_t)(ubx_len >> 8)};
                for (int i = 0; i < 4; i++) { calc_a += hdr[i]; calc_b += calc_a; }
                for (int i = 0; i < ubx_len; i++) { calc_a += ubx_payload[i]; calc_b += calc_a; }

                if (calc_a == ubx_ck_a && calc_b == ubx_ck_b) {
                    if (ubx_class == 0x0A && ubx_id == 0x04) {
                        ubx_log_mon_ver(ubx_payload, ubx_len);
                    } else if (ubx_class == 0x05 && ubx_len >= 2) {
                        // UBX-ACK-ACK (id 1) / UBX-ACK-NAK (id 0): the module's
                        // answer to a configuration message, e.g. the one sent
                        // by gps_ubx_configure_output(). Payload = class and id
                        // of the message being answered.
                        if (ubx_id == 0x01) {
                            ESP_LOGI(TAG_GPS, "GPS accepted config message 0x%02X/0x%02X",
                                     ubx_payload[0], ubx_payload[1]);
                        } else {
                            ESP_LOGW(TAG_GPS, "GPS REJECTED config message 0x%02X/0x%02X",
                                     ubx_payload[0], ubx_payload[1]);
                        }
                    }
                } else {
                    ESP_LOGW(TAG_GPS, "UBX checksum mismatch, class=0x%02X id=0x%02X", ubx_class, ubx_id);
                }
            }
            ubx_state = UBX_WAIT_SYNC1;
            break;
    }
}

void gps_ubx_query_chip_info(uart_port_t uart_num) {
    // Sends a UBX-MON-VER poll requesting the module's software/hardware
    // version and identifying extension strings. This is a fixed, well-known
    // byte sequence (class 0x0A, id 0x04, empty payload, with its checksum),
    // not something computed at runtime, since the payload never changes.
    static const uint8_t ubx_mon_ver_poll[] = {0xB5, 0x62, 0x0A, 0x04, 0x00, 0x00, 0x0E, 0x34};
    uart_write_bytes(uart_num, ubx_mon_ver_poll, sizeof(ubx_mon_ver_poll));
}

void gps_ubx_configure_output(uart_port_t uart_num, uint16_t fix_interval_ms) {
    // One UBX-CFG-VALSET message (class 0x06, id 0x8A) that sets:
    //   - how often the module works out a fix (CFG-RATE-MEAS, in ms)
    //   - which NMEA sentences it sends on its UART: only RMC (speed, time,
    //     position) and GGA (satellites, HDOP) are read by TinyGPS++, so GSV,
    //     GSA, GLL and VTG are switched off. GSV alone is several hundred
    //     bytes per fix; at 5 fixes a second it would not fit in 38400 baud.
    // Written to the module's RAM layer only, so nothing is stored in the
    // module: it goes back to its own defaults if power is lost, and this is
    // sent again at every boot.
    struct key_value { uint32_t key; uint8_t size; uint16_t value; };
    const key_value items[] = {
        { 0x30210001, 2, fix_interval_ms },  // CFG-RATE-MEAS
        { 0x209100ac, 1, 1 },                // CFG-MSGOUT-NMEA_ID_RMC_UART1
        { 0x209100bb, 1, 1 },                // CFG-MSGOUT-NMEA_ID_GGA_UART1
        { 0x209100c5, 1, 0 },                // CFG-MSGOUT-NMEA_ID_GSV_UART1
        { 0x209100c0, 1, 0 },                // CFG-MSGOUT-NMEA_ID_GSA_UART1
        { 0x209100ca, 1, 0 },                // CFG-MSGOUT-NMEA_ID_GLL_UART1
        { 0x209100b1, 1, 0 },                // CFG-MSGOUT-NMEA_ID_VTG_UART1
    };

    uint8_t msg[64];
    size_t n = 6;                 // sync, class, id and length are filled in below
    msg[n++] = 0x00;              // message version
    msg[n++] = 0x01;              // layer: RAM only
    msg[n++] = 0x00;              // reserved
    msg[n++] = 0x00;
    for (const key_value &kv : items) {
        for (int i = 0; i < 4; i++) msg[n++] = (uint8_t)(kv.key >> (8 * i));
        for (int i = 0; i < kv.size; i++) msg[n++] = (uint8_t)(kv.value >> (8 * i));
    }
    uint16_t payload_len = (uint16_t)(n - 6);
    msg[0] = 0xB5; msg[1] = 0x62; msg[2] = 0x06; msg[3] = 0x8A;
    msg[4] = (uint8_t)(payload_len & 0xFF);
    msg[5] = (uint8_t)(payload_len >> 8);

    uint8_t ck_a = 0, ck_b = 0;   // checksum covers class, id, length and payload
    for (size_t i = 2; i < n; i++) { ck_a += msg[i]; ck_b += ck_a; }
    msg[n++] = ck_a;
    msg[n++] = ck_b;

    uart_write_bytes(uart_num, msg, n);
    ESP_LOGI(TAG_GPS, "Asked GPS for a fix every %u ms, RMC+GGA sentences only", (unsigned)fix_interval_ms);
}

/* =======================
   DISTANCE
   ======================= */

double gps_distance_between(double lat1,
                            double lon1,
                            double lat2,
                            double lon2){
    // Reuse TinyGPS++'s distance helper for odometer increments between fixes.
    return TinyGPSPlus::distanceBetween(
        lat1,
        lon1,
        lat2,
        lon2
    );
}

}
