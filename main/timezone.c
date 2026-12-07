// Settings > Time Zone dropdown (ui_TimeZone) - see timezone.h.

#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "esp_log.h"
#include "nvs.h"
#include "lvgl.h"
#include "ui.h"
#include "ui_state.h"
#include "timezone.h"

static const char *TAG = "TIMEZONE";
static const char *NVS_KEY = "timezone";
#define DEFAULT_LABEL  "UTC+12 New Zealand"

// Label shown in the dropdown, and the POSIX TZ rule (offset + daylight-saving
// dates) the C library uses. Offsets in the labels are standard (winter) time.
// Rules as of 2026: Mexico, Brazil, Iran and Fiji no longer use daylight
// saving; Egypt brought it back in 2023. To change a country's rule, edit its
// line here. The saved setting is the label, so lines can be added or
// reordered safely - but renaming a label resets anyone using it to the default.
static const struct { const char *label; const char *tz; } ZONES[] = {
    { "UTC-11 American Samoa",              "SST11" },
    { "UTC-10 Hawaii",                      "HST10" },
    { "UTC-9 Alaska",                       "AKST9AKDT,M3.2.0,M11.1.0" },
    { "UTC-8 Pacific (US, Canada)",         "PST8PDT,M3.2.0,M11.1.0" },
    { "UTC-7 Mountain (US, Canada)",        "MST7MDT,M3.2.0,M11.1.0" },
    { "UTC-7 Arizona",                      "MST7" },
    { "UTC-6 Central (US, Canada)",         "CST6CDT,M3.2.0,M11.1.0" },
    { "UTC-6 Mexico City, Central America", "CST6" },
    { "UTC-5 Eastern (US, Canada)",         "EST5EDT,M3.2.0,M11.1.0" },
    { "UTC-5 Bogota, Lima, Quito",          "<-05>5" },
    { "UTC-4 Atlantic (Canada)",            "AST4ADT,M3.2.0,M11.1.0" },
    { "UTC-4 Caracas, La Paz",              "<-04>4" },
    { "UTC-4 Santiago",                     "<-04>4<-03>,M9.1.6/24,M4.1.6/24" },
    { "UTC-3:30 Newfoundland",              "NST3:30NDT,M3.2.0,M11.1.0" },
    { "UTC-3 Buenos Aires, Sao Paulo",      "<-03>3" },
    { "UTC-2 Mid-Atlantic",                 "<-02>2" },
    { "UTC-1 Azores",                       "<-01>1<+00>,M3.5.0/0,M10.5.0/1" },
    { "UTC+0 UTC",                          "UTC0" },
    { "UTC+0 London, Dublin, Lisbon",       "GMT0BST,M3.5.0/1,M10.5.0" },
    { "UTC+0 Reykjavik, Accra",             "GMT0" },
    { "UTC+1 Paris, Berlin, Rome, Madrid",  "CET-1CEST,M3.5.0,M10.5.0/3" },
    { "UTC+1 Lagos, West Africa",           "WAT-1" },
    { "UTC+2 Athens, Helsinki, Kyiv",       "EET-2EEST,M3.5.0/3,M10.5.0/4" },
    { "UTC+2 Cairo",                        "EET-2EEST,M4.5.5/0,M10.5.4/24" },
    { "UTC+2 Jerusalem",                    "IST-2IDT,M3.4.4/26,M10.5.0" },
    { "UTC+2 Johannesburg",                 "SAST-2" },
    { "UTC+3 Moscow, Istanbul",             "<+03>-3" },
    { "UTC+3 Riyadh, Nairobi",              "<+03>-3" },
    { "UTC+3:30 Tehran",                    "<+0330>-3:30" },
    { "UTC+4 Dubai",                        "<+04>-4" },
    { "UTC+4:30 Kabul",                     "<+0430>-4:30" },
    { "UTC+5 Karachi, Tashkent",            "<+05>-5" },
    { "UTC+5:30 India, Sri Lanka",          "IST-5:30" },
    { "UTC+5:45 Kathmandu",                 "<+0545>-5:45" },
    { "UTC+6 Dhaka",                        "<+06>-6" },
    { "UTC+6:30 Yangon",                    "<+0630>-6:30" },
    { "UTC+7 Bangkok, Jakarta, Hanoi",      "<+07>-7" },
    { "UTC+8 China, Singapore, Perth",      "<+08>-8" },
    { "UTC+9 Japan, Korea",                 "JST-9" },
    { "UTC+9:30 Darwin",                    "ACST-9:30" },
    { "UTC+9:30 Adelaide",                  "ACST-9:30ACDT,M10.1.0,M4.1.0/3" },
    { "UTC+10 Brisbane",                    "AEST-10" },
    { "UTC+10 Sydney, Melbourne, Hobart",   "AEST-10AEDT,M10.1.0,M4.1.0/3" },
    { "UTC+11 Noumea, Solomon Islands",     "<+11>-11" },
    { "UTC+12 New Zealand",                 "NZST-12NZDT-13,M9.5.0,M4.1.0/3" },
    { "UTC+12 Fiji",                        "<+12>-12" },
    { "UTC+12:45 Chatham Islands",          "<+1245>-12:45<+1345>,M9.5.0/2:45,M4.1.0/3:45" },
    { "UTC+13 Tonga, Samoa",                "<+13>-13" },
};
#define NUM_ZONES  (sizeof(ZONES) / sizeof(ZONES[0]))

static int find_zone(const char *label) {
    for (int i = 0; i < (int)NUM_ZONES; i++) {
        if (strcmp(ZONES[i].label, label) == 0) return i;
    }
    return -1;
}

static void apply(int i) {
    setenv("TZ", ZONES[i].tz, 1);
    tzset();
}

static void dropdown_changed_cb(lv_event_t *e) {
    int i = (int)lv_dropdown_get_selected(ui_TimeZone);
    if (i < 0 || i >= (int)NUM_ZONES) return;
    apply(i);
    nvs_set_str(ui_state_get_handle(), NVS_KEY, ZONES[i].label);
    nvs_commit(ui_state_get_handle());
    ESP_LOGW(TAG, "Time zone -> %s", ZONES[i].label);   // W: logged at every Debug Level
}

void timezone_init(void) {
    // The dropdown's options always come from ZONES, so the list and the
    // rules can't get out of step with what was typed into SquareLine.
    size_t len = 0;
    for (size_t i = 0; i < NUM_ZONES; i++) len += strlen(ZONES[i].label) + 1;
    char *options = lv_malloc(len);
    options[0] = '\0';
    for (size_t i = 0; i < NUM_ZONES; i++) {
        strcat(options, ZONES[i].label);
        if (i + 1 < NUM_ZONES) strcat(options, "\n");
    }
    lv_dropdown_set_options(ui_TimeZone, options);   // copies the text
    lv_free(options);

    char saved[48] = DEFAULT_LABEL;
    size_t saved_len = sizeof(saved);
    nvs_get_str(ui_state_get_handle(), NVS_KEY, saved, &saved_len);   // keeps default if none
    int i = find_zone(saved);
    if (i < 0) i = find_zone(DEFAULT_LABEL);

    apply(i);
    lv_dropdown_set_selected(ui_TimeZone, (uint32_t)i);
    lv_obj_add_event_cb(ui_TimeZone, dropdown_changed_cb, LV_EVENT_VALUE_CHANGED, NULL);
}
