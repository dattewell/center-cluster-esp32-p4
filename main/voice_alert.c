#include "voice_alert.h"
#include "build_config.h"
#include "bsp/esp-bsp.h"
#include "esp_codec_dev.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdbool.h>
#include <stdint.h>

static const char *TAG = "VOICE";

// The warning is spoken when the coolant goes above ON, and cannot be
// triggered again until it has dropped below OFF. The gap stops a reading
// hovering around 100 C from setting it off over and over.
#define COOLANT_ALERT_ON_C        100.0f
#define COOLANT_ALERT_OFF_C        97.0f

// While the coolant stays hot the warning is repeated this often.
#define COOLANT_ALERT_REPEAT_MS   60000

// Speaker volume, 0-100. Loud, because it has to be heard over the engine.
#define VOICE_VOLUME              90

// The clip is stored as raw sound samples in exactly this format, so it can
// be sent to the speaker as it is. Regenerate it with (macOS):
//   say -v Daniel -o alert.aiff "Check engine temperature."
//   ffmpeg -i alert.aiff -af "adelay=150:all=1,apad=pad_dur=0.2,loudnorm=I=-14:TP=-1.5"
//          -ar 16000 -ac 2 -f s16le main/audio/check_engine_temp_16k_stereo.pcm
// (the ffmpeg command is one line)
#define CLIP_SAMPLE_RATE_HZ       16000
#define CLIP_CHANNELS             2
#define CLIP_BITS                 16
#define CLIP_CHUNK_BYTES          2048

// The clip itself, built into the firmware (see EMBED_FILES in CMakeLists.txt).
extern const uint8_t clip_start[] asm("_binary_check_engine_temp_16k_stereo_pcm_start");
extern const uint8_t clip_end[]   asm("_binary_check_engine_temp_16k_stereo_pcm_end");

static esp_codec_dev_handle_t s_speaker = NULL;
static TaskHandle_t s_task = NULL;

// Waits to be asked, then plays the clip from start to finish. Playing takes
// about two seconds, which is why it has its own task: the sensor task that
// asks for the warning must not stop measuring while it is spoken.
static void voice_task(void *arg) {
    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        esp_codec_dev_sample_info_t format = {
            .sample_rate = CLIP_SAMPLE_RATE_HZ,
            .channel = CLIP_CHANNELS,
            .bits_per_sample = CLIP_BITS,
        };
        // Opening switches the amplifier on; closing switches it off again, so
        // the speaker doesn't hiss between warnings.
        if (esp_codec_dev_open(s_speaker, &format) != ESP_CODEC_DEV_OK) {
            ESP_LOGE(TAG, "Could not open the speaker");
            continue;
        }
        esp_codec_dev_set_out_vol(s_speaker, VOICE_VOLUME);

        const uint8_t *pos = clip_start;
        while (pos < clip_end) {
            int len = clip_end - pos;
            if (len > CLIP_CHUNK_BYTES) len = CLIP_CHUNK_BYTES;
            if (esp_codec_dev_write(s_speaker, (void *)pos, len) != ESP_CODEC_DEV_OK) break;
            pos += len;
        }
        esp_codec_dev_close(s_speaker);
    }
}

void voice_alert_init(void) {
    // Returns NULL if the audio chip does not answer. That relies on
    // CONFIG_BSP_ERROR_CHECK being off (see sdkconfig.defaults); with it on,
    // the BSP reboots the dash instead of returning.
    s_speaker = bsp_audio_codec_speaker_init();
    if (s_speaker == NULL) {
        ESP_LOGE(TAG, "Speaker init failed - spoken warnings are disabled");
        return;
    }
    // With the other background tasks; one priority step below the sensors.
    xTaskCreatePinnedToCore(voice_task, "voice_task", 4096, NULL, 4, &s_task, CORE_SENSORS);
}

void voice_alert_coolant_update(float coolant_c) {
    static bool hot = false;
    static int64_t last_spoken_ms = 0;

    if (s_task == NULL) return;

    if (coolant_c < COOLANT_ALERT_OFF_C) {
        hot = false;
        return;
    }

    int64_t now_ms = esp_timer_get_time() / 1000;
    bool just_went_hot = !hot && coolant_c > COOLANT_ALERT_ON_C;
    bool repeat_due = hot && (now_ms - last_spoken_ms >= COOLANT_ALERT_REPEAT_MS);

    if (just_went_hot || repeat_due) {
        hot = true;
        last_spoken_ms = now_ms;
        ESP_LOGW(TAG, "Check engine temperature (%.1f C)", coolant_c);
        xTaskNotifyGive(s_task);
    }
}
