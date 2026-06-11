#include <inttypes.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "esp_log.h"
#include "bsp/m5stack_core_s3.h"
#include "esp_codec_dev.h"
#include "usb_device_uac.h"

#include "uac_mic.h"

static const char *TAG = "uac_mic";

static esp_codec_dev_handle_t s_mic;
static bool s_muted;
static void (*s_on_mute_changed)(bool muted);
static volatile float s_level;  /* 0.0-1.0 の平滑化済み入力レベル（表情の音反応用） */
static volatile TickType_t s_level_tick;

float uac_mic_get_level(void)
{
    /* ホストが録音していないと input_cb が止まり値が凍結するので、古い値は0扱い */
    if (xTaskGetTickCount() - s_level_tick > pdMS_TO_TICKS(500)) {
        return 0.0f;
    }
    return s_level;
}

void uac_mic_set_mute(bool mute)
{
    s_muted = mute;
    esp_codec_dev_set_in_mute(s_mic, mute);
    if (s_on_mute_changed) {
        s_on_mute_changed(mute);
    }
}

bool uac_mic_is_muted(void)
{
    return s_muted;
}

void uac_mic_set_on_mute_changed(void (*cb)(bool muted))
{
    s_on_mute_changed = cb;
}

static esp_err_t uac_input_cb(uint8_t *buf, size_t len, size_t *bytes_read, void *arg)
{
    if (esp_codec_dev_read(s_mic, buf, len) == ESP_CODEC_DEV_OK) {
        *bytes_read = len;

        const int16_t *samples = (const int16_t *)buf;
        size_t n = len / sizeof(int16_t);
        uint64_t acc = 0;
        for (size_t i = 0; i < n; i++) {
            acc += (int32_t)samples[i] * samples[i];
        }
        float rms = sqrtf((float)(acc / n)) / 32768.0f;
        s_level = s_level * 0.6f + rms * 0.4f;
        s_level_tick = xTaskGetTickCount();
    } else {
        *bytes_read = 0;
        s_level *= 0.8f;
    }
    return ESP_OK;
}

/* ES7210 の入力ゲイン可動域。ホストの音量 0-100% をこの範囲に線形マップする */
#define MIC_GAIN_MIN_DB  0.0f
#define MIC_GAIN_MAX_DB  37.5f
#define MIC_GAIN_DEFAULT_DB  34.5f

static void uac_set_mute_cb(uint32_t mute, void *arg)
{
    ESP_LOGI(TAG, "host set mute: %" PRIu32, mute);
    uac_mic_set_mute(mute != 0);
}

static void uac_set_volume_cb(uint32_t volume, void *arg)
{
    float gain = MIC_GAIN_MIN_DB + (MIC_GAIN_MAX_DB - MIC_GAIN_MIN_DB) * (float)volume / 100.0f;
    ESP_LOGI(TAG, "host set volume: %" PRIu32 "%% -> gain %.1f dB", volume, gain);
    esp_codec_dev_set_in_gain(s_mic, gain);
}

esp_err_t uac_mic_start(void)
{
    ESP_RETURN_ON_ERROR(bsp_audio_init(NULL), TAG, "bsp_audio_init failed");

    s_mic = bsp_audio_codec_microphone_init();
    ESP_RETURN_ON_FALSE(s_mic, ESP_FAIL, TAG, "microphone init failed");
    ESP_RETURN_ON_ERROR(esp_codec_dev_set_in_gain(s_mic, MIC_GAIN_DEFAULT_DB), TAG, "set gain failed");

    esp_codec_dev_sample_info_t fs = {
        .sample_rate = CONFIG_UAC_SAMPLE_RATE,
        .channel = CONFIG_UAC_MIC_CHANNEL_NUM,
        .bits_per_sample = 16,
    };
    ESP_RETURN_ON_ERROR(esp_codec_dev_open(s_mic, &fs), TAG, "codec open failed");

    uac_device_config_t config = {
        .input_cb = uac_input_cb,
        .output_cb = NULL,
        .set_mute_cb = uac_set_mute_cb,
        .set_volume_cb = uac_set_volume_cb,
        .cb_ctx = NULL,
    };
    ESP_RETURN_ON_ERROR(uac_device_init(&config), TAG, "uac init failed");

    ESP_LOGI(TAG, "UAC mic running: %d Hz / %d ch / 16-bit",
             CONFIG_UAC_SAMPLE_RATE, CONFIG_UAC_MIC_CHANNEL_NUM);
    return ESP_OK;
}
