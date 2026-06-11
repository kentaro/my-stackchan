#include <inttypes.h>
#include "esp_check.h"
#include "esp_log.h"
#include "bsp/m5stack_core_s3.h"
#include "esp_codec_dev.h"
#include "usb_device_uac.h"

#include "uac_mic.h"

static const char *TAG = "uac_mic";

static esp_codec_dev_handle_t s_mic;

static esp_err_t uac_input_cb(uint8_t *buf, size_t len, size_t *bytes_read, void *arg)
{
    if (esp_codec_dev_read(s_mic, buf, len) == ESP_CODEC_DEV_OK) {
        *bytes_read = len;
    } else {
        *bytes_read = 0;
    }
    return ESP_OK;
}

static void uac_set_mute_cb(uint32_t mute, void *arg)
{
    ESP_LOGI(TAG, "host set mute: %" PRIu32, mute);
}

static void uac_set_volume_cb(uint32_t volume, void *arg)
{
    ESP_LOGI(TAG, "host set volume: %" PRIu32, volume);
}

esp_err_t uac_mic_start(void)
{
    ESP_RETURN_ON_ERROR(bsp_audio_init(NULL), TAG, "bsp_audio_init failed");

    s_mic = bsp_audio_codec_microphone_init();
    ESP_RETURN_ON_FALSE(s_mic, ESP_FAIL, TAG, "microphone init failed");
    ESP_RETURN_ON_ERROR(esp_codec_dev_set_in_gain(s_mic, 30.0), TAG, "set gain failed");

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
