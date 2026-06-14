/*
 * UAC マイク機能: ES7210 デュアルマイク → esp-sr AFE (BSS/NS/AGC) → USB Audio Class。
 * 16kHz/16bit/1ch。AFE は常時回すので入力レベル(音反応)はホストの録音状態と無関係に取れる。
 */
#include <inttypes.h>
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/ringbuf.h"
#include "esp_check.h"
#include "esp_log.h"
#include "bsp/m5stack_core_s3.h"
#include "esp_codec_dev.h"
#include "usb_device_uac.h"
#include "esp_afe_sr_models.h"
#include "esp_afe_sr_iface.h"
#include "esp_afe_config.h"

#include "uac_mic.h"

static const char *TAG = "uac_mic";

#define RINGBUF_MS 200  /* ホストへ渡すまでの最大バッファ */

static esp_codec_dev_handle_t s_mic;
static bool s_muted;
static void (*s_on_mute_changed)(bool muted);
static volatile float s_level;  /* 0.0-1.0 の平滑化済み入力レベル（表情の音反応用） */
static volatile TickType_t s_level_tick;
static volatile TickType_t s_host_tick;  /* ホストが最後に音声を読んだ時刻 */

bool uac_mic_host_active(void)
{
    return xTaskGetTickCount() - s_host_tick < pdMS_TO_TICKS(1000);
}

static const esp_afe_sr_iface_t *s_afe_iface;
static esp_afe_sr_data_t *s_afe;
static RingbufHandle_t s_rb;

float uac_mic_get_level(void)
{
    /* 値が更新されなくなったら0扱い（凍結防止） */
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

/* コーデックからデュアルマイクPCMを読んでAFEに食わせる */
static void afe_feed_task(void *arg)
{
    int chunk = s_afe_iface->get_feed_chunksize(s_afe);
    int ch = s_afe_iface->get_feed_channel_num(s_afe);
    size_t bytes = (size_t)chunk * ch * sizeof(int16_t);
    int16_t *buf = malloc(bytes);
    assert(buf);
    ESP_LOGI(TAG, "afe feed: %d samples x %d ch", chunk, ch);

    while (true) {
        if (esp_codec_dev_read(s_mic, buf, bytes) == ESP_CODEC_DEV_OK) {
            s_afe_iface->feed(s_afe, buf);
        } else {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}

/* AFEの処理済みモノラル音声を取り出してリングバッファへ */
static void afe_fetch_task(void *arg)
{
    while (true) {
        afe_fetch_result_t *res = s_afe_iface->fetch(s_afe);
        if (!res || res->data_size <= 0) {
            /* 失敗時はディレイを入れる。入れないとこのコアを100%占有して
             * 他タスク(カメラ追従など)を餓死させる */
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        /* 入力レベル更新（表情・首振りの音反応用） */
        size_t n = res->data_size / sizeof(int16_t);
        uint64_t acc = 0;
        for (size_t i = 0; i < n; i++) {
            acc += (int32_t)res->data[i] * res->data[i];
        }
        float rms = sqrtf((float)(acc / n)) / 32768.0f;
        s_level = s_level * 0.6f + rms * 0.4f;
        s_level_tick = xTaskGetTickCount();

        /* ホストが読んでいなければ古いデータを捨てて詰め直す */
        if (xRingbufferSend(s_rb, res->data, res->data_size, 0) != pdTRUE) {
            size_t stale = 0;
            void *item = xRingbufferReceiveUpTo(s_rb, &stale, 0, res->data_size);
            if (item) {
                vRingbufferReturnItem(s_rb, item);
            }
            xRingbufferSend(s_rb, res->data, res->data_size, 0);
        }
    }
}

static esp_err_t uac_input_cb(uint8_t *buf, size_t len, size_t *bytes_read, void *arg)
{
    s_host_tick = xTaskGetTickCount();
    size_t total = 0;
    TickType_t timeout = pdMS_TO_TICKS(20);
    while (total < len) {
        size_t got = 0;
        void *item = xRingbufferReceiveUpTo(s_rb, &got, timeout, len - total);
        if (!item) {
            break;
        }
        memcpy(buf + total, item, got);
        vRingbufferReturnItem(s_rb, item);
        total += got;
        timeout = 0;
    }
    if (total < len) {
        memset(buf + total, 0, len - total);
    }
    *bytes_read = len;
    return ESP_OK;
}

static void uac_set_mute_cb(uint32_t mute, void *arg)
{
    ESP_LOGI(TAG, "host set mute: %" PRIu32, mute);
    uac_mic_set_mute(mute != 0);
}

/* ES7210 の入力ゲイン可動域。ホストの音量 0-100% をこの範囲に線形マップする */
#define MIC_GAIN_MIN_DB  0.0f
#define MIC_GAIN_MAX_DB  37.5f
#define MIC_GAIN_DEFAULT_DB  34.5f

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

    /* AFE: デュアルマイク(MM) 16kHz, BSS(SE)+NS(WebRTC)+AGC, VCモード。
     * NSはモデル不要のWebRTC（NSNET2はモデルパーティション依存で不安定だったため不採用） */
    afe_config_t *cfg = afe_config_init("MM", NULL, AFE_TYPE_VC, AFE_MODE_HIGH_PERF);
    ESP_RETURN_ON_FALSE(cfg, ESP_FAIL, TAG, "afe config failed");
    cfg->aec_init = false;
    cfg->se_init = true;
    cfg->ns_init = true;
    cfg->afe_ns_mode = AFE_NS_MODE_WEBRTC;
    cfg->agc_init = true;
    cfg->vad_init = false;
    cfg->wakenet_init = false;
    s_afe_iface = esp_afe_handle_from_config(cfg);
    ESP_RETURN_ON_FALSE(s_afe_iface, ESP_FAIL, TAG, "afe iface failed");
    s_afe = s_afe_iface->create_from_config(cfg);
    ESP_RETURN_ON_FALSE(s_afe, ESP_FAIL, TAG, "afe create failed");

    /* コーデック: AFE入力に合わせて 16kHz/16bit/2ch */
    esp_codec_dev_sample_info_t fs = {
        .sample_rate = 16000,
        .channel = 2,
        .bits_per_sample = 16,
    };
    ESP_RETURN_ON_ERROR(esp_codec_dev_open(s_mic, &fs), TAG, "codec open failed");

    s_rb = xRingbufferCreate(16000 * 2 * RINGBUF_MS / 1000, RINGBUF_TYPE_BYTEBUF);
    ESP_RETURN_ON_FALSE(s_rb, ESP_ERR_NO_MEM, TAG, "ringbuf failed");

    BaseType_t ok = xTaskCreatePinnedToCore(afe_feed_task, "afe_feed", 4096, NULL, 10, NULL, 0);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_FAIL, TAG, "feed task failed");
    ok = xTaskCreatePinnedToCore(afe_fetch_task, "afe_fetch", 8192, NULL, 10, NULL, 1);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_FAIL, TAG, "fetch task failed");

    uac_device_config_t config = {
        .input_cb = uac_input_cb,
        .output_cb = NULL,
        .set_mute_cb = uac_set_mute_cb,
        .set_volume_cb = uac_set_volume_cb,
        .cb_ctx = NULL,
    };
    ESP_RETURN_ON_ERROR(uac_device_init(&config), TAG, "uac init failed");

    ESP_LOGI(TAG, "UAC mic running: 16000 Hz / 1 ch / 16-bit with AFE (BSS+NS+AGC)");
    return ESP_OK;
}
