/*
 * stackchan-mic: M5Stack 公式 StackChan (CoreS3 / K151) のカスタムファームウェア。
 * 機能はモジュール単位で main から起動する。
 */
#include "esp_log.h"
#include "uac_mic.h"
#include "face.h"
#include "body.h"
#include "led.h"
#include "py32.h"
#include "tracker.h"

static const char *TAG = "stackchan-mic";

void app_main(void)
{
    ESP_ERROR_CHECK(uac_mic_start());
    ESP_ERROR_CHECK(face_start());
    if (py32_init() == ESP_OK) {
        if (body_start() != ESP_OK) {
            ESP_LOGW(TAG, "body disabled (servo init failed)");
        }
        if (led_start() != ESP_OK) {
            ESP_LOGW(TAG, "led disabled");
        }
    } else {
        ESP_LOGW(TAG, "py32 not found: body/led disabled");
    }
    if (tracker_start() != ESP_OK) {
        ESP_LOGW(TAG, "tracker disabled (camera init failed)");
    }
    ESP_LOGI(TAG, "all features started");
}
