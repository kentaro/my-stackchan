/*
 * my-stackchan: M5Stack 公式 StackChan (CoreS3 / K151) のカスタムファームウェア。
 * 機能はモジュール単位で main から起動する。
 */
#include "esp_log.h"
#include "uac_mic.h"
#include "face.h"
#include "body.h"

static const char *TAG = "my-stackchan";

void app_main(void)
{
    ESP_ERROR_CHECK(uac_mic_start());
    ESP_ERROR_CHECK(face_start());
    if (body_start() != ESP_OK) {
        ESP_LOGW(TAG, "body disabled (servo init failed)");
    }
    ESP_LOGI(TAG, "all features started");
}
