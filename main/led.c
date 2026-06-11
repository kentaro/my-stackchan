#include <math.h>
#include <string.h>
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "led.h"
#include "py32.h"
#include "uac_mic.h"

static const char *TAG = "led";

#define LED_COUNT 12
#define LED_TICK_MS 100

static volatile bool s_enabled = true;

static void show(const uint8_t rgb[][3])
{
    uint8_t buf[LED_COUNT * 2];
    for (int i = 0; i < LED_COUNT; i++) {
        uint16_t c = ((rgb[i][0] & 0xF8) << 8) | ((rgb[i][1] & 0xFC) << 3) | (rgb[i][2] >> 3);
        buf[i * 2] = c & 0xFF;
        buf[i * 2 + 1] = c >> 8;
    }
    if (py32_write(PY32_REG_LED_RAM, buf, sizeof(buf)) == ESP_OK) {
        uint8_t cfg = 0;
        if (py32_read8(PY32_REG_LED_CFG, &cfg) == ESP_OK) {
            py32_write8(PY32_REG_LED_CFG, cfg | (1 << 6));
        }
    }
}

static void fill_all(uint8_t rgb[][3], float r, float g, float b)
{
    for (int i = 0; i < LED_COUNT; i++) {
        rgb[i][0] = (uint8_t)fminf(r, 255.0f);
        rgb[i][1] = (uint8_t)fminf(g, 255.0f);
        rgb[i][2] = (uint8_t)fminf(b, 255.0f);
    }
}

static void led_task(void *arg)
{
    float t = 0;
    uint8_t rgb[LED_COUNT][3];

    while (true) {
        t += LED_TICK_MS / 1000.0f;

        if (!s_enabled) {
            memset(rgb, 0, sizeof(rgb));
            show(rgb);
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (uac_mic_is_muted()) {
            /* ミュート: 暗い赤がゆっくり明滅 */
            float k = 0.35f + 0.25f * sinf(t * 2.0f * (float)M_PI / 2.4f);
            fill_all(rgb, 70.0f * k, 0, 0);
        } else if (uac_mic_get_level() > 0.03f) {
            /* 話しかけられている: ぱっと明るい暖色 */
            fill_all(rgb, 180, 110, 50);
        } else {
            /* 通常: ふんわり呼吸する桃色グロー + ゆっくり回る波 */
            float breath = 0.5f + 0.5f * sinf(t * 2.0f * (float)M_PI / 3.6f);
            for (int i = 0; i < LED_COUNT; i++) {
                float wave = 0.6f + 0.4f * sinf(t * 2.0f * (float)M_PI / 6.0f + i * (float)M_PI / 6.0f);
                float k = (0.10f + 0.20f * breath) * wave;
                rgb[i][0] = (uint8_t)(255.0f * k);
                rgb[i][1] = (uint8_t)(120.0f * k);
                rgb[i][2] = (uint8_t)(90.0f * k);
            }
        }
        show(rgb);
        vTaskDelay(pdMS_TO_TICKS(LED_TICK_MS));
    }
}

void led_set_enabled(bool enabled)
{
    s_enabled = enabled;
}

bool led_get_enabled(void)
{
    return s_enabled;
}

esp_err_t led_start(void)
{
    ESP_RETURN_ON_FALSE(py32_ready(), ESP_ERR_INVALID_STATE, TAG, "py32 not ready");

    /* pin13 = LEDドライブ: 出力 + プルアップ + プッシュプル (BSPと同じ作法) */
    ESP_RETURN_ON_ERROR(py32_set_bit(PY32_REG_GPIO_M_H, 13 - 8, true), TAG, "dir failed");
    ESP_RETURN_ON_ERROR(py32_set_bit(PY32_REG_GPIO_PU_H, 13 - 8, true), TAG, "pu failed");
    ESP_RETURN_ON_ERROR(py32_set_bit(PY32_REG_GPIO_DRV_H, 13 - 8, false), TAG, "drv failed");
    ESP_RETURN_ON_ERROR(py32_write8(PY32_REG_LED_CFG, LED_COUNT), TAG, "led cfg failed");
    vTaskDelay(pdMS_TO_TICKS(50));

    BaseType_t ok = xTaskCreate(led_task, "led", 3072, NULL, 3, NULL);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_FAIL, TAG, "led task failed");

    ESP_LOGI(TAG, "led running");
    return ESP_OK;
}
