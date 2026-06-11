#include <math.h>
#include <string.h>
#include "esp_check.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_touch.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "bsp/m5stack_core_s3.h"
#include "bsp/display.h"
#include "bsp/touch.h"

#include "face.h"
#include "uac_mic.h"

static const char *TAG = "face";

#define W BSP_LCD_H_RES
#define H BSP_LCD_V_RES
#define FRAME_MS 33  /* 約30fps */

/* ILI9342C はバイトスワップした RGB565 を受け取る */
static inline uint16_t col(uint8_t r, uint8_t g, uint8_t b)
{
    uint16_t c = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
    return (c >> 8) | (c << 8);
}

#define COL_BG       col(0xFF, 0xF6, 0xE9)  /* クリーム */
#define COL_EYE      col(0x3A, 0x2E, 0x2A)  /* こげ茶 */
#define COL_WHITE    col(0xFF, 0xFF, 0xFF)
#define COL_BLUSH    col(0xF7, 0xB9, 0xC4)  /* ほっぺピンク */
#define COL_MOUTH    col(0xC0, 0x5A, 0x4A)  /* 口 */
#define COL_MOUTH_IN col(0x8A, 0x35, 0x2C)  /* 開いた口の中 */
#define COL_MUTE     col(0xE0, 0x4A, 0x3A)  /* ミュートバッジ赤 */

static uint16_t *s_fb;
static esp_lcd_panel_handle_t s_panel;
static esp_lcd_touch_handle_t s_touch;

/* アニメーション状態（face_task 内でのみ更新） */
static float s_gaze_x;        /* 現在の視線 (-1.0..1.0) */
static float s_gaze_target;
static float s_eye_open = 1.0f;  /* 1.0=ぱっちり 0.0=閉じ */
static float s_attention;        /* 0.0=普通 1.0=注目（音反応で見開く） */
static float s_happy;            /* 0.0=普通 1.0=にこにこ */
static float s_breath;           /* 呼吸の上下オフセット px */

static void fill_rect(int x0, int y0, int w, int h, uint16_t c)
{
    if (x0 < 0) { w += x0; x0 = 0; }
    if (y0 < 0) { h += y0; y0 = 0; }
    if (x0 + w > W) { w = W - x0; }
    if (y0 + h > H) { h = H - y0; }
    for (int y = y0; y < y0 + h; y++) {
        uint16_t *row = s_fb + y * W + x0;
        for (int x = 0; x < w; x++) {
            row[x] = c;
        }
    }
}

static void fill_ellipse(int cx, int cy, int rx, int ry, uint16_t c)
{
    if (rx <= 0 || ry <= 0) {
        return;
    }
    for (int dy = -ry; dy <= ry; dy++) {
        int y = cy + dy;
        if (y < 0 || y >= H) {
            continue;
        }
        float fy = (float)dy / ry;
        int half = (int)(rx * sqrtf(1.0f - fy * fy));
        int x0 = cx - half;
        int w = half * 2 + 1;
        if (x0 < 0) { w += x0; x0 = 0; }
        if (x0 + w > W) { w = W - x0; }
        uint16_t *row = s_fb + y * W + x0;
        for (int x = 0; x < w; x++) {
            row[x] = c;
        }
    }
}

static void fill_circle(int cx, int cy, int r, uint16_t c)
{
    fill_ellipse(cx, cy, r, r, c);
}

/* 円弧をペン（小円）の連続で描く。deg は時計回り、0=右 */
static void stroke_arc(int cx, int cy, int r, int deg_from, int deg_to, int pen, uint16_t c)
{
    for (int d = deg_from; d <= deg_to; d += 2) {
        float rad = (float)d * 3.14159265f / 180.0f;
        int x = cx + (int)(r * cosf(rad));
        int y = cy + (int)(r * sinf(rad));
        fill_circle(x, y, pen, c);
    }
}

static void draw_face(void)
{
    bool muted = uac_mic_is_muted();
    int oy = (int)s_breath;
    int gaze = (int)(s_gaze_x * 14.0f);

    fill_rect(0, 0, W, H, COL_BG);

    /* ほっぺ */
    fill_circle(62, 158 + oy, 16, COL_BLUSH);
    fill_circle(258, 158 + oy, 16, COL_BLUSH);

    /* 目: 話しかけられると見開いて注目 */
    float open = muted ? 0.0f : s_eye_open;
    float widen = 1.0f + fminf(s_attention, 1.0f) * 0.18f;
    int ry = (int)(28.0f * open * widen);
    if (s_happy > 0.5f && !muted) {
        /* にこにこ目 (^ ^) */
        stroke_arc(110 + gaze, 115 + oy, 24, 205, 335, 4, COL_EYE);
        stroke_arc(210 + gaze, 115 + oy, 24, 205, 335, 4, COL_EYE);
    } else if (ry <= 4) {
        fill_ellipse(110, 105 + oy, 28, 4, COL_EYE);
        fill_ellipse(210, 105 + oy, 28, 4, COL_EYE);
    } else {
        int rx = (int)(28.0f * widen);
        fill_ellipse(110 + gaze, 105 + oy, rx, ry, COL_EYE);
        fill_ellipse(210 + gaze, 105 + oy, rx, ry, COL_EYE);
        if (open > 0.6f) {
            fill_circle(102 + gaze + gaze / 3, 105 + oy - ry / 3, 8, COL_WHITE);
            fill_circle(202 + gaze + gaze / 3, 105 + oy - ry / 3, 8, COL_WHITE);
        }
    }

    /* 口 */
    if (muted) {
        fill_rect(140, 162 + oy, 40, 6, COL_MOUTH);  /* むっ */
    } else if (s_happy > 0.5f) {
        stroke_arc(160, 132 + oy, 40, 30, 150, 5, COL_MOUTH);  /* 大きくにっこり */
    } else {
        stroke_arc(160, 140 + oy, 32, 35, 145, 4, COL_MOUTH);  /* にっこり */
    }

    /* ミュートバッジ（赤丸＋斜線） */
    if (muted) {
        fill_circle(288, 30, 20, COL_MUTE);
        for (int i = -14; i <= 14; i++) {
            fill_circle(288 + i, 30 - i, 3, COL_WHITE);
        }
    }

    esp_lcd_panel_draw_bitmap(s_panel, 0, 0, W, H, s_fb);
}

static void on_mute_changed(bool muted)
{
    (void)muted;
}

static void face_task(void *arg)
{
    TickType_t next_idle = xTaskGetTickCount() + pdMS_TO_TICKS(2500);
    TickType_t blink_until = 0;
    bool was_pressed = false;
    float t = 0;
    float level_smooth = 0;

    while (true) {
        TickType_t now = xTaskGetTickCount();

        /* タッチでミュートをトグル（押した瞬間のみ） */
        esp_lcd_touch_read_data(s_touch);
        uint16_t x, y;
        uint8_t cnt = 0;
        bool pressed = esp_lcd_touch_get_coordinates(s_touch, &x, &y, NULL, &cnt, 1) && cnt > 0;
        if (pressed && !was_pressed) {
            uac_mic_set_mute(!uac_mic_is_muted());
            ESP_LOGI(TAG, "touch -> mute %d", uac_mic_is_muted());
        }
        was_pressed = pressed;

        /* 呼吸: ゆっくり上下 */
        t += FRAME_MS / 1000.0f;
        s_breath = sinf(t * 2.0f * 3.14159265f / 3.6f) * 3.0f;

        /* 音反応: 入力レベル -> 注目（目の見開き） */
        float raw = uac_mic_get_level();
        level_smooth = level_smooth * 0.75f + raw * 0.25f;
        float target_attention = fminf((level_smooth - 0.015f) * 14.0f, 1.0f);
        if (target_attention < 0) {
            target_attention = 0;
        }
        s_attention += (target_attention - s_attention) * 0.45f;

        /* 視線: ターゲットへイージング */
        s_gaze_x += (s_gaze_target - s_gaze_x) * 0.12f;

        /* まばたき: 閉じて開く */
        if (now < blink_until) {
            s_eye_open += (0.0f - s_eye_open) * 0.55f;
        } else {
            s_eye_open += (1.0f - s_eye_open) * 0.35f;
        }

        /* アイドル行動の抽選 */
        if (!uac_mic_is_muted() && now >= next_idle) {
            uint32_t roll = esp_random() % 100;
            if (roll < 45) {
                blink_until = now + pdMS_TO_TICKS(120);
            } else if (roll < 75) {
                s_gaze_target = ((esp_random() % 2) ? 1.0f : -1.0f) * (0.6f + (esp_random() % 40) / 100.0f);
            } else if (roll < 90) {
                s_gaze_target = 0;
            } else {
                s_happy = 1.0f;
            }
            next_idle = now + pdMS_TO_TICKS(1500 + esp_random() % 3000);
        }
        if (s_happy > 0) {
            s_happy -= FRAME_MS / 1400.0f;  /* にこにこは1.4秒で戻る */
            if (s_happy < 0) {
                s_happy = 0;
            }
        }
        /* 喋りかけられたらこっちを見る */
        if (target_attention > 0.25f) {
            s_gaze_target = 0;
        }

        draw_face();
        vTaskDelay(pdMS_TO_TICKS(FRAME_MS));
    }
}

esp_err_t face_start(void)
{
    s_fb = heap_caps_malloc(W * H * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    ESP_RETURN_ON_FALSE(s_fb, ESP_ERR_NO_MEM, TAG, "framebuffer alloc failed");

    const bsp_display_config_t disp_cfg = {
        .max_transfer_sz = W * H * sizeof(uint16_t),
    };
    esp_lcd_panel_io_handle_t io;
    ESP_RETURN_ON_ERROR(bsp_display_new(&disp_cfg, &s_panel, &io), TAG, "display init failed");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_disp_on_off(s_panel, true), TAG, "display on failed");
    ESP_RETURN_ON_ERROR(bsp_display_brightness_init(), TAG, "brightness init failed");
    ESP_RETURN_ON_ERROR(bsp_display_backlight_on(), TAG, "backlight on failed");

    const bsp_touch_config_t touch_cfg = {0};
    ESP_RETURN_ON_ERROR(bsp_touch_new(&touch_cfg, &s_touch), TAG, "touch init failed");

    uac_mic_set_on_mute_changed(on_mute_changed);

    BaseType_t ok = xTaskCreate(face_task, "face", 8192, NULL, 5, NULL);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_FAIL, TAG, "face task failed");

    ESP_LOGI(TAG, "face running");
    return ESP_OK;
}
