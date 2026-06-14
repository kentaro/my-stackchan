/*
 * face: スタックチャンの顔。約30fpsで描画する。
 *  - 呼吸・視線・まばたきのなめらかなアニメーションと、たくさんのかわいい表情
 *  - 話しかけられると目を見開いて注目、大きな音にはびっくり
 *  - タップでミュートトグル、長押しでメニュー (ミュート/うごき/LED)
 */
#include <math.h>
#include <string.h>
#include "esp_check.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_touch.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "bsp/m5stack_core_s3.h"
#include "bsp/display.h"
#include "bsp/touch.h"

#include "face.h"
#include "uac_mic.h"
#include "body.h"
#include "led.h"
#include "tracker.h"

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
#define COL_MOUTH    col(0xC0, 0x5A, 0x4A)
#define COL_MUTE     col(0xE0, 0x4A, 0x3A)
#define COL_HEART    col(0xF0, 0x5A, 0x7A)
#define COL_STAR     col(0xF5, 0xC0, 0x30)
#define COL_PANEL    col(0xFF, 0xFF, 0xFF)
#define COL_PANEL_BD col(0xE0, 0xC8, 0xB0)
#define COL_BTN_ON   col(0xFF, 0xE2, 0xC8)
#define COL_BTN_OFF  col(0xE8, 0xE4, 0xDE)
#define COL_GRAY     col(0x9A, 0x92, 0x8A)
#define COL_ZZZ      col(0x8A, 0xB4, 0xD8)

typedef enum {
    EXPR_NORMAL,
    EXPR_HAPPY,     /* ^ ^ にっこり */
    EXPR_WINK,      /* ウインク */
    EXPR_SLEEPY,    /* ねむねむ半目 + Zzz */
    EXPR_SURPRISED, /* びっくり目 + o口 */
    EXPR_HEART,     /* ハート目 */
    EXPR_SPARKLE,   /* キラキラ目 */
    EXPR_PUKU,      /* >＜ */
} expr_t;

/* ダブルバッファ: 転送中のバッファに描き込まないことでティアリングを防ぐ。
 * フレーム間隔(33ms)が1回の転送(約31ms)より長いので、同じバッファに戻るのは2フレーム後=安全 */
static SemaphoreHandle_t s_trans_done;  /* DMA転送完了の通知 */

static bool on_color_trans_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *e, void *ctx)
{
    BaseType_t hp = pdFALSE;
    xSemaphoreGiveFromISR(s_trans_done, &hp);
    return hp == pdTRUE;
}

static uint16_t *s_fbs[2];
static uint16_t *s_fb;      /* いま描いている方 */
static int s_fb_idx;
static esp_lcd_panel_handle_t s_panel;
static esp_lcd_touch_handle_t s_touch;

static expr_t s_expr = EXPR_NORMAL;
static TickType_t s_expr_until;
static float s_gaze_x, s_gaze_target;
static float s_eye_open = 1.0f;
static float s_attention;
static float s_breath;
static float s_oy_extra;   /* 画面うなずき(相槌)アニメの上下オフセット */
static float s_aizuchi;    /* 1.0->0 で相槌アニメ進行 */
static float s_listen;     /* 傾聴状態 0..1 (話しかけられている間は1に張り付く) */
static volatile bool s_speaking_dbg;  /* デバッグ点用: いま発話検出中か */
static bool s_menu_open;
static TickType_t s_menu_timeout;

/* ---------------- 描画プリミティブ ---------------- */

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

static void stroke_line(int x0, int y0, int x1, int y1, int pen, uint16_t c)
{
    int steps = (int)fmaxf(fabsf((float)(x1 - x0)), fabsf((float)(y1 - y0)));
    if (steps == 0) {
        fill_circle(x0, y0, pen, c);
        return;
    }
    for (int i = 0; i <= steps; i += 2) {
        int x = x0 + (x1 - x0) * i / steps;
        int y = y0 + (y1 - y0) * i / steps;
        fill_circle(x, y, pen, c);
    }
}

static void stroke_arc(int cx, int cy, int r, int deg_from, int deg_to, int pen, uint16_t c)
{
    for (int d = deg_from; d <= deg_to; d += 2) {
        float rad = (float)d * (float)M_PI / 180.0f;
        fill_circle(cx + (int)(r * cosf(rad)), cy + (int)(r * sinf(rad)), pen, c);
    }
}

static void fill_tri(int x0, int y0, int x1, int y1, int x2, int y2, uint16_t c)
{
    int minx = fminf(fminf(x0, x1), x2), maxx = fmaxf(fmaxf(x0, x1), x2);
    int miny = fminf(fminf(y0, y1), y2), maxy = fmaxf(fmaxf(y0, y1), y2);
    if (minx < 0) { minx = 0; }
    if (miny < 0) { miny = 0; }
    if (maxx >= W) { maxx = W - 1; }
    if (maxy >= H) { maxy = H - 1; }
    int d = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2);
    if (d == 0) {
        return;
    }
    for (int y = miny; y <= maxy; y++) {
        for (int x = minx; x <= maxx; x++) {
            float a = (float)((y1 - y2) * (x - x2) + (x2 - x1) * (y - y2)) / d;
            float b = (float)((y2 - y0) * (x - x2) + (x0 - x2) * (y - y2)) / d;
            float g = 1.0f - a - b;
            if (a >= 0 && b >= 0 && g >= 0) {
                s_fb[y * W + x] = c;
            }
        }
    }
}

static void fill_heart(int cx, int cy, int r, uint16_t c)
{
    fill_circle(cx - r * 6 / 10, cy - r * 3 / 10, r * 6 / 10, c);
    fill_circle(cx + r * 6 / 10, cy - r * 3 / 10, r * 6 / 10, c);
    fill_tri(cx - r * 11 / 10, cy, cx + r * 11 / 10, cy, cx, cy + r * 12 / 10, c);
}

static void fill_star4(int cx, int cy, int r, uint16_t c)
{
    /* 4方向のとんがり + 中心: キラキラ */
    fill_tri(cx, cy - r, cx - r / 3, cy, cx + r / 3, cy, c);
    fill_tri(cx, cy + r, cx - r / 3, cy, cx + r / 3, cy, c);
    fill_tri(cx - r, cy, cx, cy - r / 3, cx, cy + r / 3, c);
    fill_tri(cx + r, cy, cx, cy - r / 3, cx, cy + r / 3, c);
    fill_circle(cx, cy, r / 4, c);
}

/* ---------------- 顔のパーツ ---------------- */

static void draw_open_eye(int cx, int cy, float open, float widen, int gaze)
{
    int ry = (int)(28.0f * open * widen);
    if (ry <= 4) {
        fill_ellipse(cx, cy, 28, 4, COL_EYE);
        return;
    }
    int rx = (int)(28.0f * widen);
    fill_ellipse(cx + gaze, cy, rx, ry, COL_EYE);
    if (open > 0.6f) {
        fill_circle(cx + gaze + gaze / 3 - 8, cy - ry / 3, 8, COL_WHITE);
    }
}

static void draw_face(void)
{
    bool muted = uac_mic_is_muted();
    int oy = (int)(s_breath + s_oy_extra);
    int gaze = (int)(s_gaze_x * 14.0f);
    expr_t ex = muted ? EXPR_NORMAL : s_expr;

    fill_rect(0, 0, W, H, COL_BG);

    /* ほっぺ (ハート目・にっこり・傾聴中は大きめ) */
    int blush_r = (ex == EXPR_HEART || ex == EXPR_HAPPY) ? 20 : (s_listen > 0.4f ? 18 : 16);
    fill_circle(62, 158 + oy, blush_r, COL_BLUSH);
    fill_circle(258, 158 + oy, blush_r, COL_BLUSH);

    float open = muted ? 0.0f : s_eye_open;
    float widen = 1.0f + fmaxf(fminf(s_attention, 1.0f), s_listen) * 0.5f;  /* 聞いてるときは大きく見開く */

    /* 目 */
    if (muted) {
        fill_ellipse(110, 105 + oy, 28, 4, COL_EYE);
        fill_ellipse(210, 105 + oy, 28, 4, COL_EYE);
    } else {
        switch (ex) {
        case EXPR_HAPPY:
            stroke_arc(110 + gaze, 115 + oy, 24, 205, 335, 4, COL_EYE);
            stroke_arc(210 + gaze, 115 + oy, 24, 205, 335, 4, COL_EYE);
            break;
        case EXPR_WINK:
            draw_open_eye(110, 105 + oy, open, widen, gaze);
            stroke_arc(210 + gaze, 112 + oy, 22, 205, 335, 4, COL_EYE);
            break;
        case EXPR_SLEEPY:
            fill_ellipse(110, 112 + oy, 28, (int)(28 * 0.4f), COL_EYE);
            fill_ellipse(210, 112 + oy, 28, (int)(28 * 0.4f), COL_EYE);
            fill_rect(82, 96 + oy, 56, 18, COL_BG);   /* 上まぶた */
            fill_rect(182, 96 + oy, 56, 18, COL_BG);
            /* Zzz */
            stroke_line(258, 52 + oy, 282, 52 + oy, 2, COL_ZZZ);
            stroke_line(282, 52 + oy, 258, 72 + oy, 2, COL_ZZZ);
            stroke_line(258, 72 + oy, 282, 72 + oy, 2, COL_ZZZ);
            stroke_line(288, 30 + oy, 304, 30 + oy, 2, COL_ZZZ);
            stroke_line(304, 30 + oy, 288, 44 + oy, 2, COL_ZZZ);
            stroke_line(288, 44 + oy, 304, 44 + oy, 2, COL_ZZZ);
            break;
        case EXPR_SURPRISED:
            fill_circle(110 + gaze, 105 + oy, 30, COL_EYE);
            fill_circle(210 + gaze, 105 + oy, 30, COL_EYE);
            fill_circle(110 + gaze, 105 + oy, 22, COL_WHITE);
            fill_circle(210 + gaze, 105 + oy, 22, COL_WHITE);
            fill_circle(110 + gaze, 105 + oy, 10, COL_EYE);
            fill_circle(210 + gaze, 105 + oy, 10, COL_EYE);
            break;
        case EXPR_HEART:
            fill_heart(110, 105 + oy, 24, COL_HEART);
            fill_heart(210, 105 + oy, 24, COL_HEART);
            break;
        case EXPR_SPARKLE:
            fill_star4(110, 105 + oy, 30, COL_STAR);
            fill_star4(210, 105 + oy, 30, COL_STAR);
            fill_circle(110, 105 + oy, 6, COL_WHITE);
            fill_circle(210, 105 + oy, 6, COL_WHITE);
            break;
        case EXPR_PUKU:
            stroke_line(88, 92 + oy, 130, 105 + oy, 4, COL_EYE);
            stroke_line(88, 118 + oy, 130, 105 + oy, 4, COL_EYE);
            stroke_line(232, 92 + oy, 190, 105 + oy, 4, COL_EYE);
            stroke_line(232, 118 + oy, 190, 105 + oy, 4, COL_EYE);
            break;
        default:
            draw_open_eye(110, 105 + oy, open, widen, gaze);
            draw_open_eye(210, 105 + oy, open, widen, gaze);
            if (s_listen > 0.25f && open > 0.5f) {
                /* 傾聴モード: まゆ毛がくいっと上がる + 目がうるうる(ハイライト追加) */
                int lift = (int)(12.0f * s_listen);
                stroke_arc(110 + gaze, 82 + oy - lift, 30, 222, 318, 5, COL_EYE);
                stroke_arc(210 + gaze, 82 + oy - lift, 30, 222, 318, 5, COL_EYE);
                /* うるうる: 大きいハイライト + サブの小ハイライトでキラッと */
                fill_circle(120 + gaze, 114 + oy, 8, COL_WHITE);
                fill_circle(220 + gaze, 114 + oy, 8, COL_WHITE);
                fill_circle(102 + gaze, 98 + oy, 4, COL_WHITE);
                fill_circle(202 + gaze, 98 + oy, 4, COL_WHITE);
            }
            break;
        }
    }

    /* 口 */
    if (muted) {
        fill_rect(140, 162 + oy, 40, 6, COL_MOUTH);
    } else {
        switch (ex) {
        case EXPR_HAPPY:
        case EXPR_HEART:
            stroke_arc(160, 132 + oy, 40, 30, 150, 5, COL_MOUTH);
            break;
        case EXPR_SURPRISED:
            fill_ellipse(160, 158 + oy, 14, 18, COL_MOUTH);
            fill_ellipse(160, 158 + oy, 8, 11, col(0x8A, 0x35, 0x2C));
            break;
        case EXPR_PUKU:
            stroke_arc(160, 168 + oy, 14, 200, 340, 4, COL_MOUTH);  /* むぅ */
            break;
        case EXPR_SLEEPY:
            fill_ellipse(160, 160 + oy, 10, 7, COL_MOUTH);  /* ぽけー */
            break;
        case EXPR_WINK:
            stroke_arc(160, 136 + oy, 36, 32, 148, 5, COL_MOUTH);
            break;
        default:
            if (s_listen > 0.4f) {
                /* 聞き入ってる「ほー」の口 */
                fill_ellipse(160, 156 + oy, 9, 7 + (int)(5.0f * s_listen), COL_MOUTH);
            } else {
                stroke_arc(160, 140 + oy, 32, 35, 145, 4, COL_MOUTH);
            }
            break;
        }
    }

    /* ミュートバッジ */
    if (muted) {
        fill_circle(288, 30, 20, COL_MUTE);
        for (int i = -14; i <= 14; i++) {
            fill_circle(288 + i, 30 - i, 3, COL_WHITE);
        }
    }
}

/* ---------------- メニュー ---------------- */

typedef struct {
    int x, y, w, h;
} btn_t;

static const btn_t BTN_MIC    = { 45, 45, 110, 70 };
static const btn_t BTN_MOTION = { 165, 45, 110, 70 };
static const btn_t BTN_LED    = { 45, 135, 110, 70 };
static const btn_t BTN_CLOSE  = { 165, 135, 110, 70 };

static bool in_btn(const btn_t *b, int x, int y)
{
    return x >= b->x && x < b->x + b->w && y >= b->y && y < b->y + b->h;
}

static void draw_btn(const btn_t *b, bool on)
{
    fill_rect(b->x, b->y, b->w, b->h, on ? COL_BTN_ON : COL_BTN_OFF);
    fill_rect(b->x, b->y, b->w, 2, COL_PANEL_BD);
    fill_rect(b->x, b->y + b->h - 2, b->w, 2, COL_PANEL_BD);
    fill_rect(b->x, b->y, 2, b->h, COL_PANEL_BD);
    fill_rect(b->x + b->w - 2, b->y, 2, b->h, COL_PANEL_BD);
}

static void draw_menu(void)
{
    /* パネル */
    fill_rect(30, 30, 260, 180, COL_PANEL);
    fill_rect(30, 30, 260, 3, COL_PANEL_BD);
    fill_rect(30, 207, 260, 3, COL_PANEL_BD);
    fill_rect(30, 30, 3, 180, COL_PANEL_BD);
    fill_rect(287, 30, 3, 180, COL_PANEL_BD);

    bool muted = uac_mic_is_muted();
    bool motion = body_get_motion_enabled();
    bool led = led_get_enabled();

    /* マイクボタン (マイク型アイコン、ミュート中は赤スラッシュ) */
    draw_btn(&BTN_MIC, !muted);
    int mx = BTN_MIC.x + BTN_MIC.w / 2, my = BTN_MIC.y + 28;
    fill_ellipse(mx, my, 9, 14, muted ? COL_GRAY : COL_EYE);
    stroke_arc(mx, my + 6, 15, 20, 160, 2, muted ? COL_GRAY : COL_EYE);
    fill_rect(mx - 2, my + 20, 4, 8, muted ? COL_GRAY : COL_EYE);
    if (muted) {
        stroke_line(mx - 18, my + 22, mx + 18, my - 18, 3, COL_MUTE);
    }

    /* うごきボタン (左右矢印アイコン) */
    draw_btn(&BTN_MOTION, motion);
    int ax = BTN_MOTION.x + BTN_MOTION.w / 2, ay = BTN_MOTION.y + BTN_MOTION.h / 2;
    uint16_t ac = motion ? COL_EYE : COL_GRAY;
    stroke_line(ax - 24, ay, ax + 24, ay, 3, ac);
    fill_tri(ax - 34, ay, ax - 20, ay - 10, ax - 20, ay + 10, ac);
    fill_tri(ax + 34, ay, ax + 20, ay - 10, ax + 20, ay + 10, ac);

    /* LEDボタン (電球アイコン) */
    draw_btn(&BTN_LED, led);
    int lx = BTN_LED.x + BTN_LED.w / 2, ly = BTN_LED.y + 30;
    fill_circle(lx, ly, 14, led ? COL_STAR : COL_GRAY);
    fill_rect(lx - 6, ly + 12, 12, 9, led ? COL_EYE : COL_GRAY);
    if (led) {
        stroke_line(lx - 22, ly - 14, lx - 28, ly - 20, 2, COL_STAR);
        stroke_line(lx + 22, ly - 14, lx + 28, ly - 20, 2, COL_STAR);
        stroke_line(lx, ly - 20, lx, ly - 28, 2, COL_STAR);
    }

    /* とじるボタン (×アイコン) */
    draw_btn(&BTN_CLOSE, false);
    int cx = BTN_CLOSE.x + BTN_CLOSE.w / 2, cy = BTN_CLOSE.y + BTN_CLOSE.h / 2;
    stroke_line(cx - 14, cy - 14, cx + 14, cy + 14, 3, COL_EYE);
    stroke_line(cx - 14, cy + 14, cx + 14, cy - 14, 3, COL_EYE);
}

static void menu_tap(int x, int y)
{
    if (in_btn(&BTN_MIC, x, y)) {
        uac_mic_set_mute(!uac_mic_is_muted());
    } else if (in_btn(&BTN_MOTION, x, y)) {
        body_set_motion_enabled(!body_get_motion_enabled());
    } else if (in_btn(&BTN_LED, x, y)) {
        led_set_enabled(!led_get_enabled());
    } else if (in_btn(&BTN_CLOSE, x, y)) {
        s_menu_open = false;
        return;
    }
    s_menu_timeout = xTaskGetTickCount() + pdMS_TO_TICKS(8000);
}

/* ---------------- メインループ ---------------- */

static void set_expr(expr_t e, int ms)
{
    s_expr = e;
    s_expr_until = xTaskGetTickCount() + pdMS_TO_TICKS(ms);
}

static void on_mute_changed(bool muted)
{
    (void)muted;
}

/* タッチは描画(33ms)とは別に10msで速くポーリングし、軽いタップを取りこぼさない。
 * タップ=即ミュート / 700ms長押し=メニュー / メニュー上のタップ=ボタン操作。 */
static void touch_task(void *arg)
{
    TickType_t press_start = 0;
    bool held = false;
    bool press_consumed = false;
    bool mute_pending = false;
    int release_frames = 0;
    uint16_t last_x = 0, last_y = 0;

    while (true) {
        TickType_t now = xTaskGetTickCount();

        esp_lcd_touch_read_data(s_touch);
        uint16_t x, y;
        uint8_t cnt = 0;
        bool touched = esp_lcd_touch_get_coordinates(s_touch, &x, &y, NULL, &cnt, 1) && cnt > 0;
        if (touched) {
            last_x = x;
            last_y = y;
            release_frames = 0;
        } else {
            release_frames++;
        }

        if (touched && !held) {
            /* 押下開始: メニュー外なら即ミュート。700ms以上続いたら長押し=メニューで取り消す */
            held = true;
            press_start = now;
            press_consumed = false;
            mute_pending = false;
            if (!s_menu_open) {
                uac_mic_set_mute(!uac_mic_is_muted());
                mute_pending = true;
            }
        } else if (held && release_frames >= 5) {  /* 約50ms指なしで離したと確定 */
            if (!press_consumed && s_menu_open && !mute_pending) {
                menu_tap(last_x, last_y);
            }
            held = false;
            mute_pending = false;
        }

        if (held && !press_consumed && !s_menu_open &&
            now - press_start >= pdMS_TO_TICKS(700)) {
            if (mute_pending) {
                uac_mic_set_mute(!uac_mic_is_muted());
                mute_pending = false;
            }
            s_menu_open = true;
            s_menu_timeout = now + pdMS_TO_TICKS(8000);
            press_consumed = true;
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static void face_task(void *arg)
{
    TickType_t next_idle = xTaskGetTickCount() + pdMS_TO_TICKS(2500);
    TickType_t blink_until = 0;
    TickType_t speech_start = 0;
    TickType_t last_nod = 0;
    bool was_speaking = false;
    float speak_hold = 0;
    float t = 0;
    float level_smooth = 0;
    float prev_attention = 0;

    while (true) {
        TickType_t now = xTaskGetTickCount();

        if (s_menu_open && now >= s_menu_timeout) {
            s_menu_open = false;
        }

        /* ---- アニメーション更新 ---- */
        t += FRAME_MS / 1000.0f;
        /* 顔全体の縦揺れ(呼吸)は描画ティアリングの原因になるので無し。
         * 命の表現はまばたき・表情・視線・サーボに任せる。 */
        s_breath = 0.0f;

        float raw = uac_mic_get_level();
        level_smooth = level_smooth * 0.75f + raw * 0.25f;
        float target_attention = fminf((level_smooth - 0.015f) * 14.0f, 1.0f);
        if (target_attention < 0) {
            target_attention = 0;
        }
        s_attention += (target_attention - s_attention) * 0.45f;

        /* 急に大きな音 -> びっくり */
        if (s_attention - prev_attention > 0.45f && s_expr == EXPR_NORMAL) {
            set_expr(EXPR_SURPRISED, 1000);
        }
        prev_attention = s_attention;

        /* 声を検出している間 speak_hold を立てる。サーボ動作中(=トルクONで電気ノイズが乗る)は
         * 判定しない。静止時はトルクが抜けて静かなので、その隙の発話はちゃんと拾える。 */
        if (target_attention > 0.18f && !body_servo_active()) {
            speak_hold = 0.6f;
        } else if (speak_hold > 0) {
            speak_hold -= FRAME_MS / 1000.0f;
        }
        bool speaking = speak_hold > 0;
        s_speaking_dbg = speaking;
        /* 話しかけられたら素早く傾聴顔に入り、ゆっくり解ける */
        s_listen += ((speaking ? 1.0f : 0.0f) - s_listen) * (speaking ? 0.5f : 0.1f);
        /* 聞いている間は視線を中央にロック=しっかり目を合わせる */
        if (s_listen > 0.3f) {
            s_gaze_target = 0;
        }
        if (speaking && !was_speaking) {
            speech_start = now;  /* 話し始め */
        }
        was_speaking = speaking;
        /* 頷きはサーボ(物理的な上下)が担当する。画面で顔全体を上下させると
         * 描画が分割されてズレる(ティアリング)ので、画面側の上下は無し。 */
        {
            (void)speech_start;
            (void)last_nod;
            s_oy_extra = 0;
        }

        s_gaze_x += (s_gaze_target - s_gaze_x) * 0.12f;
        if (now < blink_until) {
            s_eye_open += (0.0f - s_eye_open) * 0.55f;
        } else {
            s_eye_open += (1.0f - s_eye_open) * 0.35f;
        }

        /* 表情の期限切れ -> 通常へ */
        if (s_expr != EXPR_NORMAL && now >= s_expr_until) {
            s_expr = EXPR_NORMAL;
        }

        /* ---- アイドル行動の抽選（聞いている間はしない=目を合わせ続ける） ---- */
        if (!uac_mic_is_muted() && !s_menu_open && s_listen < 0.3f && s_expr == EXPR_NORMAL && now >= next_idle) {
            uint32_t roll = esp_random() % 100;
            if (roll < 35) {
                blink_until = now + pdMS_TO_TICKS(120);
            } else if (roll < 55) {
                s_gaze_target = ((esp_random() % 2) ? 1.0f : -1.0f) * (0.6f + (esp_random() % 40) / 100.0f);
            } else if (roll < 67) {
                s_gaze_target = 0;
            } else if (roll < 77) {
                set_expr(EXPR_HAPPY, 1400);
            } else if (roll < 84) {
                set_expr(EXPR_WINK, 1200);
            } else if (roll < 90) {
                set_expr(EXPR_SPARKLE, 1600);
            } else if (roll < 94) {
                set_expr(EXPR_HEART, 1800);
            } else if (roll < 97) {
                set_expr(EXPR_PUKU, 1000);
            } else {
                set_expr(EXPR_SLEEPY, 2600);
            }
            next_idle = now + pdMS_TO_TICKS(1500 + esp_random() % 3000);
        }
        /* 喋りかけられたらこっちを見る */
        if (target_attention > 0.25f) {
            s_gaze_target = 0;
        }

        /* ---- 描画 ---- */
        draw_face();

        /* ---- デバッグHUD（左上） ----
         * 点1: 追従状態 (灰=停止 青=顔なし 緑=顔発見)
         * 点2: 発話検出 (赤=声検出中)
         * バー: マイクレベル (音が流れていれば伸びる) */
        int ts = tracker_get_state();
        uint16_t dot = (ts == 0) ? COL_GRAY : (ts == 1) ? col(0x4A, 0x90, 0xD8) : col(0x3A, 0xC0, 0x5A);
        fill_circle(12, 12, 6, dot);
        fill_circle(28, 12, 5, s_speaking_dbg ? COL_MUTE : COL_BTN_OFF);
        int lvl = (int)(fminf(uac_mic_get_level() * 6.0f, 1.0f) * 80.0f);
        fill_rect(44, 8, 82, 8, COL_BTN_OFF);
        fill_rect(44, 8, lvl, 8, col(0x3A, 0xC0, 0x5A));
        if (ts == 2) {
            int mark = 12 + (int)(tracker_get_dx() * 20.0f);
            fill_rect(12 - 20, 22, 40, 2, COL_GRAY);
            fill_rect(mark - 2, 20, 4, 6, COL_EYE);
        }

        if (s_menu_open) {
            draw_menu();
        }
        /* 転送→完了待ち→バッファ切替。転送中のバッファに描き込まないのでズレ(ティアリング)が出ない。
         * 完了通知は100msタイムアウト付きなので、万一来なくてもフリーズしない。 */
        esp_lcd_panel_draw_bitmap(s_panel, 0, 0, W, H, s_fb);
        xSemaphoreTake(s_trans_done, pdMS_TO_TICKS(100));
        s_fb_idx ^= 1;
        s_fb = s_fbs[s_fb_idx];

        vTaskDelay(pdMS_TO_TICKS(FRAME_MS));
    }
}

esp_err_t face_start(void)
{
    for (int i = 0; i < 2; i++) {
        s_fbs[i] = heap_caps_malloc(W * H * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
        ESP_RETURN_ON_FALSE(s_fbs[i], ESP_ERR_NO_MEM, TAG, "framebuffer alloc failed");
    }
    s_fb = s_fbs[0];

    const bsp_display_config_t disp_cfg = {
        .max_transfer_sz = W * H * sizeof(uint16_t),
    };
    esp_lcd_panel_io_handle_t io;
    ESP_RETURN_ON_ERROR(bsp_display_new(&disp_cfg, &s_panel, &io), TAG, "display init failed");
    s_trans_done = xSemaphoreCreateBinary();
    ESP_RETURN_ON_FALSE(s_trans_done, ESP_ERR_NO_MEM, TAG, "sem failed");
    const esp_lcd_panel_io_callbacks_t cbs = { .on_color_trans_done = on_color_trans_done };
    esp_lcd_panel_io_register_event_callbacks(io, &cbs, NULL);
    ESP_RETURN_ON_ERROR(esp_lcd_panel_disp_on_off(s_panel, true), TAG, "display on failed");
    ESP_RETURN_ON_ERROR(bsp_display_brightness_init(), TAG, "brightness init failed");
    ESP_RETURN_ON_ERROR(bsp_display_backlight_on(), TAG, "backlight on failed");

    const bsp_touch_config_t touch_cfg = {0};
    ESP_RETURN_ON_ERROR(bsp_touch_new(&touch_cfg, &s_touch), TAG, "touch init failed");

    uac_mic_set_on_mute_changed(on_mute_changed);

    BaseType_t ok = xTaskCreate(face_task, "face", 8192, NULL, 5, NULL);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_FAIL, TAG, "face task failed");

    ok = xTaskCreate(touch_task, "touch", 4096, NULL, 6, NULL);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_FAIL, TAG, "touch task failed");

    ESP_LOGI(TAG, "face running");
    return ESP_OK;
}
