#include <math.h>
#include "esp_check.h"
#include "esp_log.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "drivers/scservo/SCSCL.h"
#include "body.h"
#include "py32.h"
#include "uac_mic.h"

static const char *TAG = "body";

/* サーボ (StackChan-BSP の工場設定値) */
#define SERVO_UART       UART_NUM_1
#define SERVO_BAUD       1000000
#define SERVO_TX_PIN     6
#define SERVO_RX_PIN     7
#define YAW_ID           1
#define YAW_ZERO         460   /* raw, 正面。1step=0.3125° */
#define PITCH_ID         2
#define PITCH_MIN        640   /* 安全範囲 (端でのストール破損防止) */
#define PITCH_MAX        760
#define PITCH_MID        ((PITCH_MIN + PITCH_MAX) / 2)

#define TICK_MS          50    /* 20Hz 制御ループ */

static SCSCL s_scs;
static volatile bool s_motion_enabled = true;

/* イージング制御の現在値/目標値 (raw) */
static float s_yaw_cur = YAW_ZERO, s_yaw_tgt = YAW_ZERO;
static float s_pitch_cur = PITCH_MID, s_pitch_tgt = PITCH_MID;
static float s_alpha = 0.15f;  /* 1tickあたりの追従率 */

/* 自分のサーボ動作音を「話しかけられた」と誤認しないためのマイク判定ブロック */
static TickType_t s_listen_block;

/* 顔追従ヒント (tracker から)。符号は実機で調整 */
#define TRACK_YAW_SIGN    (-1.0f)  /* 顔が画像の右(+dx) -> 首は左へ回す想定 */
#define TRACK_PITCH_SIGN  (-1.0f)  /* 顔が画像の下(+dy) -> 頭を下げる想定 */
#define TRACK_YAW_GAIN    14.0f    /* deg per dx=1.0 */
#define TRACK_PITCH_GAIN  40.0f    /* raw per dy=1.0 */
#define TRACK_DEADZONE    0.12f
static volatile float s_hint_dx, s_hint_dy;
static volatile TickType_t s_hint_tick;

extern "C" void body_face_hint(float dx, float dy)
{
    s_hint_dx = dx;
    s_hint_dy = dy;
    s_hint_tick = xTaskGetTickCount();
}

static inline float yaw_deg_to_raw(float deg)
{
    float raw = YAW_ZERO + deg * 10.0f * 16.0f / 50.0f;  /* 1step=0.3125° */
    if (raw < 60) { raw = 60; }
    if (raw > 860) { raw = 860; }
    return raw;
}

/* キーフレーム: 目標と所要時間。duration から追従率を決める */
struct Key {
    float yaw_deg;
    int pitch_raw;
    int duration_ms;
    int hold_ms;
};

static void engine_tick(void)
{
    float dy = s_yaw_tgt - s_yaw_cur;
    float dp = s_pitch_tgt - s_pitch_cur;
    if (fabsf(dy) < 0.5f && fabsf(dp) < 0.5f) {
        return;
    }
    s_yaw_cur += dy * s_alpha;
    s_pitch_cur += dp * s_alpha;

    float pc = s_pitch_cur;
    if (pc < PITCH_MIN) { pc = PITCH_MIN; }
    if (pc > PITCH_MAX) { pc = PITCH_MAX; }

    s_scs.WritePos(YAW_ID, (u16)lrintf(s_yaw_cur), 0, 0);
    s_scs.WritePos(PITCH_ID, (u16)lrintf(pc), 0, 0);

    TickType_t until = xTaskGetTickCount() + pdMS_TO_TICKS(600);
    if (until > s_listen_block) {
        s_listen_block = until;
    }
}

static bool settled(void)
{
    return fabsf(s_yaw_tgt - s_yaw_cur) < 3.0f && fabsf(s_pitch_tgt - s_pitch_cur) < 3.0f;
}

/* キーフレーム列をなめらかに再生する */
static void play(const Key *keys, int n)
{
    for (int i = 0; i < n; i++) {
        s_yaw_tgt = yaw_deg_to_raw(keys[i].yaw_deg);
        s_pitch_tgt = (float)keys[i].pitch_raw;
        /* duration_ms で目標の約95%に届く追従率 */
        float ticks = (float)keys[i].duration_ms / TICK_MS;
        s_alpha = 1.0f - powf(0.05f, 1.0f / fmaxf(ticks, 1.0f));

        TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(keys[i].duration_ms + 400);
        while (!settled() && xTaskGetTickCount() < deadline) {
            engine_tick();
            vTaskDelay(pdMS_TO_TICKS(TICK_MS));
        }
        if (keys[i].hold_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(keys[i].hold_ms));
        }
    }
}

/* ---- かわいいモーションのレパートリー ---- */

static void motion_look(float yaw_deg)
{
    const Key k[] = {{ yaw_deg, PITCH_MID + (int)(esp_random() % 60) - 30, 1100,
                       500 + (int)(esp_random() % 900) }};
    play(k, 1);
}

static void motion_tilt(void)
{
    /* 首かしげ: ちょっと横+上を向いて、きょとんと止まる */
    float dir = (esp_random() % 2) ? 1.0f : -1.0f;
    const Key k[] = {
        { 14.0f * dir, PITCH_MID + 35, 700, 1100 },
        { 0, PITCH_MID, 800, 0 },
    };
    play(k, 2);
}

static void motion_nod(void)
{
    const Key k[] = {
        { 0, PITCH_MID - 45, 240, 30 },
        { 0, PITCH_MID, 260, 120 },
        { 0, PITCH_MID - 45, 240, 30 },
        { 0, PITCH_MID, 260, 0 },
    };
    play(k, 4);
}

static void motion_wiggle(void)
{
    /* ぷるぷる: 小さく素早く左右 */
    const Key k[] = {
        { 7, PITCH_MID, 110, 0 },
        { -7, PITCH_MID, 110, 0 },
        { 7, PITCH_MID, 110, 0 },
        { -7, PITCH_MID, 110, 0 },
        { 0, PITCH_MID, 150, 0 },
    };
    play(k, 5);
}

static void motion_stretch(void)
{
    /* のび: ゆっくり上を向いて、ふぅと戻る */
    const Key k[] = {
        { 0, PITCH_MAX, 1400, 800 },
        { 0, PITCH_MID, 1100, 0 },
    };
    play(k, 2);
}

static void motion_glance(void)
{
    /* きょとん: ぱっと横を見てから戻る */
    float dir = (esp_random() % 2) ? 1.0f : -1.0f;
    const Key k[] = {
        { 28.0f * dir, PITCH_MID, 280, 800 },
        { 0, PITCH_MID, 600, 0 },
    };
    play(k, 2);
}

static void motion_dance(void)
{
    /* るんるん: 左右にゆれながら上を向く */
    const Key k[] = {
        { 12, PITCH_MID + 25, 350, 0 },
        { -12, PITCH_MID + 25, 350, 0 },
        { 12, PITCH_MID + 40, 350, 0 },
        { -12, PITCH_MID + 40, 350, 0 },
        { 0, PITCH_MID, 500, 0 },
    };
    play(k, 5);
}

static void body_task(void *arg)
{
    TickType_t next_move = xTaskGetTickCount() + pdMS_TO_TICKS(2500);
    TickType_t nod_cooldown = 0;
    bool was_speaking = false;
    float speak_hold = 0;

    /* 起動時は正面 */
    const Key home[] = {{ 0, PITCH_MID, 900, 0 }};
    play(home, 1);

    while (true) {
        TickType_t now = xTaskGetTickCount();

        /* ミュート中・無効化中は静かにする */
        if (uac_mic_is_muted() || !s_motion_enabled) {
            speak_hold = 0;
            was_speaking = false;
            next_move = now + pdMS_TO_TICKS(1200);
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }

        float level = uac_mic_get_level();
        if (level > 0.03f && now >= s_listen_block) {
            speak_hold = 2.0f;
        } else if (speak_hold > 0) {
            speak_hold -= 0.1f;
        }
        bool speaking = speak_hold > 0;

        if (speaking && !was_speaking && now >= nod_cooldown) {
            /* 話しかけられた瞬間に一度だけ: 正面を向いてこくこく */
            const Key front[] = {{ 0, PITCH_MID, 450, 100 }};
            play(front, 1);
            motion_nod();
            nod_cooldown = xTaskGetTickCount() + pdMS_TO_TICKS(5000);
            next_move = nod_cooldown;
        }
        was_speaking = speaking;

        /* 顔が見えていればそちらを向く（アイドルより優先） */
        if (now - s_hint_tick < pdMS_TO_TICKS(1500)) {
            float dx = s_hint_dx, dy = s_hint_dy;
            if (fabsf(dx) > TRACK_DEADZONE || fabsf(dy) > TRACK_DEADZONE) {
                float cur_yaw_deg = (s_yaw_cur - YAW_ZERO) * 50.0f / 160.0f;
                float new_yaw = cur_yaw_deg;
                int new_pitch = (int)lrintf(s_pitch_cur);
                if (fabsf(dx) > TRACK_DEADZONE) {
                    float d = dx * TRACK_YAW_SIGN * TRACK_YAW_GAIN;
                    if (d > 12.0f) { d = 12.0f; }
                    if (d < -12.0f) { d = -12.0f; }
                    new_yaw += d;
                }
                if (fabsf(dy) > TRACK_DEADZONE) {
                    new_pitch += (int)(dy * TRACK_PITCH_SIGN * TRACK_PITCH_GAIN);
                }
                const Key k[] = {{ new_yaw, new_pitch, 400, 0 }};
                play(k, 1);
            }
            next_move = xTaskGetTickCount() + pdMS_TO_TICKS(2000);
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        if (!speaking && now >= next_move) {
            uint32_t roll = esp_random() % 100;
            if (roll < 30) {
                motion_look(((esp_random() % 2) ? 1.0f : -1.0f) * (15.0f + (float)(esp_random() % 30)));
            } else if (roll < 45) {
                motion_look(0);
            } else if (roll < 60) {
                motion_tilt();
            } else if (roll < 72) {
                motion_glance();
            } else if (roll < 84) {
                motion_wiggle();
            } else if (roll < 93) {
                motion_stretch();
            } else {
                motion_dance();
            }
            next_move = xTaskGetTickCount() + pdMS_TO_TICKS(2800 + esp_random() % 5000);
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

extern "C" void body_set_motion_enabled(bool enabled)
{
    s_motion_enabled = enabled;
}

extern "C" bool body_get_motion_enabled(void)
{
    return s_motion_enabled;
}

extern "C" esp_err_t body_start(void)
{
    ESP_RETURN_ON_FALSE(py32_ready(), ESP_ERR_INVALID_STATE, TAG, "py32 not ready");

    /* pin0 = サーボ電源EN: 出力 + プルアップ + High */
    ESP_RETURN_ON_ERROR(py32_set_bit(PY32_REG_GPIO_M_L, 0, true), TAG, "dir failed");
    ESP_RETURN_ON_ERROR(py32_set_bit(PY32_REG_GPIO_PD_L, 0, false), TAG, "pd failed");
    ESP_RETURN_ON_ERROR(py32_set_bit(PY32_REG_GPIO_PU_L, 0, true), TAG, "pu failed");
    ESP_RETURN_ON_ERROR(py32_set_bit(PY32_REG_GPIO_O_L, 0, true), TAG, "power on failed");
    vTaskDelay(pdMS_TO_TICKS(200));

    ESP_RETURN_ON_FALSE(s_scs.begin(SERVO_UART, SERVO_BAUD, SERVO_TX_PIN, SERVO_RX_PIN),
                        ESP_FAIL, TAG, "scs bus init failed");

    BaseType_t ok = xTaskCreate(body_task, "body", 4096, NULL, 4, NULL);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_FAIL, TAG, "body task failed");

    ESP_LOGI(TAG, "body running");
    return ESP_OK;
}
