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

static SCSCL s_scs;
static volatile bool s_motion_enabled = true;

/* 現在位置 (raw) */
static float s_yaw_cur = YAW_ZERO;
static float s_pitch_cur = PITCH_MID;

/* トルク状態。静止中は解放してハンチング(微振動=ガタガタ)と電気ノイズ(マイク誤検知)を止める */
static bool s_torque_on = false;

static void torque_set(bool on)
{
    if (on == s_torque_on) {
        return;
    }
    s_scs.EnableTorque(YAW_ID, on ? 1 : 0);
    s_scs.EnableTorque(PITCH_ID, on ? 1 : 0);
    s_torque_on = on;
}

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
static volatile uint8_t s_debug;  /* bit0=発話中 bit1=listen_block中 bit2=was_speaking */

extern "C" uint8_t body_get_debug(void)
{
    return s_debug;
}

/* サーボが動作中(+その動作音が残る間)か。発話の誤検知を防ぐため face/level 側で参照する */
extern "C" bool body_servo_active(void)
{
    return xTaskGetTickCount() < s_listen_block;
}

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

/* 1キーフレームを再生。サーボ内蔵の補間(WritePosのtime引数)で滑らかに動かす。
 * ソフトで小刻みに送ると却ってガタつくので、目標を1回送って移動時間だけ待つ。 */
static void move_to(float yaw_deg, int pitch_raw, int duration_ms)
{
    float yraw = yaw_deg_to_raw(yaw_deg);
    if (pitch_raw < PITCH_MIN) { pitch_raw = PITCH_MIN; }
    if (pitch_raw > PITCH_MAX) { pitch_raw = PITCH_MAX; }

    torque_set(true);
    s_scs.WritePos(YAW_ID, (u16)lrintf(yraw), duration_ms, 0);
    s_scs.WritePos(PITCH_ID, (u16)pitch_raw, duration_ms, 0);
    s_yaw_cur = yraw;
    s_pitch_cur = (float)pitch_raw;

    TickType_t until = xTaskGetTickCount() + pdMS_TO_TICKS(duration_ms + 500);
    if (until > s_listen_block) {
        s_listen_block = until;
    }
    vTaskDelay(pdMS_TO_TICKS(duration_ms));
}

static void play(const Key *keys, int n)
{
    for (int i = 0; i < n; i++) {
        move_to(keys[i].yaw_deg, keys[i].pitch_raw, keys[i].duration_ms);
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
    TickType_t next_move = xTaskGetTickCount() + pdMS_TO_TICKS(7000);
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
        /* listen_block(自分の動作音の除外)は「発話開始の判定」だけに効かせる。
         * 既に発話中なら声が続く限り維持し、相槌は本物の沈黙で打つ */
        if (level > 0.03f && (speak_hold > 0 || now >= s_listen_block)) {
            speak_hold = 0.8f;  /* 発話終了から約0.8秒で「切れ目」と判定 */
        } else if (speak_hold > 0) {
            speak_hold -= 0.1f;
        }
        bool speaking = speak_hold > 0;
        s_debug = (speaking ? 1 : 0) | ((now < s_listen_block) ? 2 : 0) | (was_speaking ? 4 : 0);

        /* 喋っている間はサーボを止めて聞く（動作音が録音に乗るため）。
         * ただし話し始めの瞬間だけ「はっ」と小さく顔を上げて聞く姿勢を取る */
        if (speaking) {
            if (!was_speaking) {
                float cur_yaw_deg = (s_yaw_cur - YAW_ZERO) * 50.0f / 160.0f;
                const Key perk[] = {{ cur_yaw_deg, PITCH_MID + 30, 300, 0 }};
                play(perk, 1);
            }
            was_speaking = true;
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        if (was_speaking && now >= nod_cooldown) {
            /* 発話の切れ目に相槌。単調にならないよう動きをランダムに */
            const Key front[] = {{ 0, PITCH_MID, 400, 60 }};
            play(front, 1);
            uint32_t roll = esp_random() % 100;
            if (roll < 60) {
                motion_nod();
            } else if (roll < 85) {
                motion_tilt();
            } else {
                motion_wiggle();
            }
            nod_cooldown = xTaskGetTickCount() + pdMS_TO_TICKS(2500);
            next_move = nod_cooldown;
        }
        was_speaking = false;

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
            if (roll < 34) {
                motion_look(((esp_random() % 2) ? 1.0f : -1.0f) * (15.0f + (float)(esp_random() % 30)));
            } else if (roll < 52) {
                motion_look(0);
            } else if (roll < 70) {
                motion_tilt();
            } else if (roll < 85) {
                motion_glance();
            } else {
                motion_stretch();
            }
            next_move = xTaskGetTickCount() + pdMS_TO_TICKS(11000 + esp_random() % 13000);
        } else if (!speaking && now < next_move) {
            /* アイドル待機中はトルクを抜く: 保持時のハンチング(ガタガタ)と
             * 電気ノイズ(マイク誤検知)を止める。次の move_to で自動的に再投入。 */
            torque_set(false);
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
