#include "esp_check.h"
#include "esp_log.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "bsp/m5stack_core_s3.h"

#include "drivers/scservo/SCSCL.h"
#include "body.h"
#include "uac_mic.h"

static const char *TAG = "body";

/* PY32 I/O エキスパンダ (StackChan-BSP の PY32IOExpander 互換の最小実装) */
#define PY32_ADDR        0x6F
#define REG_VERSION      0x02
#define REG_GPIO_M_L     0x03  /* 方向 (1=出力) */
#define REG_GPIO_O_L     0x05  /* 出力値 */
#define REG_GPIO_PU_L    0x09  /* プルアップ */
#define REG_GPIO_PD_L    0x0B  /* プルダウン */
#define SERVO_POWER_PIN  0

/* サーボ (StackChan-BSP の工場設定値) */
#define SERVO_UART       UART_NUM_1
#define SERVO_BAUD       1000000
#define SERVO_TX_PIN     6
#define SERVO_RX_PIN     7
#define YAW_ID           1
#define YAW_ZERO         460   /* raw, 正面 */
#define PITCH_ID         2
#define PITCH_ZERO       620   /* raw, 角度0 */
#define PITCH_RAW_MIN    640   /* 約6° 上向きの安全範囲下限 */
#define PITCH_RAW_MAX    760   /* 約44° 上限 (推奨85°よりかなり手前) */

static SCSCL s_scs;
static i2c_master_dev_handle_t s_py32;

static esp_err_t py32_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_py32, buf, sizeof(buf), 100);
}

static esp_err_t py32_read_reg(uint8_t reg, uint8_t *val)
{
    return i2c_master_transmit_receive(s_py32, &reg, 1, val, 1, 100);
}

static esp_err_t py32_set_bit(uint8_t reg, uint8_t bit, bool on)
{
    uint8_t v = 0;
    ESP_RETURN_ON_ERROR(py32_read_reg(reg, &v), TAG, "py32 read failed");
    v = on ? (v | (1 << bit)) : (v & ~(1 << bit));
    return py32_write_reg(reg, v);
}

static esp_err_t servo_power_on(void)
{
    ESP_RETURN_ON_ERROR(bsp_i2c_init(), TAG, "i2c init failed");
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = PY32_ADDR,
        .scl_speed_hz = 100000,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bsp_i2c_get_handle(), &dev_cfg, &s_py32),
                        TAG, "py32 add failed");

    /* PY32 は起動が遅いので最大1.2秒リトライ (BSP と同じ作法) */
    uint8_t version = 0;
    for (int i = 0; i < 12; i++) {
        if (py32_read_reg(REG_VERSION, &version) == ESP_OK && version != 0 && version != 0xFF) {
            break;
        }
        version = 0;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    ESP_RETURN_ON_FALSE(version != 0, ESP_ERR_NOT_FOUND, TAG, "PY32 not responding");
    ESP_LOGI(TAG, "PY32 version: %d", version);

    /* pin0 = サーボ電源EN: 出力 + プルアップ + High */
    ESP_RETURN_ON_ERROR(py32_set_bit(REG_GPIO_M_L, SERVO_POWER_PIN, true), TAG, "dir failed");
    ESP_RETURN_ON_ERROR(py32_set_bit(REG_GPIO_PD_L, SERVO_POWER_PIN, false), TAG, "pd failed");
    ESP_RETURN_ON_ERROR(py32_set_bit(REG_GPIO_PU_L, SERVO_POWER_PIN, true), TAG, "pu failed");
    ESP_RETURN_ON_ERROR(py32_set_bit(REG_GPIO_O_L, SERVO_POWER_PIN, true), TAG, "out failed");
    vTaskDelay(pdMS_TO_TICKS(200));
    return ESP_OK;
}

/* deg: ヨーは正面0/左右±、ピッチは0が基準。raw = zero + deg*10*16/50 (1step=0.3125°) */
static inline int deg_to_raw(int zero, float deg)
{
    return zero + (int)(deg * 10.0f * 16.0f / 50.0f);
}

/* 自分のサーボ動作音を「話しかけられた」と誤認しないよう、動作中+αはマイク判定を止める */
static TickType_t s_listen_block;

static void note_moving(uint16_t time_ms)
{
    TickType_t until = xTaskGetTickCount() + pdMS_TO_TICKS(time_ms + 500);
    if (until > s_listen_block) {
        s_listen_block = until;
    }
}

static void move_yaw(float deg, uint16_t time_ms)
{
    int raw = deg_to_raw(YAW_ZERO, deg);
    if (raw < 0) { raw = 0; }
    if (raw > 1000) { raw = 1000; }
    s_scs.WritePos(YAW_ID, raw, time_ms, 0);
    note_moving(time_ms);
}

static void move_pitch_raw(int raw, uint16_t time_ms)
{
    if (raw < PITCH_RAW_MIN) { raw = PITCH_RAW_MIN; }
    if (raw > PITCH_RAW_MAX) { raw = PITCH_RAW_MAX; }
    s_scs.WritePos(PITCH_ID, raw, time_ms, 0);
    note_moving(time_ms);
}

static void body_task(void *arg)
{
    TickType_t next_move = xTaskGetTickCount() + pdMS_TO_TICKS(3000);
    float yaw = 0;
    int pitch_raw = (PITCH_RAW_MIN + PITCH_RAW_MAX) / 2;
    float speak_hold = 0;

    /* 起動時は正面を向く */
    move_yaw(0, 800);
    move_pitch_raw(pitch_raw, 800);

    bool was_speaking = false;
    TickType_t nod_cooldown = 0;

    while (true) {
        TickType_t now = xTaskGetTickCount();
        float level = uac_mic_get_level();

        /* 自分のサーボ動作中はマイク判定を止める（動作音の自己ループ防止） */
        if (level > 0.03f && now >= s_listen_block) {
            speak_hold = 2.0f;  /* 喋りかけられている */
        } else if (speak_hold > 0) {
            speak_hold -= 0.1f;
        }
        bool speaking = speak_hold > 0;

        if (speaking && !was_speaking && now >= nod_cooldown) {
            /* 話しかけられた瞬間に一度だけ: 正面を向いてこくこく */
            if (yaw != 0) {
                yaw = 0;
                move_yaw(0, 400);
                vTaskDelay(pdMS_TO_TICKS(450));
            }
            for (int i = 0; i < 2; i++) {
                move_pitch_raw(pitch_raw - 45, 250);
                vTaskDelay(pdMS_TO_TICKS(280));
                move_pitch_raw(pitch_raw, 280);
                vTaskDelay(pdMS_TO_TICKS(300));
            }
            nod_cooldown = xTaskGetTickCount() + pdMS_TO_TICKS(5000);
            next_move = nod_cooldown;  /* うなずき直後はしばらく静かに聞く */
        }
        was_speaking = speaking;

        /* アイドル: 静かなときだけゆっくりキョロキョロ */
        if (!speaking && now >= next_move) {
            uint32_t roll = esp_random() % 100;
            if (roll < 55) {
                yaw = ((esp_random() % 2) ? 1 : -1) * (15.0f + (float)(esp_random() % 30));
                move_yaw(yaw, 900 + esp_random() % 600);
            } else if (roll < 75) {
                yaw = 0;
                move_yaw(0, 900);
            } else {
                pitch_raw = PITCH_RAW_MIN + 20 + esp_random() % (PITCH_RAW_MAX - PITCH_RAW_MIN - 40);
                move_pitch_raw(pitch_raw, 800);
            }
            next_move = now + pdMS_TO_TICKS(2500 + esp_random() % 4500);
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

extern "C" esp_err_t body_start(void)
{
    ESP_RETURN_ON_ERROR(servo_power_on(), TAG, "servo power failed");
    ESP_RETURN_ON_FALSE(s_scs.begin(SERVO_UART, SERVO_BAUD, SERVO_TX_PIN, SERVO_RX_PIN),
                        ESP_FAIL, TAG, "scs bus init failed");

    BaseType_t ok = xTaskCreate(body_task, "body", 4096, NULL, 4, NULL);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_FAIL, TAG, "body task failed");

    ESP_LOGI(TAG, "body running");
    return ESP_OK;
}
