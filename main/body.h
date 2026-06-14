/*
 * body: 首振り（サーボ2軸）のモーションエンジン。
 * Feetech SCS バスサーボ (UART1, 1Mbps, TX=GPIO6/RX=GPIO7)、電源は PY32 pin0。
 * 20Hzのイージング制御でなめらかに動き、かわいいモーションのレパートリーを持つ。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#include "esp_err.h"

esp_err_t body_start(void);

/* メニューから動きのオン/オフを切り替える */
void body_set_motion_enabled(bool enabled);
bool body_get_motion_enabled(void);

/* tracker から: カメラ中心からの顔のズレ (-1..1)。受けている間は顔の方を向く */
void body_face_hint(float dx, float dy);

/* デバッグ: bit0=発話中 bit1=listen_block中 bit2=was_speaking */
uint8_t body_get_debug(void);

/* サーボ動作中(+動作音が残る間)か。発話の誤検知を防ぐために参照する */
bool body_servo_active(void);

#ifdef __cplusplus
}
#endif
