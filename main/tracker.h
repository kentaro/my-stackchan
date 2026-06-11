/*
 * tracker: カメラ (GC0308) で顔を検出して、その方向に首を向ける。
 * 検出は esp-dl の human_face_detect をチップ上で実行（クラウド送信なし）。
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "esp_err.h"

esp_err_t tracker_start(void);

/* デバッグ用: 0=停止, 1=動作中(顔なし), 2=顔を発見(直近1秒以内) */
int tracker_get_state(void);
float tracker_get_dx(void);

#ifdef __cplusplus
}
#endif
