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

#ifdef __cplusplus
}
#endif
