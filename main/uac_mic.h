/*
 * UAC マイク機能: ES7210 デュアルマイクの音声を USB Audio Class デバイスとして
 * ホスト (Mac) に提供する。
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t uac_mic_start(void);

/* ミュート操作。本体タッチ・ホストのどちらから変えてもここに集約される */
void uac_mic_set_mute(bool mute);
bool uac_mic_is_muted(void);
void uac_mic_set_on_mute_changed(void (*cb)(bool muted));

/* いまマイクに流れている音の平滑化レベル (0.0-1.0)。表情の音反応用 */
float uac_mic_get_level(void);

/* ホスト(Mac)がマイクとして録音中か。録音中はサーボ音を入れないため身体を止める */
bool uac_mic_host_active(void);

#ifdef __cplusplus
}
#endif
