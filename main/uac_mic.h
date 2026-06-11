/*
 * UAC マイク機能: ES7210 デュアルマイクの音声を USB Audio Class デバイスとして
 * ホスト (Mac) に提供する。
 */
#pragma once

#include "esp_err.h"

esp_err_t uac_mic_start(void);
