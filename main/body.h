/*
 * body: 首振り（サーボ2軸）のアイドルモーション。
 * Feetech SCS バスサーボ (UART1, 1Mbps, TX=GPIO6/RX=GPIO7)、
 * 電源はベース部 PY32 I/O エキスパンダ (I2C 0x6F) の pin0。
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "esp_err.h"

esp_err_t body_start(void);

#ifdef __cplusplus
}
#endif
