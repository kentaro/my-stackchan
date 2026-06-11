/*
 * py32: ベース部の PY32 I/O エキスパンダ (I2C 0x6F) への共通アクセス。
 * サーボ電源 (pin0) と RGB LED (12個, レジスタ 0x24/0x30) を司る。
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PY32_REG_VERSION    0x02
#define PY32_REG_GPIO_M_L   0x03
#define PY32_REG_GPIO_M_H   0x04
#define PY32_REG_GPIO_O_L   0x05
#define PY32_REG_GPIO_PU_L  0x09
#define PY32_REG_GPIO_PU_H  0x0A
#define PY32_REG_GPIO_PD_L  0x0B
#define PY32_REG_GPIO_DRV_H 0x14
#define PY32_REG_LED_CFG    0x24
#define PY32_REG_LED_RAM    0x30

esp_err_t py32_init(void);
bool py32_ready(void);
esp_err_t py32_write(uint8_t reg, const uint8_t *data, size_t len);
esp_err_t py32_write8(uint8_t reg, uint8_t val);
esp_err_t py32_read8(uint8_t reg, uint8_t *val);
esp_err_t py32_set_bit(uint8_t reg, uint8_t bit, bool on);

#ifdef __cplusplus
}
#endif
