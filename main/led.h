/*
 * led: ベース部の RGB LED 12個 (PY32 経由)。
 * ふんわり呼吸する暖色グロー。話しかけられると明るく、ミュート中は暗い赤。
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"

esp_err_t led_start(void);
void led_set_enabled(bool enabled);
bool led_get_enabled(void);
