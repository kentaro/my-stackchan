#include <string.h>
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "bsp/m5stack_core_s3.h"

#include "py32.h"

static const char *TAG = "py32";

#define PY32_ADDR 0x6F

static i2c_master_dev_handle_t s_dev;
static SemaphoreHandle_t s_lock;
static bool s_ready;

esp_err_t py32_write(uint8_t reg, const uint8_t *data, size_t len)
{
    uint8_t buf[40];
    if (len + 1 > sizeof(buf)) {
        return ESP_ERR_INVALID_SIZE;
    }
    buf[0] = reg;
    memcpy(buf + 1, data, len);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    esp_err_t ret = i2c_master_transmit(s_dev, buf, len + 1, 100);
    xSemaphoreGive(s_lock);
    return ret;
}

esp_err_t py32_write8(uint8_t reg, uint8_t val)
{
    return py32_write(reg, &val, 1);
}

esp_err_t py32_read8(uint8_t reg, uint8_t *val)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    esp_err_t ret = i2c_master_transmit_receive(s_dev, &reg, 1, val, 1, 100);
    xSemaphoreGive(s_lock);
    return ret;
}

esp_err_t py32_set_bit(uint8_t reg, uint8_t bit, bool on)
{
    uint8_t v = 0;
    ESP_RETURN_ON_ERROR(py32_read8(reg, &v), TAG, "read failed");
    v = on ? (v | (1 << bit)) : (v & ~(1 << bit));
    return py32_write8(reg, v);
}

bool py32_ready(void)
{
    return s_ready;
}

esp_err_t py32_init(void)
{
    ESP_RETURN_ON_ERROR(bsp_i2c_init(), TAG, "i2c init failed");
    s_lock = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(s_lock, ESP_ERR_NO_MEM, TAG, "mutex failed");

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = PY32_ADDR,
        .scl_speed_hz = 100000,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bsp_i2c_get_handle(), &dev_cfg, &s_dev),
                        TAG, "add device failed");

    /* PY32 は起動が遅いので最大1.2秒リトライ */
    uint8_t version = 0;
    for (int i = 0; i < 12; i++) {
        if (py32_read8(PY32_REG_VERSION, &version) == ESP_OK && version != 0 && version != 0xFF) {
            break;
        }
        version = 0;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    ESP_RETURN_ON_FALSE(version != 0, ESP_ERR_NOT_FOUND, TAG, "PY32 not responding");
    ESP_LOGI(TAG, "PY32 version: %d", version);
    s_ready = true;
    return ESP_OK;
}
