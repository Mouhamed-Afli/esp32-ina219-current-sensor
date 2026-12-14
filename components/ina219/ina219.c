/**
 * @file ina219.c
 * @brief ESP-IDF driver for the Texas Instruments INA219 current / power monitor.
 *
 * Formulas (datasheet SBOS448, section 8.5):
 *   Current_LSB  = max_expected_current / 2^15
 *   Cal          = trunc(0.04096 / (Current_LSB * R_shunt))
 *   Power_LSB    = 20 * Current_LSB
 *   Shunt LSB    = 10 uV      (signed register)
 *   Bus LSB      = 4 mV       (register >> 3)
 */
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "ina219.h"

static const char *TAG = "ina219";

/* Config register fields */
#define CFG_RST_BIT       15
#define CFG_BRNG_SHIFT    13
#define CFG_PG_SHIFT      11
#define CFG_BADC_SHIFT    7
#define CFG_SADC_SHIFT    3
#define CFG_MODE_MASK     0x0007

/* Bus voltage register flags */
#define BUS_CNVR          (1u << 1)   /* conversion ready */
#define BUS_OVF           (1u << 0)   /* math overflow    */

#define SHUNT_LSB_MV      0.01f       /* 10 uV */
#define BUS_LSB_MV        4.0f        /* 4 mV  */
#define CAL_SCALE         0.04096f

struct ina219_dev_t {
    i2c_master_dev_handle_t i2c;
    int      timeout_ms;
    uint16_t config;          /* config register value without the MODE bits */
    ina219_mode_t mode;
    ina219_adc_t  bus_adc;
    ina219_adc_t  shunt_adc;
    float    current_lsb_ma;  /* mA per bit of the current register */
    float    power_lsb_mw;    /* mW per bit of the power register   */
};

/* ------------------------------------------------------------------------- */
/* Low-level register access                                                 */
/* ------------------------------------------------------------------------- */

esp_err_t ina219_write_reg(ina219_handle_t h, uint8_t reg, uint16_t value)
{
    ESP_RETURN_ON_FALSE(h, ESP_ERR_INVALID_ARG, TAG, "null handle");
    /* Pointer byte + MSB + LSB must go in a single I2C transaction. */
    const uint8_t buf[3] = { reg, (uint8_t)(value >> 8), (uint8_t)value };
    return i2c_master_transmit(h->i2c, buf, sizeof(buf), h->timeout_ms);
}

esp_err_t ina219_read_reg(ina219_handle_t h, uint8_t reg, uint16_t *value)
{
    ESP_RETURN_ON_FALSE(h && value, ESP_ERR_INVALID_ARG, TAG, "invalid arg");
    uint8_t buf[2];
    /* Set register pointer then read 2 bytes with a repeated START. */
    esp_err_t err = i2c_master_transmit_receive(h->i2c, &reg, 1, buf, sizeof(buf), h->timeout_ms);
    if (err == ESP_OK) {
        *value = ((uint16_t)buf[0] << 8) | buf[1];
    }
    return err;
}

/* ------------------------------------------------------------------------- */
/* Helpers                                                                   */
/* ------------------------------------------------------------------------- */

/* Conversion time in microseconds for one ADC setting (datasheet table 5). */
static uint32_t adc_conv_time_us(ina219_adc_t adc)
{
    switch (adc) {
    case INA219_ADC_9BIT:       return 84;
    case INA219_ADC_10BIT:      return 148;
    case INA219_ADC_11BIT:      return 276;
    case INA219_ADC_12BIT_2S:   return 1060;
    case INA219_ADC_12BIT_4S:   return 2130;
    case INA219_ADC_12BIT_8S:   return 4260;
    case INA219_ADC_12BIT_16S:  return 8510;
    case INA219_ADC_12BIT_32S:  return 17020;
    case INA219_ADC_12BIT_64S:  return 34050;
    case INA219_ADC_12BIT_128S: return 68100;
    case INA219_ADC_12BIT:
    default:                    return 532;
    }
}

static bool mode_is_triggered(ina219_mode_t m)
{
    return m >= INA219_MODE_SHUNT_TRIG && m <= INA219_MODE_SHUNT_BUS_TRIG;
}

static uint32_t expected_conv_time_us(const struct ina219_dev_t *h)
{
    uint32_t t = 0;
    if (h->mode & 0x1) t += adc_conv_time_us(h->shunt_adc);  /* shunt enabled */
    if (h->mode & 0x2) t += adc_conv_time_us(h->bus_adc);    /* bus enabled   */
    return t;
}

static void wait_us(uint32_t us)
{
    const uint32_t tick_us = portTICK_PERIOD_MS * 1000;
    if (us >= tick_us) {
        vTaskDelay((us + tick_us - 1) / tick_us);   /* yield to other tasks */
    } else {
        esp_rom_delay_us(us);                       /* too short for the scheduler */
    }
}

/* Start a single-shot conversion and wait until CNVR is set. Returns the bus register. */
static esp_err_t trigger_and_wait(ina219_handle_t h, uint16_t *bus_raw)
{
    ESP_RETURN_ON_ERROR(ina219_write_reg(h, INA219_REG_CONFIG, h->config | h->mode),
                        TAG, "trigger failed");

    const uint32_t conv_us = expected_conv_time_us(h);
    wait_us(conv_us);

    /* Poll CNVR; allow one extra nominal period + 2 ms for oscillator tolerance. */
    const int64_t deadline = esp_timer_get_time() + conv_us + 2000;
    do {
        ESP_RETURN_ON_ERROR(ina219_read_reg(h, INA219_REG_BUS_VOLTAGE, bus_raw), TAG, "read failed");
        if (*bus_raw & BUS_CNVR) {
            return ESP_OK;
        }
        esp_rom_delay_us(50);
    } while (esp_timer_get_time() < deadline);

    ESP_LOGW(TAG, "conversion timeout");
    return ESP_ERR_TIMEOUT;
}

/* ------------------------------------------------------------------------- */
/* Public API                                                                */
/* ------------------------------------------------------------------------- */

esp_err_t ina219_init(i2c_master_bus_handle_t bus, const ina219_config_t *cfg,
                      ina219_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(bus && cfg && out_handle, ESP_ERR_INVALID_ARG, TAG, "invalid arg");
    ESP_RETURN_ON_FALSE(cfg->shunt_ohms > 0.0f && cfg->max_current_a > 0.0f,
                        ESP_ERR_INVALID_ARG, TAG, "shunt_ohms and max_current_a must be > 0");

    /* Warn if the expected shunt voltage exceeds the selected PGA range. */
    const float vshunt_max_mv = cfg->shunt_ohms * cfg->max_current_a * 1000.0f;
    const float pga_mv = 40.0f * (float)(1 << cfg->gain);
    if (vshunt_max_mv > pga_mv) {
        ESP_LOGW(TAG, "shunt voltage at max current (%.1f mV) exceeds gain range (%.0f mV)",
                 vshunt_max_mv, pga_mv);
    }

    /* Calibration: pick the finest current LSB that still covers max_current_a. */
    float current_lsb_a = cfg->max_current_a / 32768.0f;
    uint32_t cal = (uint32_t)(CAL_SCALE / (current_lsb_a * cfg->shunt_ohms));
    if (cal > 0xFFFE) {
        cal = 0xFFFE;
    }
    cal &= 0xFFFE;   /* bit 0 is read-only */
    ESP_RETURN_ON_FALSE(cal != 0, ESP_ERR_INVALID_ARG, TAG,
                        "max_current_a too large for this shunt");
    /* Recompute LSB from the rounded calibration so results stay exact. */
    current_lsb_a = CAL_SCALE / ((float)cal * cfg->shunt_ohms);

    struct ina219_dev_t *h = calloc(1, sizeof(*h));
    ESP_RETURN_ON_FALSE(h, ESP_ERR_NO_MEM, TAG, "no memory");

    h->timeout_ms     = cfg->timeout_ms > 0 ? cfg->timeout_ms : 100;
    h->mode           = cfg->mode;
    h->bus_adc        = cfg->bus_adc;
    h->shunt_adc      = cfg->shunt_adc;
    h->current_lsb_ma = current_lsb_a * 1000.0f;
    h->power_lsb_mw   = current_lsb_a * 20.0f * 1000.0f;
    h->config = (uint16_t)((cfg->bus_range << CFG_BRNG_SHIFT) |
                           (cfg->gain      << CFG_PG_SHIFT)   |
                           (cfg->bus_adc   << CFG_BADC_SHIFT) |
                           (cfg->shunt_adc << CFG_SADC_SHIFT));

    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = cfg->i2c_address,
        .scl_speed_hz    = cfg->scl_speed_hz,
    };
    esp_err_t err = i2c_master_bus_add_device(bus, &dev_cfg, &h->i2c);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "add device failed: %s", esp_err_to_name(err));
        free(h);
        return err;
    }

    /* Reset, then write calibration and configuration. */
    err = ina219_write_reg(h, INA219_REG_CONFIG, 1u << CFG_RST_BIT);
    if (err == ESP_OK) err = ina219_write_reg(h, INA219_REG_CALIBRATION, (uint16_t)cal);
    if (err == ESP_OK) err = ina219_write_reg(h, INA219_REG_CONFIG, h->config | h->mode);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "INA219 not responding at 0x%02X: %s", cfg->i2c_address, esp_err_to_name(err));
        i2c_master_bus_rm_device(h->i2c);
        free(h);
        return err;
    }

    ESP_LOGI(TAG, "ready @0x%02X cal=%u current_lsb=%.2f uA", cfg->i2c_address,
             (unsigned)cal, current_lsb_a * 1e6f);
    *out_handle = h;
    return ESP_OK;
}

esp_err_t ina219_deinit(ina219_handle_t h)
{
    ESP_RETURN_ON_FALSE(h, ESP_ERR_INVALID_ARG, TAG, "null handle");
    ina219_write_reg(h, INA219_REG_CONFIG, h->config | INA219_MODE_POWER_DOWN);
    esp_err_t err = i2c_master_bus_rm_device(h->i2c);
    free(h);
    return err;
}

esp_err_t ina219_set_mode(ina219_handle_t h, ina219_mode_t mode)
{
    ESP_RETURN_ON_FALSE(h && (mode & ~CFG_MODE_MASK) == 0, ESP_ERR_INVALID_ARG, TAG, "invalid arg");
    ESP_RETURN_ON_ERROR(ina219_write_reg(h, INA219_REG_CONFIG, h->config | mode), TAG, "write failed");
    h->mode = mode;
    return ESP_OK;
}

esp_err_t ina219_read(ina219_handle_t h, ina219_reading_t *out)
{
    ESP_RETURN_ON_FALSE(h && out, ESP_ERR_INVALID_ARG, TAG, "invalid arg");

    uint16_t bus, shunt, current, power;
    if (mode_is_triggered(h->mode)) {
        ESP_RETURN_ON_ERROR(trigger_and_wait(h, &bus), TAG, "conversion failed");
    } else {
        ESP_RETURN_ON_ERROR(ina219_read_reg(h, INA219_REG_BUS_VOLTAGE, &bus), TAG, "bus read failed");
    }
    ESP_RETURN_ON_ERROR(ina219_read_reg(h, INA219_REG_SHUNT_VOLTAGE, &shunt), TAG, "shunt read failed");
    ESP_RETURN_ON_ERROR(ina219_read_reg(h, INA219_REG_CURRENT, &current), TAG, "current read failed");
    /* Reading POWER last also clears the CNVR flag for the next conversion. */
    ESP_RETURN_ON_ERROR(ina219_read_reg(h, INA219_REG_POWER, &power), TAG, "power read failed");

    out->bus_voltage_mv   = (float)(bus >> 3) * BUS_LSB_MV;
    out->shunt_voltage_mv = (float)(int16_t)shunt * SHUNT_LSB_MV;
    out->current_ma       = (float)(int16_t)current * h->current_lsb_ma;
    out->power_mw         = (float)power * h->power_lsb_mw;
    out->overflow         = (bus & BUS_OVF) != 0;
    return ESP_OK;
}

esp_err_t ina219_get_bus_voltage_mv(ina219_handle_t h, float *mv)
{
    ESP_RETURN_ON_FALSE(mv, ESP_ERR_INVALID_ARG, TAG, "null output");
    uint16_t raw;
    ESP_RETURN_ON_ERROR(ina219_read_reg(h, INA219_REG_BUS_VOLTAGE, &raw), TAG, "read failed");
    *mv = (float)(raw >> 3) * BUS_LSB_MV;
    return ESP_OK;
}

esp_err_t ina219_get_shunt_voltage_mv(ina219_handle_t h, float *mv)
{
    ESP_RETURN_ON_FALSE(mv, ESP_ERR_INVALID_ARG, TAG, "null output");
    uint16_t raw;
    ESP_RETURN_ON_ERROR(ina219_read_reg(h, INA219_REG_SHUNT_VOLTAGE, &raw), TAG, "read failed");
    *mv = (float)(int16_t)raw * SHUNT_LSB_MV;
    return ESP_OK;
}

esp_err_t ina219_get_current_ma(ina219_handle_t h, float *ma)
{
    ESP_RETURN_ON_FALSE(ma, ESP_ERR_INVALID_ARG, TAG, "null output");
    uint16_t raw;
    ESP_RETURN_ON_ERROR(ina219_read_reg(h, INA219_REG_CURRENT, &raw), TAG, "read failed");
    *ma = (float)(int16_t)raw * h->current_lsb_ma;
    return ESP_OK;
}

esp_err_t ina219_get_power_mw(ina219_handle_t h, float *mw)
{
    ESP_RETURN_ON_FALSE(mw, ESP_ERR_INVALID_ARG, TAG, "null output");
    uint16_t raw;
    ESP_RETURN_ON_ERROR(ina219_read_reg(h, INA219_REG_POWER, &raw), TAG, "read failed");
    *mw = (float)raw * h->power_lsb_mw;
    return ESP_OK;
}
