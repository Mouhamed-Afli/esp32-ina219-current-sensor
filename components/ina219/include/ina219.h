/**
 * @file ina219.h
 * @brief ESP-IDF driver for the Texas Instruments INA219 current / power monitor.
 *
 * Built on the ESP-IDF "new" I2C master driver (driver/i2c_master.h, IDF >= 5.2).
 *
 * Features
 *  - Handle based: several INA219 chips can share one I2C bus.
 *  - Automatic calibration from the shunt resistance and the max expected current.
 *  - Continuous or triggered (single-shot, low-power) measurement modes.
 *  - Signed current / shunt voltage (bidirectional measurement).
 *  - All values returned in SI-friendly units (mV, mA, mW) as float.
 *
 * Minimal usage
 * @code
 * i2c_master_bus_handle_t bus;   // created with i2c_new_master_bus()
 * ina219_handle_t ina;
 * ina219_config_t cfg = INA219_CONFIG_DEFAULT();
 * ESP_ERROR_CHECK(ina219_init(bus, &cfg, &ina));
 *
 * ina219_reading_t r;
 * ESP_ERROR_CHECK(ina219_read(ina, &r));
 * printf("%.2f mV  %.2f mA  %.2f mW\n", r.bus_voltage_mv, r.current_ma, r.power_mw);
 * @endcode
 */
#ifndef INA219_H
#define INA219_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------------- */
/* I2C addresses (7-bit). Selected with the A0 / A1 pins.                    */
/* ------------------------------------------------------------------------- */
#define INA219_ADDR_GND_GND   0x40  /**< A1=GND, A0=GND (default on most breakout boards) */
#define INA219_ADDR_GND_VS    0x41  /**< A1=GND, A0=VS  */
#define INA219_ADDR_GND_SDA   0x42  /**< A1=GND, A0=SDA */
#define INA219_ADDR_GND_SCL   0x43  /**< A1=GND, A0=SCL */
#define INA219_ADDR_VS_GND    0x44  /**< A1=VS,  A0=GND */
#define INA219_ADDR_VS_VS     0x45  /**< A1=VS,  A0=VS  */

/* ------------------------------------------------------------------------- */
/* Register map                                                              */
/* ------------------------------------------------------------------------- */
#define INA219_REG_CONFIG         0x00
#define INA219_REG_SHUNT_VOLTAGE  0x01
#define INA219_REG_BUS_VOLTAGE    0x02
#define INA219_REG_POWER          0x03
#define INA219_REG_CURRENT        0x04
#define INA219_REG_CALIBRATION    0x05

/** Bus voltage full-scale range (BRNG, config bit 13). */
typedef enum {
    INA219_RANGE_16V = 0,
    INA219_RANGE_32V = 1,
} ina219_bus_range_t;

/** Shunt PGA gain / full-scale shunt voltage (PG, config bits 12..11). */
typedef enum {
    INA219_GAIN_40MV  = 0,  /**< +/-40 mV  */
    INA219_GAIN_80MV  = 1,  /**< +/-80 mV  */
    INA219_GAIN_160MV = 2,  /**< +/-160 mV */
    INA219_GAIN_320MV = 3,  /**< +/-320 mV (power-on default) */
} ina219_gain_t;

/**
 * ADC resolution / averaging (BADC bits 10..7 and SADC bits 6..3 share this encoding).
 * Conversion time in brackets.
 */
typedef enum {
    INA219_ADC_9BIT        = 0x0,  /**< 84 us    */
    INA219_ADC_10BIT       = 0x1,  /**< 148 us   */
    INA219_ADC_11BIT       = 0x2,  /**< 276 us   */
    INA219_ADC_12BIT       = 0x3,  /**< 532 us (default) */
    INA219_ADC_12BIT_2S    = 0x9,  /**< 1.06 ms  */
    INA219_ADC_12BIT_4S    = 0xA,  /**< 2.13 ms  */
    INA219_ADC_12BIT_8S    = 0xB,  /**< 4.26 ms  */
    INA219_ADC_12BIT_16S   = 0xC,  /**< 8.51 ms  */
    INA219_ADC_12BIT_32S   = 0xD,  /**< 17.02 ms */
    INA219_ADC_12BIT_64S   = 0xE,  /**< 34.05 ms */
    INA219_ADC_12BIT_128S  = 0xF,  /**< 68.10 ms */
} ina219_adc_t;

/** Operating mode (MODE, config bits 2..0). */
typedef enum {
    INA219_MODE_POWER_DOWN     = 0x0,
    INA219_MODE_SHUNT_TRIG     = 0x1,
    INA219_MODE_BUS_TRIG       = 0x2,
    INA219_MODE_SHUNT_BUS_TRIG = 0x3,  /**< single-shot, chip idles between reads */
    INA219_MODE_ADC_OFF        = 0x4,
    INA219_MODE_SHUNT_CONT     = 0x5,
    INA219_MODE_BUS_CONT       = 0x6,
    INA219_MODE_SHUNT_BUS_CONT = 0x7,  /**< continuous (power-on default) */
} ina219_mode_t;

/** Device configuration passed to ina219_init(). */
typedef struct {
    uint16_t           i2c_address;     /**< 7-bit address, see INA219_ADDR_* */
    uint32_t           scl_speed_hz;    /**< I2C clock, up to 400 kHz on ESP32 */
    int                timeout_ms;      /**< Timeout for each I2C transaction */
    float              shunt_ohms;      /**< Shunt resistor value in ohms (0.1 on most boards) */
    float              max_current_a;   /**< Largest current you expect to measure, in A */
    ina219_bus_range_t bus_range;
    ina219_gain_t      gain;            /**< Must cover shunt_ohms * max_current_a */
    ina219_adc_t       bus_adc;
    ina219_adc_t       shunt_adc;
    ina219_mode_t      mode;
} ina219_config_t;

/**
 * Default configuration: address 0x40, 400 kHz, 0.1 ohm shunt, 1 A max,
 * 16 V range, +/-80 mV gain, 12-bit ADCs, continuous shunt + bus.
 */
#define INA219_CONFIG_DEFAULT() {               \
    .i2c_address   = INA219_ADDR_GND_GND,       \
    .scl_speed_hz  = 400000,                    \
    .timeout_ms    = 100,                       \
    .shunt_ohms    = 0.1f,                      \
    .max_current_a = 1.0f,                      \
    .bus_range     = INA219_RANGE_16V,          \
    .gain          = INA219_GAIN_80MV,          \
    .bus_adc       = INA219_ADC_12BIT,          \
    .shunt_adc     = INA219_ADC_12BIT,          \
    .mode          = INA219_MODE_SHUNT_BUS_CONT,\
}

/** One complete measurement. */
typedef struct {
    float bus_voltage_mv;    /**< Voltage on VIN- relative to GND */
    float shunt_voltage_mv;  /**< Signed voltage across the shunt */
    float current_ma;        /**< Signed current through the shunt */
    float power_mw;          /**< Bus voltage x current, computed by the chip */
    bool  overflow;          /**< Math overflow: current/power are invalid, use a larger gain */
} ina219_reading_t;

/** Opaque device handle. */
typedef struct ina219_dev_t *ina219_handle_t;

/**
 * @brief Add an INA219 to an I2C bus, reset it and program configuration + calibration.
 *
 * @param bus     I2C master bus created with i2c_new_master_bus().
 * @param config  Device configuration (INA219_CONFIG_DEFAULT() is a good start).
 * @param[out] out_handle  Device handle on success.
 * @return ESP_OK, ESP_ERR_INVALID_ARG, ESP_ERR_NO_MEM or an I2C error.
 */
esp_err_t ina219_init(i2c_master_bus_handle_t bus, const ina219_config_t *config,
                      ina219_handle_t *out_handle);

/** @brief Power the chip down, remove it from the bus and free the handle. */
esp_err_t ina219_deinit(ina219_handle_t handle);

/** @brief Change the operating mode (e.g. power down, or switch continuous <-> triggered). */
esp_err_t ina219_set_mode(ina219_handle_t handle, ina219_mode_t mode);

/**
 * @brief Read bus voltage, shunt voltage, current and power in one call.
 *
 * In a triggered mode this starts a conversion and waits for it to finish
 * (the chip then goes idle by itself). In continuous mode it returns the
 * latest completed conversion.
 */
esp_err_t ina219_read(ina219_handle_t handle, ina219_reading_t *out);

/** @brief Read only the bus voltage in mV. */
esp_err_t ina219_get_bus_voltage_mv(ina219_handle_t handle, float *mv);

/** @brief Read only the signed shunt voltage in mV. */
esp_err_t ina219_get_shunt_voltage_mv(ina219_handle_t handle, float *mv);

/** @brief Read only the signed current in mA. */
esp_err_t ina219_get_current_ma(ina219_handle_t handle, float *ma);

/** @brief Read only the power in mW. */
esp_err_t ina219_get_power_mw(ina219_handle_t handle, float *mw);

/** @brief Raw 16-bit register write (big-endian on the wire). */
esp_err_t ina219_write_reg(ina219_handle_t handle, uint8_t reg, uint16_t value);

/** @brief Raw 16-bit register read (big-endian on the wire). */
esp_err_t ina219_read_reg(ina219_handle_t handle, uint8_t reg, uint16_t *value);

#ifdef __cplusplus
}
#endif

#endif /* INA219_H */
