/*
 * INA219 example: prints bus voltage, shunt voltage, current and power every second.
 *
 * Wiring (ESP32 DevKit):  INA219 SDA -> GPIO21, SCL -> GPIO22, VCC -> 3V3, GND -> GND
 */
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "ina219.h"

#define I2C_PORT     I2C_NUM_0
#define I2C_SDA_IO   21
#define I2C_SCL_IO   22

static const char *TAG = "app";

void app_main(void)
{
    /* 1. Create the I2C bus (can be shared with other sensors). */
    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_PORT,
        .sda_io_num = I2C_SDA_IO,
        .scl_io_num = I2C_SCL_IO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,  /* breakout boards usually have their own pull-ups too */
    };
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));

    /* 2. Add the INA219. Adjust shunt / max current to your hardware. */
    ina219_config_t cfg = INA219_CONFIG_DEFAULT();
    cfg.shunt_ohms    = 0.1f;   /* R100 on most breakout boards */
    cfg.max_current_a = 1.0f;
    cfg.gain          = INA219_GAIN_160MV;          /* 0.1 ohm x 1 A = 100 mV  */
    cfg.mode          = INA219_MODE_SHUNT_BUS_TRIG; /* single-shot: chip idles between reads */

    ina219_handle_t ina;
    ESP_ERROR_CHECK(ina219_init(bus, &cfg, &ina));

    /* 3. Measure. */
    ina219_reading_t r;
    while (1) {
        esp_err_t err = ina219_read(ina, &r);
        if (err == ESP_OK) {
            printf("Bus: %7.1f mV | Shunt: %7.2f mV | Current: %8.2f mA | Power: %8.1f mW%s\n",
                   r.bus_voltage_mv, r.shunt_voltage_mv, r.current_ma, r.power_mw,
                   r.overflow ? "  [OVERFLOW]" : "");
        } else {
            ESP_LOGE(TAG, "read failed: %s", esp_err_to_name(err));
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
