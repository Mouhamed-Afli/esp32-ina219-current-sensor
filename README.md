# ESP32 INA219 Current Sensor Driver (ESP-IDF)

A lightweight, handle-based ESP-IDF driver for the **Texas Instruments INA219** high-side current / power monitor, plus a ready-to-run example.

Built on the new ESP-IDF I2C master driver (`driver/i2c_master.h`). Tested to build with **ESP-IDF v6.1** and compatible with **v5.3+**.

## Features

- Measures **bus voltage, shunt voltage, current and power** in one call
- **Automatic calibration** computed from your shunt resistor and maximum expected current
- **Signed** current and shunt voltage, so it can measure current in both directions
- **Continuous** or **triggered (single-shot)** mode. In triggered mode the chip waits idle between readings to save power.
- Waits for the end of a conversion using the datasheet timings plus the `CNVR` (conversion ready) flag, so it never reads stale values
- Overflow detection (`OVF` flag)
- Several INA219 chips can share one I2C bus (up to 16 addresses)
- Every function returns `esp_err_t`, and the driver keeps no global state

## Hardware

| INA219 pin | ESP32 pin |
|------------|-----------|
| VCC        | 3V3       |
| GND        | GND       |
| SDA        | GPIO 21   |
| SCL        | GPIO 22   |

Connect the load **in series** between `VIN+` and `VIN-`. The bus voltage is measured on `VIN-` relative to GND, so the INA219 GND and the load GND must be connected together.

Most breakout boards use a **0.1 Ω** shunt (`R100`) and address **0x40** (A0 = A1 = GND).

| A1  | A0  | Address |
|-----|-----|---------|
| GND | GND | 0x40    |
| GND | VS  | 0x41    |
| GND | SDA | 0x42    |
| GND | SCL | 0x43    |
| VS  | GND | 0x44    |
| VS  | VS  | 0x45    |

See the [datasheet](datasheet/ina219.pdf) for the full table.

## Project structure

```
.
├── CMakeLists.txt
├── components/
│   └── ina219/              # reusable driver component
│       ├── CMakeLists.txt
│       ├── include/ina219.h # public API (documented)
│       └── ina219.c
├── main/
│   ├── CMakeLists.txt
│   └── main.c               # example application
└── datasheet/
    └── ina219.pdf
```

## Build and flash

```bash
idf.py set-target esp32
idf.py build
idf.py -p COM3 flash monitor      # replace COM3 with your port
```

Example output:

```
Bus:  5012.0 mV | Shunt:   12.34 mV | Current:   123.40 mA | Power:    618.4 mW
```

## Quick start

```c
#include "driver/i2c_master.h"
#include "ina219.h"

// 1. Create the I2C bus
i2c_master_bus_config_t bus_cfg = {
    .i2c_port = I2C_NUM_0,
    .sda_io_num = 21,
    .scl_io_num = 22,
    .clk_source = I2C_CLK_SRC_DEFAULT,
    .glitch_ignore_cnt = 7,
    .flags.enable_internal_pullup = true,
};
i2c_master_bus_handle_t bus;
ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));

// 2. Add the INA219
ina219_config_t cfg = INA219_CONFIG_DEFAULT();
cfg.shunt_ohms    = 0.1f;
cfg.max_current_a = 1.0f;
cfg.gain          = INA219_GAIN_160MV;

ina219_handle_t ina;
ESP_ERROR_CHECK(ina219_init(bus, &cfg, &ina));

// 3. Read
ina219_reading_t r;
ESP_ERROR_CHECK(ina219_read(ina, &r));
printf("%.1f mV  %.2f mA  %.1f mW\n", r.bus_voltage_mv, r.current_ma, r.power_mw);
```

## Using the driver in another project

Copy `components/ina219` into your project's `components/` folder, then add it to your `main/CMakeLists.txt`:

```cmake
idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES ina219 esp_driver_i2c)
```

## Configuration

`INA219_CONFIG_DEFAULT()` fills in sensible values. Change only the fields you need.

| Field           | Default                      | Description |
|-----------------|------------------------------|-------------|
| `i2c_address`   | `0x40`                       | 7-bit address (`INA219_ADDR_*`) |
| `scl_speed_hz`  | `400000`                     | I2C clock |
| `timeout_ms`    | `100`                        | Timeout of each I2C transaction |
| `shunt_ohms`    | `0.1`                        | Shunt resistor value (Ω) |
| `max_current_a` | `1.0`                        | Largest current you expect (A). Sets the resolution. |
| `bus_range`     | `INA219_RANGE_16V`           | `16V` or `32V` full scale |
| `gain`          | `INA219_GAIN_80MV`           | Shunt full scale: ±40 / 80 / 160 / 320 mV |
| `bus_adc`       | `INA219_ADC_12BIT`           | Bus ADC resolution / averaging |
| `shunt_adc`     | `INA219_ADC_12BIT`           | Shunt ADC resolution / averaging |
| `mode`          | `INA219_MODE_SHUNT_BUS_CONT` | Operating mode |

### Choosing the gain

The gain must cover the largest shunt voltage, which is `shunt_ohms × max_current_a`:

| Max shunt voltage | Gain                |
|-------------------|---------------------|
| ≤ 40 mV           | `INA219_GAIN_40MV`  |
| ≤ 80 mV           | `INA219_GAIN_80MV`  |
| ≤ 160 mV          | `INA219_GAIN_160MV` |
| ≤ 320 mV          | `INA219_GAIN_320MV` |

For example, a 0.1 Ω shunt at 1 A gives 100 mV, so use `INA219_GAIN_160MV`. The driver logs a warning if the gain you chose is too small.

### Calibration (done automatically)

From datasheet section 8.5:

```
Current_LSB = max_current_a / 32768
Cal         = trunc(0.04096 / (Current_LSB × shunt_ohms))
Power_LSB   = 20 × Current_LSB
```

The driver writes `Cal` to the chip, then recomputes the LSB from the rounded value so the conversions stay exact.

### Averaging (noise reduction)

Set `shunt_adc` / `bus_adc` to `INA219_ADC_12BIT_2S` … `INA219_ADC_12BIT_128S` to average 2 to 128 samples per reading. The conversion time rises from 532 µs to 68 ms.

## API reference

| Function | Description |
|----------|-------------|
| `ina219_init(bus, &cfg, &handle)` | Add the device to the bus, reset it, then write the calibration and configuration |
| `ina219_deinit(handle)` | Power the chip down and free the handle |
| `ina219_read(handle, &reading)` | Read all four values. In triggered mode it starts a conversion and waits for it. |
| `ina219_get_bus_voltage_mv(handle, &mv)` | Bus voltage only |
| `ina219_get_shunt_voltage_mv(handle, &mv)` | Shunt voltage only (signed) |
| `ina219_get_current_ma(handle, &ma)` | Current only (signed) |
| `ina219_get_power_mw(handle, &mw)` | Power only |
| `ina219_set_mode(handle, mode)` | Switch mode (continuous / triggered / power-down) |
| `ina219_read_reg` / `ina219_write_reg` | Raw 16-bit register access |

`ina219_reading_t`:

| Field              | Unit | Notes |
|--------------------|------|-------|
| `bus_voltage_mv`   | mV   | VIN- relative to GND, 4 mV resolution |
| `shunt_voltage_mv` | mV   | Signed, 10 µV resolution |
| `current_ma`       | mA   | Signed |
| `power_mw`         | mW   | Always positive |
| `overflow`         | bool | `true` means current and power are invalid. Increase `gain` or `max_current_a`. |

The individual `ina219_get_*` functions return the latest result and do **not** start a conversion. In triggered mode, call `ina219_read()` instead.

## Troubleshooting

| Symptom | Fix |
|---------|-----|
| `INA219 not responding at 0x40` | Check the wiring and the address (A0/A1). Use 7-bit addresses: `0x40`, not `0x80`. |
| Current always 0 | Make sure the load is wired in series through `VIN+` → `VIN-` |
| `overflow = true` | The shunt voltage is above the gain range. Choose a larger `gain`. |
| Readings are noisy | Use `INA219_ADC_12BIT_16S` or more averaging |
| Bus voltage stuck around 0 | The INA219 GND is not connected to the load GND |

## References

- [INA219 datasheet (TI)](https://www.ti.com/lit/ds/symlink/ina219.pdf)
- [ESP-IDF I2C master driver](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/peripherals/i2c.html)
