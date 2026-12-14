idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES ina219 esp_driver_i2c)
