idf_component_register(SRCS "main.c" "app_lcd.c" "xl9555.c" "i2c_bus.c" "qmi8658.c" "imu_plot.c" "fire_engine.c"
                    INCLUDE_DIRS "."
                    REQUIRES esp_lcd driver esp_driver_i2c esp_timer)
