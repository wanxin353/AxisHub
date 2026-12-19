idf_component_register(SRCS "panel.c" "arm_bus.c" "arm_ai.c" "arm_config.c" "arm_kinematics.c" INCLUDE_DIRS "." PRIV_REQUIRES esp_lcd esp_driver_spi esp_driver_gpio esp_driver_i2c esp_driver_uart esp_driver_i2s esp_timer esp_driver_usb_serial_jtag json nvs_flash)



