#pragma once

#include "driver/spi_master.h"
#include "bmi08x.h"

typedef struct {
    spi_device_handle_t acc_spi;
    struct bmi08_dev dev;
} bmi088_esp32_t;

esp_err_t bmi088_esp32_init(bmi088_esp32_t *imu, spi_host_device_t host, int cs_acc_pin);
esp_err_t bmi088_esp32_read_accel(bmi088_esp32_t *imu, struct bmi08_sensor_data *acc);
esp_err_t bmi088_esp32_read_accel_g(bmi088_esp32_t *imu, struct bmi08_sensor_data_f *acc);
