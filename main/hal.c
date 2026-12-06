#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "../components/BMI088/bmi088_esp32.h"

#define PIN_MISO CONFIG_BALANCER_SPI_MISO
#define PIN_MOSI CONFIG_BALANCER_SPI_MOSI
#define PIN_CLK  CONFIG_BALANCER_SPI_CLK

#define CS_ACC_1 CONFIG_BALANCER_SPI_CS1
#define CS_ACC_2 CONFIG_BALANCER_SPI_CS2

void read_bmi088(void) {
    // Verrouiller les deux CS à l'état haut avant toute transaction SPI
    const int cs_pins[] = {CS_ACC_1, CS_ACC_2};
    for (int i = 0; i < 2; i++) {
        gpio_reset_pin(cs_pins[i]);
        gpio_set_direction(cs_pins[i], GPIO_MODE_OUTPUT);
        gpio_set_level(cs_pins[i], 1);
    }

    spi_bus_config_t buscfg = {
        .miso_io_num = PIN_MISO,
        .mosi_io_num = PIN_MOSI,
        .sclk_io_num = PIN_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 64,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));

    bmi088_esp32_t imu1, imu2;
    ESP_ERROR_CHECK(bmi088_esp32_init(&imu1, SPI2_HOST, CS_ACC_1));
    ESP_ERROR_CHECK(bmi088_esp32_init(&imu2, SPI2_HOST, CS_ACC_2));

    struct bmi08_sensor_data acc1, acc2;

    while (1) {
        if (bmi088_esp32_read_accel(&imu1, &acc1) == ESP_OK && bmi088_esp32_read_accel(&imu2, &acc2) == ESP_OK) {
            ESP_LOGI("ACCEL", "IMU1: X=%d Y=%d Z=%d | IMU2: X=%d Y=%d Z=%d",
                     acc1.x, acc1.y, acc1.z, acc2.x, acc2.y, acc2.z);
            //ESP_LOGI("ACCEL", "IMU1: X=%d Y=%d Z=%d",
            //        acc1.x, acc1.y, acc1.z);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
