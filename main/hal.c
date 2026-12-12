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

#ifdef CONIG_BALANCER_IMU_MPU6050
void config_mpu(mpu6050_dev_t *dev1,mpu6050_dev_t *dev2)
{
   
    ESP_LOGI(TAG, "Configuration du gyro 1") ;
    ESP_ERROR_CHECK(mpu6050_init_desc(dev1, ADDR, I2C_NUM_0, 21, 22));
    while (1)
    {
        //ESP_LOGI(TAG, "avant i2c_dev_probe") ;
        esp_err_t res = i2c_dev_probe(&dev1->i2c_dev, I2C_DEV_WRITE);
        //ESP_LOGI(TAG, "après i2c_dev_probe") ;
        if (res == ESP_OK)
        {
            ESP_LOGI(TAG, "Found MPU6050 device 1");
            break;
        }
        ESP_LOGE(TAG, "MPU6050 1 not found");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    //ESP_LOGI(TAG, "Avant mpu6050_init") ;
    ESP_ERROR_CHECK(mpu6050_init(dev1));
    //ESP_LOGI(TAG, "Après mpu6050_init") ;

    ESP_ERROR_CHECK(mpu6050_set_rate(dev1, RATE)); // Set sample rate to 1 kHz.
    ESP_ERROR_CHECK(mpu6050_set_dlpf_mode(dev1, DLPF));
    ESP_ERROR_CHECK(mpu6050_set_full_scale_gyro_range(dev1, MPU6050_GYRO_RANGE_250));
    ESP_ERROR_CHECK(mpu6050_set_full_scale_accel_range(dev1, MPU6050_ACCEL_RANGE_2)) ;
    mpu6050_set_dhpf_mode(dev1,HIGH_PASS_FILTER) ;
    vTaskDelay(100 / portTICK_PERIOD_MS);
    //ESP_ERROR_CHECK(mpu6050_set_full_scale_accel_range(&dev, MPU6050_ACCEL_RANGE_2)) ;
    vTaskDelay(100 / portTICK_PERIOD_MS);
    //ESP_LOGI(TAG, "Avant mpu6050_set_interrupt_mode") ;
    ESP_ERROR_CHECK(mpu6050_set_interrupt_mode(dev1,MPU6050_INT_LEVEL_HIGH)) ;
    ESP_ERROR_CHECK(mpu6050_set_interrupt_drive(dev1,MPU6050_INT_PUSH_PULL)) ;
    ESP_ERROR_CHECK(mpu6050_set_interrupt_latch(dev1,MPU6050_INT_LATCH_PULSE)) ;
    ESP_ERROR_CHECK(mpu6050_set_interrupt_latch_clear(dev1,1)) ;
    ESP_ERROR_CHECK(mpu6050_set_int_enabled(dev1,0x01)) ;
    //ESP_LOGI(TAG, "Après mpu6050_get_interrupt_latch_clear") ;

#ifdef GYRO2
    ESP_LOGI(TAG, "Configuration du gyro 2") ;
    ESP_ERROR_CHECK(mpu6050_init_desc(dev2, ADDR, I2C_NUM_1, 25, 26));
    while (1)
    {
        //ESP_LOGI(TAG, "avant i2c_dev_probe") ;
        esp_err_t res = i2c_dev_probe(&dev2->i2c_dev, I2C_DEV_WRITE);
        //ESP_LOGI(TAG, "après i2c_dev_probe") ;
        if (res == ESP_OK)
        {
            ESP_LOGI(TAG, "Found MPU6050 device 2");
            break;
        }
        ESP_LOGE(TAG, "MPU6050 2 not found");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    //ESP_LOGI(TAG, "Avant mpu6050_init") ;
    ESP_ERROR_CHECK(mpu6050_init(dev2));
    //ESP_LOGI(TAG, "Après mpu6050_init") ;
    ESP_ERROR_CHECK(mpu6050_set_rate(dev2, RATE)); // Set sample rate to 1 kHz.
    ESP_ERROR_CHECK(mpu6050_set_dlpf_mode(dev2, DLPF));
    ESP_ERROR_CHECK(mpu6050_set_full_scale_gyro_range(dev2, MPU6050_GYRO_RANGE_250)) ;
    ESP_ERROR_CHECK(mpu6050_set_full_scale_accel_range(dev2, MPU6050_ACCEL_RANGE_2)) ;
    mpu6050_set_dhpf_mode(dev2,HIGH_PASS_FILTER) ;
    vTaskDelay(100 / portTICK_PERIOD_MS);
    //ESP_ERROR_CHECK(mpu6050_set_full_scale_accel_range(dev, MPU6050_ACCEL_RANGE_2)) ;
    vTaskDelay(100 / portTICK_PERIOD_MS);
    //ESP_LOGI(TAG, "Avant mpu6050_set_interrupt_mode") ;
    ESP_ERROR_CHECK(mpu6050_set_interrupt_mode(dev2,MPU6050_INT_LEVEL_HIGH)) ;
    ESP_ERROR_CHECK(mpu6050_set_interrupt_drive(dev2,MPU6050_INT_PUSH_PULL)) ;
    ESP_ERROR_CHECK(mpu6050_set_interrupt_latch(dev2,MPU6050_INT_LATCH_PULSE)) ;
    ESP_ERROR_CHECK(mpu6050_set_interrupt_latch_clear(dev2,1)) ;
    ESP_ERROR_CHECK(mpu6050_set_int_enabled(dev2,0x01)) ;
    //ESP_LOGI(TAG, "Après mpu6050_get_interrupt_latch_clear") ;
#endif

    vTaskDelay(100 / portTICK_PERIOD_MS);

}
#endif

#ifdef CONFIG_BALANCER_IMU_BMI088
void config_imu(bmi088_esp32_t *imu1,bmi088_esp32_t *imu2)
{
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

    //bmi088_esp32_t imu1, imu2;
    ESP_ERROR_CHECK(bmi088_esp32_init(imu1, SPI2_HOST, CS_ACC_1));
    ESP_ERROR_CHECK(bmi088_esp32_init(imu2, SPI2_HOST, CS_ACC_2));

    //struct bmi08_sensor_data acc1, acc2;

}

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

    struct bmi08_sensor_data_f acc1, acc2;

    while (1) {
        if (bmi088_esp32_read_accel_g(&imu1, &acc1) == ESP_OK && bmi088_esp32_read_accel_g(&imu2, &acc2) == ESP_OK) {
            ESP_LOGI("ACCEL", "IMU1: X=%f Y=%f Z=%f ID=%d | IMU2: X=%f Y=%f Z=%f ID=%d",
                     acc1.x, acc1.y, acc1.z, imu1.dev.accel_chip_id, acc2.x, acc2.y, acc2.z, imu1.dev.accel_chip_id);
            //ESP_LOGI("ACCEL", "Range enum = 0x%02X ODR = 0x%02X BW = 0X%02X",imu1.dev.accel_cfg.range,imu1.dev.accel_cfg.odr,imu1.dev.accel_cfg.bw) ;
            //ESP_LOGI("ACCEL", "Range enum = 0x%02X ODR = 0x%02X BW = 0X%02X",imu2.dev.accel_cfg.range,imu2.dev.accel_cfg.odr,imu2.dev.accel_cfg.bw) ;
            //ESP_LOGI("ACCEL", "IMU1: X=%d Y=%d Z=%d",
            //        acc1.x, acc1.y, acc1.z);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
#endif


