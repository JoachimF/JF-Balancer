#include "bmi088_esp32.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_log.h"
#include <string.h>

#if defined(CONFIG_BALANCER_RANGE_3G)
    #define BALANCER_ACCEL_RANGE_G     3
    #define BALANCER_ACCEL_REG_0X41    BMI088_ACCEL_RANGE_3G
#elif defined(CONFIG_BALANCER_RANGE_6G)
    #define BALANCER_ACCEL_RANGE_G     6
    #define BALANCER_ACCEL_REG_0X41    BMI088_ACCEL_RANGE_6G
#elif defined(CONFIG_BALANCER_RANGE_12G)
    #define BALANCER_ACCEL_RANGE_G     12
    #define BALANCER_ACCEL_REG_0X41    BMI088_ACCEL_RANGE_12G
#elif defined(CONFIG_BALANCER_RANGE_24G)
    #define BALANCER_ACCEL_RANGE_G     24
    #define BALANCER_ACCEL_REG_0X41    BMI088_ACCEL_RANGE_24G
#else
    #error "Aucune plage d'accelerometre selectionnee dans menuconfig"
#endif

static const char *TAG = "BMI088_ACC";

static BMI08_INTF_RET_TYPE esp32_spi_read(uint8_t reg_addr, uint8_t *reg_data, uint32_t len, void *intf_ptr) {
    spi_device_handle_t spi = *(spi_device_handle_t *)intf_ptr;

    spi_transaction_t t = {
        .cmd = reg_addr | 0x80,
        .length = len * 8,
        .rxlength = len * 8,
        .rx_buffer = reg_data,
    };

    esp_err_t ret = spi_device_polling_transmit(spi, &t);
    return (ret == ESP_OK) ? BMI08_OK : BMI08_E_COM_FAIL;
}

static BMI08_INTF_RET_TYPE esp32_spi_write(uint8_t reg_addr, const uint8_t *reg_data, uint32_t len, void *intf_ptr) {
    spi_device_handle_t spi = *(spi_device_handle_t *)intf_ptr;

    spi_transaction_t t = {
        .cmd = reg_addr & 0x7F,
        .length = len * 8,
        .tx_buffer = reg_data,
    };

    esp_err_t ret = spi_device_polling_transmit(spi, &t);
    return (ret == ESP_OK) ? BMI08_OK : BMI08_E_COM_FAIL;
}

static void esp32_delay_us(uint32_t period, void *intf_ptr) {
    esp_rom_delay_us(period);
}

esp_err_t bmi088_esp32_init(bmi088_esp32_t *imu, spi_host_device_t host, int cs_acc_pin) {
    gpio_set_direction(cs_acc_pin, GPIO_MODE_OUTPUT);
    gpio_set_level(cs_acc_pin, 1);

    spi_device_interface_config_t devcfg_acc = {
        .command_bits = 8,
        .mode = 0,
        .clock_speed_hz = 10 * 1000 * 1000,
        .spics_io_num = cs_acc_pin,
        .queue_size = 1,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(host, &devcfg_acc, &imu->acc_spi));

    memset(&imu->dev, 0, sizeof(struct bmi08_dev));
    imu->dev.intf = BMI08_SPI_INTF;
    imu->dev.variant = BMI088_VARIANT;
    imu->dev.read = esp32_spi_read;
    imu->dev.write = esp32_spi_write;
    imu->dev.delay_us = esp32_delay_us;
    imu->dev.read_write_len = 32;
    imu->dev.dummy_byte = 1;
    imu->dev.intf_ptr_accel = &imu->acc_spi;



    // 1. Initialisation et Soft-Reset de l'accéléromètre
    int8_t rslt = bmi08a_init(&imu->dev);
    if (rslt != BMI08_OK) {
        ESP_LOGE(TAG, "Erreur init Accel (CS %d) : %d", cs_acc_pin, rslt);
        return ESP_FAIL;
    }

    bmi08a_soft_reset(&imu->dev);
    esp_rom_delay_us(60000); // 50 ms obligatoires après reset
    //vTaskDelay(60 / portTICK_PERIOD_MS); 

    // 3. Configuration de la mesure (adapté à la mesure de vibrations / équilibrage)
    imu->dev.accel_cfg.odr = BMI08_ACCEL_ODR_1600_HZ;
    imu->dev.accel_cfg.range = BALANCER_ACCEL_REG_0X41;
    imu->dev.accel_cfg.bw = BMI08_ACCEL_BW_NORMAL;
    rslt = bmi08a_set_meas_conf(&imu->dev);

    if (rslt != BMI08_OK) {
        ESP_LOGE(TAG, "Erreur config MEAS Accel (CS %d) : %d", cs_acc_pin, rslt);
        return ESP_FAIL;
    }
    rslt = bmi08a_get_meas_conf(&imu->dev) ;

    if (rslt != BMI08_OK) {
        ESP_LOGE(TAG, "Erreur config GET MEAS Accel (CS %d) : %d", cs_acc_pin, rslt);
        return ESP_FAIL;
    }
    esp_rom_delay_us(50000); // 50 ms obligatoires après reset


    // 2. Réveil de l'accéléromètre (CRITIQUE : sans ce délai, les valeurs restent figées)
    imu->dev.accel_cfg.power = BMI08_ACCEL_PM_ACTIVE;
    rslt = bmi08a_set_power_mode(&imu->dev);
    esp_rom_delay_us(50000); // 50 ms obligatoires après sortie de veille

    if (rslt != BMI08_OK) {
        ESP_LOGE(TAG, "Erreur config PWR Accel (CS %d) : %d", cs_acc_pin, rslt);
        return ESP_FAIL;
    }

    // Configuration des interruptions
    struct bmi08_accel_int_channel_cfg int_cfg = {0};

    int_cfg.int_channel = BMI08_INT_CHANNEL_1;          // Broche INT1 de l'accéléromètre
    int_cfg.int_type    = BMI08_ACCEL_INT_DATA_RDY;   // Interruption donnée valide prête

    int_cfg.int_pin_cfg.output_mode = BMI08_INT_MODE_PUSH_PULL;
    int_cfg.int_pin_cfg.lvl         = BMI08_INT_ACTIVE_HIGH;
    int_cfg.int_pin_cfg.enable_int_pin  = BMI08_ENABLE;

    rslt = bmi08a_set_int_config(&int_cfg, &imu->dev);

    if (rslt != BMI08_OK) {
        ESP_LOGE(TAG, "Erreur config INT Accel (CS %d) : %d", cs_acc_pin, rslt);
        return ESP_FAIL;
    }
    return ESP_OK;
}



esp_err_t bmi088_esp32_read_accel(bmi088_esp32_t *imu, struct bmi08_sensor_data *acc) {
    if(bmi08a_get_data(acc, &imu->dev) == BMI08_OK)
    { 
        return (ESP_OK) ;
    } else 
    {
        return (ESP_FAIL) ;
    }
}

float bmi088_raw_to_g(int16_t raw_lsb)
{
    // Equivaut a : 2^(reg_0x41 + 1) * 1.5f
    // Le decalage binaire (1 << ...) remplace avantageusement pow()
    // Accel_X_int16 / 32768 * 1000 * 2^(<0x41> + 1) * 1.5
    float range_g = (float)(1 << ((BALANCER_ACCEL_REG_0X41) + 1)) * 1.5f;

    return ((float)raw_lsb / 32768.0f) * range_g ;
}

esp_err_t bmi088_esp32_read_accel_g(bmi088_esp32_t *imu, struct bmi08_sensor_data_f *acc) {
    struct bmi08_sensor_data acc_tmp ;

    if(bmi08a_get_data(&acc_tmp, &imu->dev) == BMI08_OK)
    { 
        //Accel_Y_int16 / 32768 * 1000 * 2^(<0x41> + 1) * 1.5
        acc->x = bmi088_raw_to_g(acc_tmp.x) ;
        acc->y = bmi088_raw_to_g(acc_tmp.y) ;
        acc->z = bmi088_raw_to_g(acc_tmp.z) ;
        return (ESP_OK) ;
    } else 
    {
        return (ESP_FAIL) ;
    }
}