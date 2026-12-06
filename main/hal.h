#ifndef _HAL_H_
#define _HAL_H_

#include "../components/BMI088/bmi088_esp32.h"

void read_bmi088(void) ;
void config_mpu(mpu6050_dev_t *dev1,mpu6050_dev_t *dev2) ;
void config_imu(bmi088_esp32_t *imu1,bmi088_esp32_t *imu2) ;

#endif