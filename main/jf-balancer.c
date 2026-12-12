/* Blink Example

   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/
#include <stdio.h>
#include "jf-balancer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include <mpu6050.h>
#include "esp_timer.h"
#include "esp_task_wdt.h"
#include "math.h"
#include "esp_dsp.h"
#include "driver/uart.h"
#include "servo.h"
#include "hardware.h"
#include "filtres.h"
#include "uart_console.h"
#include <complex.h>
#include "calibration.h"
#include "driver/gptimer.h"
#include "hal.h"
#include "../components/BMI088/bmi088_esp32.h"


#define IMU1_INT_PIN CONFIG_BALANCER_ISR1
#define IMU2_INT_PIN CONFIG_BALANCER_ISR2
#define LASER_INT_PIN CONFIG_BALANCER_LASER_PIN
#define LED_PIN CONFIG_BALANCER_STROBE_PIN

//#define SAMPLES 64
#define RPM_ERROR 30
#define STABILIZATION_TIME 7000

#define MAX_TOURS 100

#define GYRO2 1

#define EVT_START1  (1 << 0)

#ifdef CONFIG_BALANCER_IMU_BMI088
bmi088_esp32_t imu1, imu2;
#endif
#ifdef CONIG_BALANCER_IMU_MPU6050
mpu6050_dev_t dev1 = { 0 };
mpu6050_dev_t dev2 = { 0 };
#endif

servo_t esc ;
uint32_t RPM ;
uint32_t ppm ;
_param_t param = {
    .bearings_distance = 94.0f,
    .plane_1_mm = -10.0f ,
    .plane_2_mm = 15.0f ,
    .nb_tour_mesure = 50,
    //.distance_plan_mm = 100,
    .rayon_test_A_mm = 35,
    .rayon_test_B_mm = 20,
    .nb_echantillons = 1024,
    .rpm_mesure = 2500,
    .rayon_correction_A_mm = 35,
    .rayon_correction_B_mm = 20,
    .angle_dephasage = 0
};

bool rpm_rdy ;
static volatile bool mesure_encours = false, mesure_encours2 = false ;
bool START_MESURE =false ;
bool stabilisation_en_cours = false ;
uint16_t mesure ;

//float data_x1[2*SAMPLES] ;
//float data_y1[2*SAMPLES] ;
//float data_x2[2*SAMPLES] ;
//float data_y2[2*SAMPLES] ;

//data_mpu_t raw_data1[SAMPLES] ;
//data_mpu_t raw_data2[SAMPLES] ;

data_mpu_t *raw_data1  = NULL ;
data_mpu_t *raw_data2  = NULL ;

data_output_t data_output[5] ;

TaskHandle_t read_accel ;
TaskHandle_t read_accel2 ;
TaskHandle_t regul_rpm ;

gptimer_handle_t start_led_timer = NULL;
gptimer_handle_t led_timer = NULL;


extern cplx last_V1, last_V2;
extern uint16_t rayon_correction_A ;
extern uint16_t rayon_correction_B ;
extern calibration_data_t calibration;

static EventGroupHandle_t acq_evt;

bool is_first = 1 ;
//static volatile uint64_t start_time ;
//static volatile uint64_t start_time2 ;
static volatile uint32_t freq_laser ;
static volatile uint64_t period ;
static volatile uint32_t laser_rpm ;

static volatile uint32_t laser_timestamp[MAX_TOURS] ;

uint32_t nb_sample = 0, nb_sample2 = 0 ;
//bool get_data = 0 ;


static const char *TAG = "B";

mpu6050_acceleration_t accel = { 0 };
mpu6050_acceleration_t accel2 = { 0 };

static volatile uint64_t current_time ;
static volatile uint64_t current_time2 ;
uint64_t laser_isr_last ;

static volatile uint64_t laser_first = 0, laser_last = 0 ;
static volatile int32_t laser_count = 10 ;
static volatile uint16_t angle_dephasage ;

balourd_t balourd_A,balourd_B ;

static void IRAM_ATTR imu_1_isr(void* arg)
{
    BaseType_t woken = pdFALSE;
    current_time = esp_timer_get_time() ;
    if(current_time > laser_first + 2000)
    {
        if(mesure_encours == true)
        {
            raw_data1[nb_sample].time = current_time - laser_first - 2000; //on retire le delai du filtre
            vTaskNotifyGiveFromISR(read_accel, &woken);
            portYIELD_FROM_ISR(woken);
            
        }
    }
    //xEventGroupSetBitsFromISR(data_rdy, EVT_ACQ_DONE, &woken);
    //if (woken) portYIELD_FROM_ISR();
}

static void IRAM_ATTR imu_2_isr(void* arg)
{
    BaseType_t woken = pdFALSE;
    current_time2 = esp_timer_get_time() ;
    if(current_time2 > laser_first + 2000)
    {
        if(mesure_encours2 == true)
        {
            raw_data2[nb_sample2].time = current_time2 - laser_first - 2000 ; //on retire le delai du filtre
            vTaskNotifyGiveFromISR(read_accel2, &woken);
            portYIELD_FROM_ISR(woken);
        }
    }
    //xEventGroupSetBitsFromISR(data_rdy, EVT_ACQ_DONE2, &woken);
    //if (woken) portYIELD_FROM_ISR();
}

//static uint64_t ts1[SAMPLES], ts2[SAMPLES];
//static volatile uint32_t nb_isr1, nb_isr2;

static void IRAM_ATTR laser_isr(void *arg)
{
    uint64_t now = esp_timer_get_time();
    uint64_t delay ;

    //gpio_set_level(LED_PIN,1) ;
    //gptimer_set_raw_count(led_timer, 0); 
    //gptimer_start(led_timer); 

    if (laser_count == 0)
    {
        laser_first = now;
        nb_sample = 0 ;
        nb_sample2 = 0 ;
        mesure_encours = mesure_encours2 = true ;
    }
    period = now - laser_isr_last ;
    if(period > 0) freq_laser = 1000000 / period ;
    laser_rpm = freq_laser * 60 ;
    laser_isr_last  = now;
    // Dephasage du strobe
    delay = period / 360 * angle_dephasage ;
    gptimer_set_raw_count(start_led_timer, delay); 
    gptimer_start(start_led_timer);

    if(mesure_encours == true || mesure_encours2 == true)
    {
        if(laser_count < MAX_TOURS)
            laser_timestamp[laser_count] = now - laser_first  ;
        laser_count++;
        laser_last = now;
        if(laser_count > param.nb_tour_mesure)
            mesure_encours = mesure_encours2 = false ;
    }

}

static bool IRAM_ATTR led_timer_isr_callback(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *user_ctx)
{
    gpio_set_level(LED_PIN,0) ;
    gptimer_stop(timer);
    return false; 
}

static bool IRAM_ATTR start_led_timer_isr_callback(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *user_ctx)
{
    gpio_set_level(LED_PIN,1) ;
    gptimer_stop(timer);
    gptimer_set_raw_count(led_timer, 0); 
    gptimer_start(led_timer); 
    return false; 
}

void mesure_a_vide(void)
{
    printf("\nMesures à vide\n");
    //vTaskResume(read_accel);
    //vTaskResume(read_accel2);
    laser_count = 0 ;
    uint64_t now = esp_timer_get_time();
    laser_first = now ;
    START_MESURE = true ;
    nb_sample = nb_sample2 = 0;
    //nb_isr1 = nb_isr2 = 0;
    mesure_encours = mesure_encours2 = true; 
    //xEventGroupSetBits(acq_evt, EVT_START1);
    // Mettre votre flag de capture à true ou appeler votre routine de mesure ici
    //vTaskDelay(pdMS_TO_TICKS(1000)); 
    while(mesure_encours || mesure_encours2) 
    {
        if(nb_sample >= SAMPLES) mesure_encours = false ;
        if(nb_sample2 >= SAMPLES) mesure_encours2 = false ;
        //printf(".") ;
        vTaskDelay(pdMS_TO_TICKS(10)) ; 
    }
    
    vTaskDelay(pdMS_TO_TICKS(100)); 
    envoyer_donnees_mesure() ;
    calcul_des_resultats() ;
}

int declencher_mesure(uint16_t c_rpm) {

    xTaskNotifyStateClear(read_accel);
    xTaskNotifyStateClear(read_accel2);
    ulTaskNotifyValueClear(read_accel, 0xFFFFFFFF);
    ulTaskNotifyValueClear(read_accel2, 0xFFFFFFFF);

    //ESP_ERROR_CHECK(gpio_intr_enable(LASER_INT_PIN)) ; 
    printf("\n[Console] Lancement de la mesure à %drpm...\n",c_rpm);
    //ESP_ERROR_CHECK(servo_set_pulse_us(&esc,1000)) ;
    //RPM = 10 ;
    //vTaskDelay(pdMS_TO_TICKS(100)); 
    stabilisation_en_cours = true ;
    RPM = c_rpm ;
    vTaskDelay(pdMS_TO_TICKS(1000));
    while(!rpm_rdy) vTaskDelay(pdMS_TO_TICKS(100));
    stabilisation_en_cours = false ;
    vTaskDelay(pdMS_TO_TICKS(100));
    printf("\nRPM stabilisés à %ldrpm...\n",laser_rpm);
    //vTaskResume(read_accel);
    //vTaskResume(read_accel2);
    laser_count = 0 ;
    START_MESURE = true ;
    vTaskDelay(pdMS_TO_TICKS(100)); 
    // Mettre votre flag de capture à true ou appeler votre routine de mesure ici
    while(mesure_encours || mesure_encours2) 
    {
        //if(nb_sample >= SAMPLES) mesure_encours = false ;
        //if(nb_sample2 >= SAMPLES) mesure_encours2 = false ;
        printf(".") ;
        vTaskDelay(pdMS_TO_TICKS(10)) ; 
    }
    
    vTaskDelay(pdMS_TO_TICKS(100)); 
    envoyer_donnees_mesure() ;
    calcul_des_resultats() ;
    return true ;
    //ESP_ERROR_CHECK(gpio_intr_enable(IMU1_INT_PIN)) ;
    //ESP_ERROR_CHECK(gpio_intr_enable(IMU2_INT_PIN)) ;

}

void envoyer_donnees_mesure(void) {
    calcul_des_angles(raw_data1,nb_sample) ;
    calcul_des_angles(raw_data2,nb_sample2) ;
    printf("\n[Console] Envoi des donnees de l'accelero...\n");

    printf("###ACCEL1-%d\n",mesure+1) ;
    printf("t;Y\n") ;
    for(int j=0;j<nb_sample;j++)
    {
        //printf("%lld;%f;%f\n",raw_data1[j].time,raw_data1[j].gyroy,raw_data1[j].angle*180/M_PI) ;
        printf("%lld;%f\n",raw_data1[j].time,raw_data1[j].gyroy) ;
        if (j % 50 == 0) {
            vTaskDelay(1); // Rend la main au planificateur FreeRTOS
        }
    }
    printf("###\n") ;
    printf("%ld mesures\n",nb_sample) ;

    printf("###ACCEL2-%d\n",mesure+1) ;
    printf("t;Y\n") ;
    for(int j=0;j<nb_sample2;j++)
    {
        //printf("%lld;%f;%f\n",raw_data2[j].time,raw_data2[j].gyroy,raw_data2[j].angle*180/M_PI) ;
        printf("%lld;%f\n",raw_data2[j].time,raw_data2[j].gyroy) ;
        if (j % 50 == 0) {
            vTaskDelay(1); // Rend la main au planificateur FreeRTOS
        }
    }
    printf("###\n") ;
    printf("%ld mesures\n",nb_sample2) ;
}

void lancer_les_mesure(void)
{
    uint16_t rpms[] = {2500,3000,3500} ;
    angle_dephasage = param.angle_dephasage ;
    mesure = 0 ;
    //printf("###sample=%d###\n",SAMPLES);
    while(mesure < 3)
    {
        declencher_mesure(rpms[mesure]);//param.rpm_mesure) ;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    RPM = 0 ;
}



void task_lecture_accel2()
{
    float accely ;
    struct bmi08_sensor_data_f acc2 ;
    uint64_t decalage ;
    gpio_config_t io_conf_imu_2_isr = {
        .pin_bit_mask = (1ULL << IMU2_INT_PIN), // Sélection de la broche
        .mode = GPIO_MODE_INPUT,                   // Mode Entrée
        .pull_up_en = GPIO_PULLUP_ENABLE,          // Active la résistance de Pull-up interne
        .pull_down_en = GPIO_PULLDOWN_DISABLE,      // Désactive la résistance de Pull-down
        .intr_type = GPIO_INTR_POSEDGE             // Déclenchement sur Flanc Descendant (Falling Edge)
    };
    ESP_LOGI(TAG, "Config GPIO %d",IMU2_INT_PIN) ;
    ESP_ERROR_CHECK(gpio_config(&io_conf_imu_2_isr));

    ESP_ERROR_CHECK(gpio_isr_handler_add(IMU2_INT_PIN, imu_2_isr, (void*) IMU2_INT_PIN));
    ESP_ERROR_CHECK(gpio_intr_enable(IMU2_INT_PIN)) ;
    
    ESP_LOGI(TAG, "Accel 2 TASK OK") ;
    while(1) {
        //xEventGroupWaitBits(acq_evt, EVT_START1, pdTRUE, pdFALSE, portMAX_DELAY);
        //while(nb_sample2 < SAMPLES){
           /* ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            ESP_ERROR_CHECK(mpu6050_get_acceleration(&dev2, &accel2));
            raw_data2[nb_sample2].gyroy = accel2.y ;
            raw_data2[nb_sample2].time = (float)current_time2 - (float)laser_first ; 
            nb_sample2++ ;*/
            ulTaskNotifyTake(pdFALSE, portMAX_DELAY);   // pdFALSE : une notification = un échantillon
            //ESP_ERROR_CHECK(mpu6050_get_acceleration(&dev2, &accel2));
            if(mesure_encours2)
            {
                gpio_intr_disable(IMU2_INT_PIN) ;
                #ifdef CONIG_BALANCER_IMU_MPU6050
                ESP_ERROR_CHECK(mpu6050_get_acceleration_axis(&dev2,MPU6050_Y_AXIS, &accely)) ;
                raw_data2[nb_sample2].gyroy = -accely;
                #endif
                #ifdef CONFIG_BALANCER_IMU_BMI088
                ESP_ERROR_CHECK(bmi088_esp32_read_accel_g(&imu2, &acc2)) ;
                raw_data2[nb_sample2].gyroy = acc2.x ;
                #endif
                
                //raw_data2[nb_sample2].time = current_time2 - laser_first ;
                if (++nb_sample2 >= SAMPLES) mesure_encours2 = false;
                gpio_intr_enable(IMU2_INT_PIN) ;
            }

        //}   
        //mesure_encours2 = false ; 
        //printf("Fin de l'acquisition MPU2\n") ;
    }
}

void task_lecture_accel1()
{
    float accely ;
    struct bmi08_sensor_data_f acc1 ;
    uint64_t decalage = 0 ;
    gpio_config_t io_conf_imu_1_isr = {
        .pin_bit_mask = (1ULL << IMU1_INT_PIN), // Sélection de la broche
        .mode = GPIO_MODE_INPUT,                   // Mode Entrée
        .pull_up_en = GPIO_PULLUP_ENABLE,          // Active la résistance de Pull-up interne
        .pull_down_en = GPIO_PULLDOWN_DISABLE,      // Désactive la résistance de Pull-down
        .intr_type = GPIO_INTR_POSEDGE             // Déclenchement sur Flanc Descendant (Falling Edge)
    };
    ESP_LOGI(TAG, "Config GPIO %d",IMU1_INT_PIN) ;
    ESP_ERROR_CHECK(gpio_config(&io_conf_imu_1_isr));

    ESP_LOGI(TAG, "Config handler mpu") ;
    ESP_ERROR_CHECK(gpio_isr_handler_add(IMU1_INT_PIN, imu_1_isr, (void*) IMU1_INT_PIN));
    ESP_ERROR_CHECK(gpio_intr_enable(IMU1_INT_PIN)) ;

    ESP_LOGI(TAG, "Accel 1 TASK OK") ;
    while(1) {
        //xEventGroupWaitBits(acq_evt, EVT_START1, pdTRUE, pdFALSE, portMAX_DELAY);
        //while(nb_sample < SAMPLES){
            /*ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            ESP_ERROR_CHECK(mpu6050_get_acceleration(&dev1, &accel));

            raw_data1[nb_sample].gyroy = -accel.y ;
            raw_data1[nb_sample].time = (float)current_time - (float)laser_first ; 
            //printf("%.0f;%f\n",raw_data1[nb_sample].time,raw_data1[nb_sample].gyroy) ;
            #ifndef GYRO2
                nb_sample2 = nb_sample ;
                raw_data2[nb_sample].time = (float)current_time - (float)start_time ;
                raw_data2[nb_sample].gyroy = accel.y / 10 ;
                nb_sample2++ ;
            #endif
            nb_sample++ ;*/
            ulTaskNotifyTake(pdFALSE, portMAX_DELAY);   // pdFALSE : une notification = un échantillon
            //ESP_ERROR_CHECK(mpu6050_get_acceleration(&dev1, &accel));
            if(mesure_encours)
            {
                gpio_intr_disable(IMU1_INT_PIN) ;
                decalage = esp_timer_get_time() - current_time ;
                #ifdef CONIG_BALANCER_IMU_MPU6050
                ESP_ERROR_CHECK(mpu6050_get_acceleration_axis(&dev1,MPU6050_Y_AXIS, &accely)) ;
                raw_data1[nb_sample].gyroy = accely ;
                #endif
                #ifdef CONFIG_BALANCER_IMU_BMI088
                ESP_ERROR_CHECK(bmi088_esp32_read_accel_g(&imu1, &acc1)) ;
                raw_data1[nb_sample].gyroy = acc1.x ;
                #endif
                
                 
                //raw_data1[nb_sample].time = current_time - laser_first ;
                if (++nb_sample >= SAMPLES) mesure_encours = false;
                gpio_intr_enable(IMU1_INT_PIN) ;
                /*if (nb_sample % 50 == 0) {
                    ESP_LOGI(TAG,"Décalage %lldµs - %lldµs",decalage,raw_data1[nb_sample-1].time) ;
                }*/
            }
            
            //if (++nb_sample >= SAMPLES) mesure_encours = false;
        //}
        //mesure_encours = false ; 
        //printf("Fin de l'acquisition MPU1\n") ;
    }
}
void calcul_des_angles(data_mpu_t *data,uint16_t nb_mesure)
{
    uint16_t j = 0;
    uint64_t start,end ;
    uint64_t period ;
    //printf("Calcul des angles pour %d mesures\n",nb_mesure) ;
    for(int i=0;i< laser_count-1;i++) // On balai chaque top laser
    {
        //period = laser_timestamp[i+1] - laser_timestamp[i] ;
        start = laser_timestamp[i] ;
        end = laser_timestamp[i+1] ;
        period = end - start ;
        //printf("periode : %lld\n",period) ;
        while(j < nb_mesure && data[j].time < start ) //recherche du premier echantillon du timestamp
        {
            //printf("data[j].time : %lld - start : %lld\n",data[j].time,start) ;
            j++; 
        }    
        
        //printf("j : %d\n",j) ;
        while(j < nb_mesure && data[j].time < laser_timestamp[i+1])
        {
             data[j].angle = 2*M_PI * (double)(data[j].time - start) / (double)(period) ;
             //printf("j : %d - angle : %f\n",j,data[j].angle*180/M_PI) ;
             j++ ;
        }
    }
}

void preparation_fft(void)
{
    //Préparation des tableau pour la FFT
    /*printf("Préparation de la FFT 1\n") ;
    for(int i=0;i<nb_sample;i++)
    {
        data_x1[i*2]     = raw_data1[i].time ;
        data_y1[i*2]     = raw_data1[i].time ;
        //data_x1[1+2*i]   = raw_data1[i].gyrox ;
        data_y1[1+2*i]   = raw_data1[i].gyroy ;
    }
    //Préparation des tableau pour la FFT
    printf("Préparation de la FFT 2\n") ;
    for(int i=0;i<nb_sample2;i++)
    {
        data_x2[i*2]     = raw_data2[i].time ;
        data_y2[i*2]     = raw_data2[i].time ;
        //data_x2[1+2*i]   = raw_data2[i].gyrox ;
        data_y2[1+2*i]   = raw_data2[i].gyroy ;
    }
    //printf("t;X;Y;t\n") ;
    //for(int j=0;j<SAMPLES*2;j+=2)
    //{
        //printf("%.0f;%f;%f\n",data_x[j],data_x[j+1],data_y[j+1]) ;
        //printf("%.0f;%f\n",data_x[j],data_y[j+1]) ;
    //}*/
    compute_fft(raw_data1, SAMPLES);
    compute_fft(raw_data2, SAMPLES);
}

void calcul_des_resultats(void)
{
        double f_ref = 0 ;
        //double t_laser0 = 0 ;
        //static float sig[SAMPLES] ;
        //static uint32_t tus[SAMPLES] ;
        float angle_corrige, amp_corrigee ;
        
        float dtmax = 0;
        float dtmax2 = 0;

        for (int i = 1; i < nb_sample; i++) {
            float d = fabsf(raw_data1[i].time - raw_data1[i-1].time - 625.0f);
            if (d > dtmax) dtmax = d;
        }
        printf("plan A : ecart max a 625 µs = %.0f us\n", dtmax);

        for (int i = 1; i < nb_sample2; i++) {
            float d = fabsf(raw_data2[i].time - raw_data2[i-1].time - 625.0f);
            if (d > dtmax2) dtmax2 = d;
        }
        printf("plan B : ecart max a 625 µs = %.0f us\n", dtmax2);
        
        /*********Lockin MPU 1 *********************/
        /*for (int i = 0; i < nb_sample; i++) {
            tus[i] = raw_data1[i].time;
            sig[i] = raw_data1[i].gyroy;      // ou gyrox, etc.
        }*/
        
        printf("laser count = %ld\n",laser_count) ;
        f_ref = (laser_count - 1) * 1e6 / (double)(laser_last - laser_first);
        //t_laser0 = ((double)((int64_t)laser_first - (int64_t)laser_first)) * 1e-6; // en s, base de temps des échantillons

        lockin_result_t r = lockin_angle(raw_data1,nb_sample) ;
        //lockin_result_t r = lockin(tus, sig, nb_sample, f_ref, t_laser0); 
        angle_corrige = obtenir_angle_corrige1(r.phase_deg,f_ref) ;
        amp_corrigee = r.amp ; //obtenir_amplitude_corrige1(r.amp,f_ref) ;

        // après le lockin MPU1
        last_V1 = r.X + I * r.Y;
        // après le lockin MPU2
        
        /*data_output[mesure].f_ref = f_ref ;
        data_output[mesure].amplitude = amp_corrigee ; //r.amp ;
        data_output[mesure].phase = r.phase_deg ;
        data_output[mesure].deg = r.n_used ; 
        data_output[mesure].angle = angle_corrige ;*/
        //printf("Laser count : %ld | f_ref = %.2f Hz | amplitude = %.4f | phase = %.1f deg (n=%d) | angle : %.1f\n",laser_count,f_ref, r.amp, r.phase_deg, r.n_used,angle_corrige);
        
        printf("###LOCKIN1-%d\n",mesure+1) ;
        printf("%f;%f;%f;%f;%d;%f\n",f_ref,r.amp,amp_corrigee,r.phase_deg,r.n_used,angle_corrige) ;
        printf("###\n") ;
         /*********Lockin MPU 2 *********************/
        /*for (int i = 0; i < nb_sample2; i++) {
            tus[i] = raw_data2[i].time;
            sig[i] = raw_data2[i].gyroy;      // ou gyrox, etc.
        }*/

        printf("laser count = %ld\n",laser_count) ;
        f_ref = (laser_count - 1) * 1e6 / (double)(laser_last - laser_first);
        //t_laser0 = ((double)((int64_t)laser_first - (int64_t)laser_first)) * 1e-6; // en s, base de temps des échantillons    
        r = lockin_angle(raw_data2,nb_sample) ;
        //r = lockin(tus, sig, nb_sample2, f_ref, t_laser0); 
        angle_corrige = obtenir_angle_corrige2(r.phase_deg,f_ref) ;
        amp_corrigee = r.amp ; //obtenir_amplitude_corrige2(r.amp,f_ref) ;

        last_V2 = r.X + I * r.Y;

        printf("###LOCKIN2-%d\n",mesure+1) ;
        printf("%f;%f;%f;%f;%d;%f\n",f_ref,r.amp,amp_corrigee,r.phase_deg,r.n_used,angle_corrige) ;
        printf("###\n") ;

        /******* Fin de l'envoi des données *******/
        mesure++;
}

void task_regul_rpm()
{
    ppm = 1000 ;
    uint16_t rpm_ok = 0 ;
    bool start_ppm = true ;
    
    ESP_ERROR_CHECK(servo_set_pulse_us(&esc,ppm)) ;
    while(1)
    {
        rpm_rdy = false ;
        if(RPM > 500)
        {
            if(start_ppm)
            {
                start_ppm = false ;
                ESP_ERROR_CHECK(servo_set_pulse_us(&esc,1000)) ;
                vTaskDelay(2000 / portTICK_PERIOD_MS); 
            }
            if(laser_rpm < (RPM - RPM_ERROR) || laser_rpm > (RPM + RPM_ERROR))
            {
                if(laser_rpm < RPM)
                {
                    if(ppm < SERVO_MAX_US)
                        ppm += 1 ;
                }
                else
                {
                    //if(ppm > SERVO_MIN_US)
                        ppm -= 1 ;
                }
                ESP_ERROR_CHECK(servo_set_pulse_us(&esc,ppm)) ;
                if(rpm_ok > 0)
                    rpm_ok-- ;
            } else {
                if(rpm_ok < 51)
                    rpm_ok++ ;
            }
            //ESP_ERROR_CHECK(servo_set_pulse_us(&esc,ppm)) ;    
        }else{
            ppm = 1000 ;
            rpm_ok = 0 ;
            //bool start = true ;
            ESP_ERROR_CHECK(servo_set_pulse_us(&esc,0)) ;
            //vTaskDelay(50 / portTICK_PERIOD_MS); 
        }
        if(rpm_ok > 50)
            rpm_rdy = true ;
        else
            rpm_rdy = false ;
        vTaskDelay(60 / portTICK_PERIOD_MS); 
    }
    if((esp_timer_get_time() - laser_last) > 10000000)
        laser_rpm = 0 ;
}

#ifdef CONIG_BALANCER_IMU_MPU6050
void task(void *ignore)
{
    i2c_dev_t dev = { 0 };
    dev.port = I2C_NUM_1 ;
    dev.sda_pin = CONFIG_BALANCER_I2C_SDA ;
    dev.scl_pin = CONFIG_BALANCER_I2C_SCL ;
    dev.cfg.sda_io_num = CONFIG_BALANCER_I2C_SDA ;//21 ;
    dev.cfg.scl_io_num = CONFIG_BALANCER_I2C_SCL; //22 ;
    dev.cfg.sda_pullup_en = GPIO_PULLUP_ENABLE ;
    dev.cfg.scl_pullup_en = GPIO_PULLUP_ENABLE ;

#if HELPER_TARGET_IS_ESP32
    dev.cfg.master.clk_speed = 400000; // 100kHz
#endif
    while (1)
    {
        esp_err_t res;
        printf("     0  1  2  3  4  5  6  7  8  9  a  b  c  d  e  f\n");
        printf("00:         ");
        for (uint8_t addr = 3; addr < 0x78; addr++)
        {
            if (addr % 16 == 0)
                printf("\n%.2x:", addr);

            dev.addr = addr;
            res = i2c_dev_probe(&dev, I2C_DEV_WRITE);

            if (res == 0)
                printf(" %.2x", addr);
            else
                printf(" --");
        }
        printf("\n\n");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
#endif

void init_led_timer(void)
{
    // 2. Base de temps à 1 MHz (1 tick = 1 microseconde)
    gptimer_config_t timer_config = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000, 
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&timer_config, &led_timer));

    // 3. Liaison de l'interruption
    gptimer_event_callbacks_t cbs = {
        .on_alarm = led_timer_isr_callback,
    };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(led_timer, &cbs, NULL));

    // 4. Configuration de l'alarme à 100 µs (One-Shot)
    gptimer_alarm_config_t alarm_config = {
        .alarm_count = 300,             // 100 ticks = 100 microsecondes
        .reload_count = 0,
        .flags = {
            .auto_reload_on_alarm = false, //FALSE = Mode One-Shot (s'arrête après le déclenchement)
        },
    };
    ESP_ERROR_CHECK(gptimer_set_alarm_action(led_timer, &alarm_config));

    // 5. On prépare le timer (il est prêt, mais il attend l'ordre de démarrer)
    ESP_ERROR_CHECK(gptimer_enable(led_timer));
    angle_dephasage = param.angle_dephasage ;
}


void init_start_led_timer(void)
{
    ESP_LOGI(TAG, "Timer de déphasage strobe") ;
    // 2. Base de temps à 1 MHz (1 tick = 1 microseconde)
    gptimer_config_t timer_config = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_DOWN,
        .resolution_hz = 1000000, 
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&timer_config, &start_led_timer));

    // 3. Liaison de l'interruption
    gptimer_event_callbacks_t cbs = {
        .on_alarm = start_led_timer_isr_callback,
    };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(start_led_timer, &cbs, NULL));

    // 4. Configuration de l'alarme à 100 µs (One-Shot)
    gptimer_alarm_config_t alarm_config = {
        .alarm_count = 0,             // 1 ticks = 1 microsecondes
        .reload_count = 0,
        .flags = {
            .auto_reload_on_alarm = false, //FALSE = Mode One-Shot (s'arrête après le déclenchement)
        },
    };
    ESP_ERROR_CHECK(gptimer_set_alarm_action(start_led_timer, &alarm_config));

    // 5. On prépare le timer (il est prêt, mais il attend l'ordre de démarrer)
    ESP_ERROR_CHECK(gptimer_enable(start_led_timer));

    ESP_LOGI(TAG, "Timer de durée de strobe") ;
        // 2. Base de temps à 1 MHz (1 tick = 1 microseconde)
    gptimer_config_t timer_config2 = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000, 
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&timer_config2, &led_timer));

    // 3. Liaison de l'interruption
    gptimer_event_callbacks_t cbs2 = {
        .on_alarm = led_timer_isr_callback,
    };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(led_timer, &cbs2, NULL));

    // 4. Configuration de l'alarme à 200 µs (One-Shot)
    gptimer_alarm_config_t alarm_config2 = {
        .alarm_count = 80,             // microsecondes
        .reload_count = 0,
        .flags = {
            .auto_reload_on_alarm = false, //FALSE = Mode One-Shot (s'arrête après le déclenchement)
        },
    };
    ESP_ERROR_CHECK(gptimer_set_alarm_action(led_timer, &alarm_config2));

    // 5. On prépare le timer (il est prêt, mais il attend l'ordre de démarrer)
    ESP_ERROR_CHECK(gptimer_enable(led_timer));

    ESP_LOGI(TAG, "Adresse Timer1 : %p", start_led_timer);
    ESP_LOGI(TAG, "Adresse Timer2 : %p", led_timer);
}

void app_main(void)
{
    //data_mpu_t raw_data1[SAMPLES] ;
    //data_mpu_t raw_data2[SAMPLES] ;
    raw_data1 = (data_mpu_t*) malloc(4096 * sizeof(data_mpu_t));
    raw_data2 = (data_mpu_t*) malloc(4096 * sizeof(data_mpu_t));
    mesure_encours = false ; 
    mesure_encours2 = false ; 
    START_MESURE = false ;
    init_start_led_timer() ;
    
    //read_bmi088() ;
    #ifdef CONFIG_BALANCER_IMU_BMI088
    config_imu(&imu1,&imu2) ;
    
    #endif
    #ifdef CONFIG_BALANCER_IMU_MPU6050
    ESP_ERROR_CHECK(i2cdev_init());
    config_mpu(&dev1,&dev2) ;   
    #endif
    ESP_ERROR_CHECK(servo_init(&esc,GPIO_NUM_23,LEDC_CHANNEL_0)) ;

    acq_evt = xEventGroupCreate();
    ESP_ERROR_CHECK(gpio_install_isr_service(0)) ;
    ESP_LOGI(TAG, "Création de la tache") ;
    
  	xTaskCreatePinnedToCore(task_lecture_accel1, "Lecture accelero 1", configMINIMAL_STACK_SIZE * 8, NULL, (configMAX_PRIORITIES -1), &read_accel,1);
    xTaskCreatePinnedToCore(task_lecture_accel2, "Lecture accelero 2", configMINIMAL_STACK_SIZE * 8, NULL, (configMAX_PRIORITIES -1), &read_accel2,0);

    xTaskCreatePinnedToCore(task_regul_rpm, "Regulation RPM", configMINIMAL_STACK_SIZE * 8, NULL, (configMAX_PRIORITIES -5), &regul_rpm,0);
    
    
    /** test i2c  */
    //xTaskCreate(task, "i2c_scanner", configMINIMAL_STACK_SIZE * 3, NULL, 5, NULL);
    
    //start_time = esp_timer_get_time() ;
    /* Configure the peripheral according to the LED type */


    gpio_config_t io_conf_laser_isr = {
        .pin_bit_mask = (1ULL << LASER_INT_PIN), // Sélection de la broche
        .mode = GPIO_MODE_INPUT,                   // Mode Entrée
        .pull_up_en = GPIO_PULLUP_DISABLE,          // Active la résistance de Pull-up interne
        .pull_down_en = GPIO_PULLDOWN_DISABLE,      // Désactive la résistance de Pull-down
        .intr_type = GPIO_INTR_POSEDGE             // Déclenchement sur Flanc Descendant (Falling Edge)
    };

        gpio_config_t io_led = {
        .pin_bit_mask = (1ULL << LED_PIN), // Sélection de la broche
        .mode = GPIO_MODE_OUTPUT,                   // Mode Entrée
        .pull_up_en = GPIO_PULLUP_ENABLE,          // Active la résistance de Pull-up interne
        .pull_down_en = GPIO_PULLDOWN_DISABLE      // Désactive la résistance de Pull-down
    };

    vTaskDelay(100 / portTICK_PERIOD_MS);


    ESP_LOGI(TAG, "Config GPIO %d",LASER_INT_PIN) ;
    ESP_ERROR_CHECK(gpio_config(&io_conf_laser_isr));
    ESP_LOGI(TAG, "Config GPIO %d",LED_PIN) ;
    ESP_ERROR_CHECK(gpio_config(&io_led));
    gpio_set_level(LED_PIN,0) ;
    // 3. Installer le service d'interruption global du périphérique GPIO
    
    //gpio_intr_enable(LASER_INT_PIN) ;
    // 4. Associer notre fonction ISR à la broche spécifique



    ESP_LOGI(TAG, "Config handler laser") ;
    ESP_ERROR_CHECK(gpio_isr_handler_add(LASER_INT_PIN, laser_isr, (void*) LASER_INT_PIN)) ;
    ESP_ERROR_CHECK(gpio_intr_enable(LASER_INT_PIN)) ;

    vTaskDelay(500 / portTICK_PERIOD_MS); 
    xTaskCreate(uart_console_task, "uart_console_task", 4096, NULL, 5, NULL);
    init_calibration(&param);
    while (1) {
        if(stabilisation_en_cours)
            printf("Consigne RPM : %ld - Laser RPM : %ld - PPM : %ld\n",RPM,laser_rpm,ppm) ;
        vTaskDelay(500 / portTICK_PERIOD_MS); 
    }
}