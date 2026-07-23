#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"    
#include "motor.h"
#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "esp_log.h"
#include "stepper_motor_encoder.h"
#include "driver/ledc.h"
#include "driver/pulse_cnt.h"

/*-------------------------------------------------------------------------------------------*/
#define STEP_MOTOR_GPIO_EN 1
#define STEP_MOTOR_SPR 200
#define STEP_MOTOR_TEETH 10
#define STEP_MOTOR_MICROSTEPPING 2

#define STEP_MOTOR_GPIO_DIR_J1 4
#define STEP_MOTOR_GPIO_STEP_J1 5
#define STEP_MOTOR_OUTPUT_TEETH_J1 100

#define STEP_MOTOR_GPIO_DIR_J2_L 14
#define STEP_MOTOR_GPIO_DIR_J2_R 7
#define STEP_MOTOR_GPIO_STEP_J2 6
#define STEP_MOTOR_OUTPUT_TEETH_J2 77

#define STEP_MOTOR_GPIO_DIR_J3 9
#define STEP_MOTOR_GPIO_STEP_J3 10
#define STEP_MOTOR_OUTPUT_TEETH_J3 61

#define STEP_MOTOR_GPIO_DIR_J4 15
#define STEP_MOTOR_GPIO_STEP_J4 16
#define STEP_MOTOR_OUTPUT_TEETH_J4 10

#define STEP_MOTOR_GPIO_DIR_J5 17
#define STEP_MOTOR_GPIO_STEP_J5 18
#define STEP_MOTOR_OUTPUT_TEETH_J5 45

#define STEP_MOTOR_RESOLUTION_HZ 1000000

#define J1_DIR_CLOCKWISE 0
#define J1_DIR_COUNTERCLOCKWISE 1
#define J2_L_DIR_CLOCKWISE 0
#define J2_L_DIR_COUNTERCLOCKWISE 1
#define J2_R_DIR_CLOCKWISE 1
#define J2_R_DIR_COUNTERCLOCKWISE 0
#define J3_DIR_CLOCKWISE 0
#define J3_DIR_COUNTERCLOCKWISE 1
#define J4_DIR_CLOCKWISE 0
#define J4_DIR_COUNTERCLOCKWISE 1
#define J5_DIR_CLOCKWISE 0
#define J5_DIR_COUNTERCLOCKWISE 1

#define UART_PORT UART_NUM_0
#define MAX_STEP_RAMP 25 
/*---------------------------------------------------------------*/
const static uint32_t uniform_speed_hz = 175;

int64_t J1_pos = 0;
int64_t J2_pos = 0; 
int64_t J3_pos = 0;
int64_t J4_pos = 0;
int64_t J5_pos = 0;

rmt_channel_handle_t motor_chan_J1 = NULL;
rmt_channel_handle_t motor_chan_J2 = NULL;
rmt_channel_handle_t motor_chan_J3 = NULL;
rmt_channel_handle_t motor_chan_J4 = NULL;
rmt_channel_handle_t motor_chan_J5 = NULL;  

rmt_encoder_handle_t uniform_encoder = NULL;
rmt_encoder_handle_t decel_encoder = NULL;
rmt_encoder_handle_t accel_encoder = NULL;

 pcnt_unit_handle_t pcnt_motor_unit_J5 = NULL;
 SemaphoreHandle_t motor_done_sem_J5 = NULL;
 pcnt_channel_handle_t pcnt_chan_J5 = NULL;

 bool pcnt_J5_running = false;

/*----------------------------------------------------------------*/

void app_main(void)
{

    //DIR pins configuration
    gpio_config_t en_dir_gpio_config = {
        .mode = GPIO_MODE_OUTPUT,
        .intr_type = GPIO_INTR_DISABLE,
        .pin_bit_mask = (1ULL << STEP_MOTOR_GPIO_EN) | (1ULL << STEP_MOTOR_GPIO_DIR_J1) | (1ULL << STEP_MOTOR_GPIO_DIR_J2_L) | (1ULL << STEP_MOTOR_GPIO_DIR_J2_R) | (1ULL << STEP_MOTOR_GPIO_DIR_J3) | (1ULL << STEP_MOTOR_GPIO_DIR_J4) | (1ULL << STEP_MOTOR_GPIO_DIR_J5),
    };
    ESP_ERROR_CHECK(gpio_config(&en_dir_gpio_config));

    //RMT channel configuration
    rmt_tx_channel_config_t motor_chan_J1_config = {
        .gpio_num = STEP_MOTOR_GPIO_STEP_J1,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = STEP_MOTOR_RESOLUTION_HZ,
        .mem_block_symbols = 48,
        .trans_queue_depth = 10,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&motor_chan_J1_config, &motor_chan_J1));
    ESP_LOGI("Motor Control", "RMT channel for J1 created successfully.");
    
    rmt_tx_channel_config_t motor_chan_J2_config = {
        .gpio_num = STEP_MOTOR_GPIO_STEP_J2,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = STEP_MOTOR_RESOLUTION_HZ,
        .mem_block_symbols = 48,
        .trans_queue_depth = 10,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&motor_chan_J2_config, &motor_chan_J2));
    ESP_LOGI("Motor Control", "RMT channel for J2 created successfully.");
    
    rmt_tx_channel_config_t motor_chan_J3_config = {
        .gpio_num = STEP_MOTOR_GPIO_STEP_J3,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = STEP_MOTOR_RESOLUTION_HZ,
        .mem_block_symbols = 48,
        .trans_queue_depth = 10,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&motor_chan_J3_config, &motor_chan_J3));
    ESP_LOGI("Motor Control", "RMT channel for J3 created successfully.");
    
    rmt_tx_channel_config_t motor_chan_J4_config = {
        .gpio_num = STEP_MOTOR_GPIO_STEP_J4,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = STEP_MOTOR_RESOLUTION_HZ,
        .mem_block_symbols = 48,
        .trans_queue_depth = 10,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&motor_chan_J4_config, &motor_chan_J4));
    ESP_LOGI("Motor Control", "RMT channel for J4 created successfully.");

    //Set direction levels
    gpio_set_level(STEP_MOTOR_GPIO_DIR_J1, J1_DIR_CLOCKWISE);
    gpio_set_level(STEP_MOTOR_GPIO_DIR_J2_L, J2_L_DIR_CLOCKWISE);
    gpio_set_level(STEP_MOTOR_GPIO_DIR_J2_R, J2_R_DIR_CLOCKWISE);
    gpio_set_level(STEP_MOTOR_GPIO_DIR_J3, J3_DIR_CLOCKWISE);
    gpio_set_level(STEP_MOTOR_GPIO_DIR_J4, J4_DIR_CLOCKWISE);
    gpio_set_level(STEP_MOTOR_GPIO_DIR_J5, J5_DIR_CLOCKWISE);

    // Enable RMT channels
    ESP_ERROR_CHECK(rmt_enable(motor_chan_J1));
    ESP_ERROR_CHECK(rmt_enable(motor_chan_J2));
    ESP_ERROR_CHECK(rmt_enable(motor_chan_J3));
    ESP_ERROR_CHECK(rmt_enable(motor_chan_J4));


    //RMT Encoder

    stepper_motor_uniform_encoder_config_t uniform_encoder_config = {
        .resolution = STEP_MOTOR_RESOLUTION_HZ,
    };

    ESP_ERROR_CHECK(rmt_new_stepper_motor_uniform_encoder(&uniform_encoder_config, &uniform_encoder));

            stepper_motor_curve_encoder_config_t accel_encoder_config = {
            .start_freq_hz = 150,
            .end_freq_hz = uniform_speed_hz,
            .sample_points = MAX_STEP_RAMP,
            .resolution = STEP_MOTOR_RESOLUTION_HZ,
        };
        ESP_ERROR_CHECK(rmt_new_stepper_motor_curve_encoder(&accel_encoder_config, &accel_encoder));

        stepper_motor_curve_encoder_config_t decel_encoder_config = {
            .start_freq_hz = uniform_speed_hz,
            .end_freq_hz = 150,
            .sample_points = MAX_STEP_RAMP,
            .resolution = STEP_MOTOR_RESOLUTION_HZ,
        };
        ESP_ERROR_CHECK(rmt_new_stepper_motor_curve_encoder(&decel_encoder_config, &decel_encoder));

    
    // PCNT joint 5 configuration

    setup_motor_J5();

    //Enable motor and joints Queues
    motor_queue = xQueueCreate(10, sizeof(motor_command_t));
    motor_J1_queue = xQueueCreate(10, sizeof(motor_command_t));
    motor_J2_queue = xQueueCreate(10, sizeof(motor_command_t));
    motor_J3_queue = xQueueCreate(10, sizeof(motor_command_t));
    motor_J4_queue = xQueueCreate(10, sizeof(motor_command_t));
    motor_J5_queue = xQueueCreate(10, sizeof(motor_command_t));
    
    if (motor_queue != NULL) {
        xTaskCreatePinnedToCore(uart_rx_task, "uart_rx_task", 4096, NULL, 5, NULL, 0);
        ESP_LOGI("Motor Control", "UART RX task created successfully.");
        xTaskCreatePinnedToCore(motor_control_task, "motor_control_task", 4096, NULL, 5, NULL, 1);
        ESP_LOGI("Motor Control", "Motor control task created successfully.");

    }
}

