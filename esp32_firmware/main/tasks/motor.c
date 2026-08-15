#include "driver/rmt_tx.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "stepper_motor_encoder.h"
#include "driver/uart.h"
#include "freertos/queue.h"
#include "motor.h"
#include <math.h>

/*--------------------------------------------------------------------------------------*/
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

#define FRAME_START 0xAA
#define FRAME_END   0xBB
#define PACKET_SIZE 22
/*-------------------------------------------------------------------------------------------------------*/

int64_t J1_old_pos = 0;
int64_t J2_old_pos = 0;
int64_t J3_old_pos = 0;
int64_t J4_old_pos = 0;
int64_t J5_old_pos = 0;

void uart_rx_task(void *pvParameters)
{
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(UART_PORT, 2048, 0, 0, NULL, 0);
    uart_param_config(UART_PORT, &uart_config);
    uint8_t rx_buf[PACKET_SIZE];
    size_t rx_index = 0;
    uint8_t byte_recibido;
    robot_pose_t new_pose;

    while (1) {
        
        int len = uart_read_bytes(UART_PORT, &byte_recibido, 1, 20 / portTICK_PERIOD_MS);

        if (len > 0) {
            
            if (rx_index == 0) {
                if (byte_recibido == FRAME_START) {
                    rx_buf[rx_index++] = byte_recibido;
                }
            } 
            
            else {
                rx_buf[rx_index++] = byte_recibido;

                if (rx_index == PACKET_SIZE) {
                    
                    if (rx_buf[PACKET_SIZE - 1] == FRAME_END) {
                        float raw_angles[5];
                        memcpy(raw_angles, &rx_buf[1], sizeof(raw_angles));
                        xQueueOverwrite(joint_trajectory_queue, &new_pose);
                    } else {
                        ESP_LOGW("UART_TASK", "Trama descartada: Byte final invalido");
                    }
                    
                    rx_index = 0;
                }
            }
        }
    }
}

void motor_control_task(void *pvParameters) {
    robot_pose_t received_pose;
    joint_state_t joints[5] = {0}; 

    ESP_LOGI("MOTOR_TASK", "Tarea de Control de Motores iniciada");

    while (1) {
        
        while (xQueueReceive(joint_trajectory_queue, &received_pose, 0) == pdTRUE) {
            for (int i = 0; i < 5; i++) {
                joints[i].target_angle = received_pose.pos[i];
            }
        }

        /* ------------------ JOINT 1 (RMT) ------------------ */
        if (rmt_tx_wait_all_done(motor_chan_J1, 0) == ESP_OK) {
            float delta = joints[0].target_angle - joints[0].current_angle;
            
            if (fabsf(delta) > 0.01f) { // Solo mover si la diferencia es significativa
                gpio_set_level(STEP_MOTOR_GPIO_DIR_J1, (delta >= 0) ? J1_DIR_CLOCKWISE : J1_DIR_COUNTERCLOCKWISE);
                
                uint32_t steps = degrees_to_steps(fabsf(delta), STEP_MOTOR_SPR, STEP_MOTOR_TEETH, STEP_MOTOR_OUTPUT_TEETH_J1, STEP_MOTOR_MICROSTEPPING);
                if (steps > 0) {
                    rmt_send_steps(steps, motor_chan_J1);
                    joints[0].current_angle = joints[0].target_angle; // Se actualiza la posición alcanzada
                }
            }
        }

        /* ------------------ JOINT 2 (RMT - Doble Motor) ------------------ */
        if (rmt_tx_wait_all_done(motor_chan_J2, 0) == ESP_OK) {
            float delta = joints[1].target_angle - joints[1].current_angle;
            
            if (fabsf(delta) > 0.01f) {
                gpio_set_level(STEP_MOTOR_GPIO_DIR_J2_R, (delta > 0) ? J2_R_DIR_COUNTERCLOCKWISE : J2_R_DIR_CLOCKWISE);
                gpio_set_level(STEP_MOTOR_GPIO_DIR_J2_L, (delta > 0) ? J2_L_DIR_COUNTERCLOCKWISE : J2_L_DIR_CLOCKWISE);

                uint32_t steps = degrees_to_steps(fabsf(delta), STEP_MOTOR_SPR, STEP_MOTOR_TEETH, STEP_MOTOR_OUTPUT_TEETH_J2, STEP_MOTOR_MICROSTEPPING);
                if (steps > 0) {
                    rmt_send_steps(steps, motor_chan_J2);
                    joints[1].current_angle = joints[1].target_angle;
                }
            }
        }

        /* ------------------ JOINT 3 (RMT) ------------------ */
        if (rmt_tx_wait_all_done(motor_chan_J3, 0) == ESP_OK) {
            float delta = joints[2].target_angle - joints[2].current_angle;
            
            if (fabsf(delta) > 0.01f) {
                gpio_set_level(STEP_MOTOR_GPIO_DIR_J3, (delta > 0) ? J3_DIR_CLOCKWISE : J3_DIR_COUNTERCLOCKWISE);

                uint32_t steps = degrees_to_steps(fabsf(delta), STEP_MOTOR_SPR, STEP_MOTOR_TEETH, STEP_MOTOR_OUTPUT_TEETH_J3, STEP_MOTOR_MICROSTEPPING);
                if (steps > 0) {
                    rmt_send_steps(steps, motor_chan_J3);
                    joints[2].current_angle = joints[2].target_angle;
                }
            }
        }

        /* ------------------ JOINT 4 (RMT) ------------------ */
        if (rmt_tx_wait_all_done(motor_chan_J4, 0) == ESP_OK) {
            float delta = joints[3].target_angle - joints[3].current_angle;
            
            if (fabsf(delta) > 0.01f) {
                gpio_set_level(STEP_MOTOR_GPIO_DIR_J4, (delta > 0) ? J4_DIR_CLOCKWISE : J4_DIR_COUNTERCLOCKWISE);

                uint32_t steps = degrees_to_steps(fabsf(delta), STEP_MOTOR_SPR, STEP_MOTOR_TEETH, STEP_MOTOR_OUTPUT_TEETH_J4, STEP_MOTOR_MICROSTEPPING);
                if (steps > 0) {
                    rmt_send_steps(steps, motor_chan_J4);
                    joints[3].current_angle = joints[3].target_angle;
                }
            }
        }

        /* ------------------ JOINT 5 (PCNT) ------------------ */
        if (!pcnt_J5_running) {
            float delta = joints[4].target_angle - joints[4].current_angle;
            
            if (fabsf(delta) > 0.01f) {
                gpio_set_level(STEP_MOTOR_GPIO_DIR_J5, (delta > 0) ? J5_DIR_CLOCKWISE : J5_DIR_COUNTERCLOCKWISE);

                uint32_t steps = degrees_to_steps(fabsf(delta), STEP_MOTOR_SPR, STEP_MOTOR_TEETH, STEP_MOTOR_OUTPUT_TEETH_J5, STEP_MOTOR_MICROSTEPPING);
                if (steps > 0) {
                    pcnt_send_steps(steps);
                    joints[4].current_angle = joints[4].target_angle;
                }
            }
        }

        // Ceder tiempo de CPU (1 tick) para evitar activar el Watchdog Timer y liberar el núcleo
        vTaskDelay(1 / portTICK_PERIOD_MS);
    }
}

