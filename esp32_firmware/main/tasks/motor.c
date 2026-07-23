#include "driver/rmt_tx.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "stepper_motor_encoder.h"
#include "driver/uart.h"
#include "freertos/queue.h"
#include "motor.h"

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
/*-------------------------------------------------------------------------------------------------------*/

QueueHandle_t motor_queue = NULL;
QueueHandle_t motor_J1_queue = NULL;
QueueHandle_t motor_J2_queue = NULL;
QueueHandle_t motor_J3_queue = NULL;
QueueHandle_t motor_J4_queue = NULL;
QueueHandle_t motor_J5_queue = NULL;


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

    char rx_read[128];
    char letra;
    int indice = 0;

    while(1){
        int len = uart_read_bytes(UART_PORT, &letra, 1, 20 / portTICK_PERIOD_MS);
        if (len > 0) {
            if (letra == '\n' || letra == '\r') {
                if (indice > 0) {
                    rx_read[indice] = '\0'; // Asegurar fin de cadena
                    indice = 0;             // Resetear índice para la siguiente lectura
                    
                    // ¡AQUÍ PARSEAMOS! Solo una vez cuando la línea está completa
                    if (rx_read[0] == 'J' && rx_read[1] >= '1' && rx_read[1] <= '5') {
                        motor_command_t cmd;
                        cmd.joint_num = rx_read[1] - '0'; // Convierte el char '1'-'5' a int 1-5
                        cmd.position = atoi(&rx_read[2]); // Toma el número que sigue
                        
                        switch(cmd.joint_num){
                            case 1:
                                xQueueSend(motor_J1_queue, &cmd, 10 / portTICK_PERIOD_MS);
                                break;
                            case 2:
                                xQueueSend(motor_J2_queue, &cmd, 10 / portTICK_PERIOD_MS);
                                break;
                            case 3:
                                xQueueSend(motor_J3_queue, &cmd, 10 / portTICK_PERIOD_MS);
                                break;
                            case 4:
                                xQueueSend(motor_J4_queue, &cmd, 10 / portTICK_PERIOD_MS);
                                break;
                            case 5:
                                xQueueSend(motor_J5_queue, &cmd, 10 / portTICK_PERIOD_MS);
                                break;
                        }
                    }
                }
            }

            else {
                if (indice < sizeof(rx_read) - 1) {
                    rx_read[indice++] = letra;
                }
            }

        }
    }
}

void motor_control_task(void *pvParameters){
    motor_command_t received_cmd;
    int32_t movementJ1, movementJ2, movementJ3, movementJ4, movementJ5;

    while(1){

        /*JOINT 1*/

        if(rmt_tx_wait_all_done(motor_chan_J1, 0) == ESP_OK){
            if(xQueueReceive(motor_J1_queue, &received_cmd, 0) == pdTRUE){
                J1_pos = received_cmd.position;
                movementJ1 = J1_pos - J1_old_pos;
                if(movementJ1 >= 0){
                        gpio_set_level(STEP_MOTOR_GPIO_DIR_J1, J1_DIR_CLOCKWISE);
                } else {
                        gpio_set_level(STEP_MOTOR_GPIO_DIR_J1, J1_DIR_COUNTERCLOCKWISE);
                }
                J1_old_pos = J1_pos;
                ESP_LOGI("Motor Control","STEPS %d", degrees_to_steps(abs(movementJ1), STEP_MOTOR_SPR, STEP_MOTOR_TEETH, STEP_MOTOR_OUTPUT_TEETH_J1, STEP_MOTOR_MICROSTEPPING));
                if(movementJ1 != 0){
                    rmt_send_steps(degrees_to_steps(abs(movementJ1), STEP_MOTOR_SPR, STEP_MOTOR_TEETH, STEP_MOTOR_OUTPUT_TEETH_J1, STEP_MOTOR_MICROSTEPPING), motor_chan_J1);
                }
                ESP_LOGI("MOTOR_DEBUG", "El valor de J1_old_pos es: %ld", (long)J1_old_pos);
            }
        }

        /*JOINT 2*/
        if(rmt_tx_wait_all_done(motor_chan_J2, 0) == ESP_OK){
            if(xQueueReceive(motor_J2_queue, &received_cmd, 0) == pdTRUE){
                J2_pos = received_cmd.position;
                movementJ2 = J2_pos - J2_old_pos;
                if(movementJ2 > 0){
                    gpio_set_level(STEP_MOTOR_GPIO_DIR_J2_R, J2_R_DIR_COUNTERCLOCKWISE); // Opuesto para que sumen fuerza
                    gpio_set_level(STEP_MOTOR_GPIO_DIR_J2_L, J2_L_DIR_COUNTERCLOCKWISE);
                } else {
                    gpio_set_level(STEP_MOTOR_GPIO_DIR_J2_R, J2_R_DIR_CLOCKWISE); // Opuesto para que sumen fuerza
                    gpio_set_level(STEP_MOTOR_GPIO_DIR_J2_L, J2_L_DIR_CLOCKWISE);
                }
                ESP_LOGI("Motor Control","STEPS %d", degrees_to_steps(abs(movementJ2), STEP_MOTOR_SPR, STEP_MOTOR_TEETH, STEP_MOTOR_OUTPUT_TEETH_J2, STEP_MOTOR_MICROSTEPPING));
                if(movementJ2 != 0){
                    rmt_send_steps(degrees_to_steps(abs(movementJ2), STEP_MOTOR_SPR, STEP_MOTOR_TEETH, STEP_MOTOR_OUTPUT_TEETH_J2, STEP_MOTOR_MICROSTEPPING), motor_chan_J2);
                }
                J2_old_pos = J2_pos;
                ESP_LOGI("MOTOR_DEBUG", "El valor de J2_old_pos es: %ld", (long)J2_old_pos);
            }
        }

        /*JOINT 3*/
        if(rmt_tx_wait_all_done(motor_chan_J3, 0) == ESP_OK){
            if(xQueueReceive(motor_J3_queue, &received_cmd, 0) == pdTRUE){
                J3_pos = received_cmd.position;
                movementJ3 = J3_pos - J3_old_pos;
                if(movementJ3 > 0){
                    gpio_set_level(STEP_MOTOR_GPIO_DIR_J3, J3_DIR_CLOCKWISE);
                } else {
                    gpio_set_level(STEP_MOTOR_GPIO_DIR_J3, J3_DIR_COUNTERCLOCKWISE);
                }
                J3_old_pos = J3_pos;
                ESP_LOGI("Motor Control","STEPS %d", degrees_to_steps(abs(movementJ3), STEP_MOTOR_SPR, STEP_MOTOR_TEETH, STEP_MOTOR_OUTPUT_TEETH_J3, STEP_MOTOR_MICROSTEPPING));
                if(movementJ3 != 0){
                    rmt_send_steps(degrees_to_steps(abs(movementJ3), STEP_MOTOR_SPR, STEP_MOTOR_TEETH, STEP_MOTOR_OUTPUT_TEETH_J3, STEP_MOTOR_MICROSTEPPING), motor_chan_J3);
                }
                ESP_LOGI("MOTOR_DEBUG", "El valor de J3_old_pos es: %ld", (long)J3_old_pos);
            }
        }
        /*JOINT 4*/

        if(rmt_tx_wait_all_done(motor_chan_J4, 0) == ESP_OK){
            if(xQueueReceive(motor_J4_queue, &received_cmd, 0) == pdTRUE){
                J4_pos = received_cmd.position;
                movementJ4 = J4_pos - J4_old_pos;
                if(movementJ4 > 0){
                    gpio_set_level(STEP_MOTOR_GPIO_DIR_J4, J4_DIR_CLOCKWISE);
                } else {
                    gpio_set_level(STEP_MOTOR_GPIO_DIR_J4, J4_DIR_COUNTERCLOCKWISE);
                }
                J4_old_pos = J4_pos;
                ESP_LOGI("Motor Control","STEPS %d", degrees_to_steps(abs(movementJ4), STEP_MOTOR_SPR, STEP_MOTOR_TEETH, STEP_MOTOR_OUTPUT_TEETH_J4, STEP_MOTOR_MICROSTEPPING));
                if(movementJ4 != 0){
                    rmt_send_steps(degrees_to_steps(abs(movementJ4), STEP_MOTOR_SPR, STEP_MOTOR_TEETH, STEP_MOTOR_OUTPUT_TEETH_J4, STEP_MOTOR_MICROSTEPPING), motor_chan_J4);
                }
                ESP_LOGI("MOTOR_DEBUG", "El valor de J4_old_pos es: %ld", (long)J4_old_pos);
            }
        }

        /*JOINT 5*/

        if(pcnt_J5_running == false){
            if(xQueueReceive(motor_J5_queue, &received_cmd, 0) == pdTRUE){
                J5_pos = received_cmd.position;
                movementJ5 = J5_pos - J5_old_pos;
                if(movementJ5 > 0){
                    gpio_set_level(STEP_MOTOR_GPIO_DIR_J5, J5_DIR_CLOCKWISE);
                } else {
                    gpio_set_level(STEP_MOTOR_GPIO_DIR_J5, J5_DIR_COUNTERCLOCKWISE);
                }
                J5_old_pos = J5_pos;
                ESP_LOGI("Motor Control","STEPS %d", degrees_to_steps(abs(movementJ5), STEP_MOTOR_SPR, STEP_MOTOR_TEETH, STEP_MOTOR_OUTPUT_TEETH_J5, STEP_MOTOR_MICROSTEPPING));
                if(movementJ5 != 0){
                    pcnt_send_steps(degrees_to_steps(abs(movementJ5), STEP_MOTOR_SPR, STEP_MOTOR_TEETH, STEP_MOTOR_OUTPUT_TEETH_J5, STEP_MOTOR_MICROSTEPPING));
                }                
            }

        }

        vTaskDelay(2 / portTICK_PERIOD_MS);
    }
}

