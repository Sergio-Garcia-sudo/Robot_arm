#ifndef MOTORES_H
#define MOTORES_H

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "driver/rmt_tx.h"
#include "driver/pulse_cnt.h"

typedef struct {
    int joint_num;  
    int position;   
} motor_command_t;


extern QueueHandle_t motor_queue;
extern QueueHandle_t motor_J1_queue;
extern QueueHandle_t motor_J2_queue;
extern QueueHandle_t motor_J3_queue;
extern QueueHandle_t motor_J4_queue;
extern QueueHandle_t motor_J5_queue;

extern bool pcnt_J5_running;


extern int64_t J1_pos;
extern int64_t J2_pos;
extern int64_t J3_pos;
extern int64_t J4_pos;
extern int64_t J5_pos;

extern rmt_channel_handle_t motor_chan_J1;
extern rmt_channel_handle_t motor_chan_J2;
extern rmt_channel_handle_t motor_chan_J3;
extern rmt_channel_handle_t motor_chan_J4;
extern rmt_channel_handle_t motor_chan_J5;

extern rmt_encoder_handle_t uniform_encoder;
extern rmt_encoder_handle_t accel_encoder;
extern rmt_encoder_handle_t decel_encoder;

extern pcnt_unit_handle_t pcnt_motor_unit_J5;
extern SemaphoreHandle_t motor_done_sem_J5;
extern pcnt_channel_handle_t pcnt_chan_J5;

void uart_rx_task(void *pvParameters);
void motor_control_task(void *pvParameters);
uint32_t degrees_to_steps(uint32_t degrees , uint32_t steps_per_revolution, uint8_t motor_teeth, uint8_t output_teeth, uint8_t microstepping);
void rmt_send_steps(uint32_t steps, rmt_channel_handle_t motor_channel);
void pcnt_send_steps(uint32_t steps);
void setup_motor_J5(void);

#endif // MOTORES_H