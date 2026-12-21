#pragma once
 
#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "robot_config.h"
 
typedef struct {
    float pos[NUM_JOINTS];   // grados
    float delta_t_sec;       // tiempo desde el punto anterior (0 en el primer punto)
} waypoint_t;
 
typedef struct {
    int num_points;
    waypoint_t points[MAX_WAYPOINTS];
} robot_trajectory_t;
 
/* Cola de longitud 1: siempre contiene la última trayectoria recibida */
extern QueueHandle_t joint_trajectory_queue;
 
void uart_rx_task(void *pvParameters);
void motor_control_task(void *pvParameters);
 