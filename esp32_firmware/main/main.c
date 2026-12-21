#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "motor.h"
 
void app_main(void)
{
    // Enable de los drivers (activo en bajo)
    gpio_config_t en = {
        .pin_bit_mask = 1ULL << STEP_MOTOR_GPIO_EN,
        .mode = GPIO_MODE_OUTPUT,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&en));
    gpio_set_level(STEP_MOTOR_GPIO_EN, 0);
 
    // Longitud 1: xQueueOverwrite solo funciona así
    joint_trajectory_queue = xQueueCreate(1, sizeof(robot_trajectory_t));
    configASSERT(joint_trajectory_queue);
 
    // Núcleo 0: comunicación. Núcleo 1: planificación + ISR de pasos.
    xTaskCreatePinnedToCore(uart_rx_task, "uart_rx", 4096, NULL, 10, NULL, 0);
    xTaskCreatePinnedToCore(motor_control_task, "motor_ctrl", 6144, NULL, 8, NULL, 1);
 
    ESP_LOGI("MAIN", "Sistema iniciado");
}