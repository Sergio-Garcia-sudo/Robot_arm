#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"    
#include "driver/rmt_tx.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "stepper_motor_encoder.h"
#include "driver/ledc.h"
#include "driver/pulse_cnt.h"
#include "motor.h"

#define MAX_STEP_RAMP 25
#define STEP_MOTOR_RESOLUTION_HZ 1000000
#define UNIFORM_SPEED_HZ 175
#define STEP_MOTOR_GPIO_STEP_J5 18

uint32_t degrees_to_steps(uint32_t degrees, uint32_t steps_per_revolution, uint8_t motor_teeth, uint8_t output_teeth, uint8_t microstepping) {

    uint64_t total = (uint64_t)degrees * steps_per_revolution * microstepping * output_teeth;
    uint64_t divisor = (uint64_t)360 * motor_teeth;
    return (uint32_t)((total + (divisor / 2)) / divisor);

}

void rmt_send_steps(uint32_t steps, rmt_channel_handle_t motor_channel) {
    const static uint32_t uniform_speed_hz = 175; 
    
    rmt_transmit_config_t tx_config = {
        .loop_count = 0,
    };
    
    uint32_t step_accel = 0;
    uint32_t step_decel = 0;
    uint32_t step_uniform = 0;

    // Calculamos el perfil de velocidad dinámicamente
    if (steps < (2 * MAX_STEP_RAMP)) {
        // Movimiento corto: Perfil triangular (sin velocidad constante)
        step_accel = steps / 2;
        step_decel = steps - step_accel; // Absorbe el paso extra si steps es impar
        step_uniform = 0;
    } else {
        // Movimiento largo: Perfil trapezoidal tradicional
        step_accel = MAX_STEP_RAMP;
        step_decel = MAX_STEP_RAMP;
        step_uniform = steps - (2 * MAX_STEP_RAMP);
    }
        
    if (step_accel > 0) {
        tx_config.loop_count = 0;
        ESP_ERROR_CHECK(rmt_transmit(motor_channel, accel_encoder, &step_accel, sizeof(step_accel), &tx_config));
    }

    // 2. Fase de velocidad uniforme 
    if (step_uniform > 0) {
        tx_config.loop_count = step_uniform;
        ESP_ERROR_CHECK(rmt_transmit(motor_channel, uniform_encoder, &uniform_speed_hz, sizeof(uniform_speed_hz), &tx_config));
    }

    // 3. Fase de desaceleración (Toma los últimos N puntos de la tabla)
    if (step_decel > 0) {
        tx_config.loop_count = 0;
        ESP_ERROR_CHECK(rmt_transmit(motor_channel, decel_encoder, &step_decel, sizeof(step_decel), &tx_config));
    }

}

static bool IRAM_ATTR pcnt_reach_step(pcnt_unit_handle_t unit, const pcnt_watch_event_data_t *edata, void *user_ctx){
    ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
    pcnt_J5_running = false;
    BaseType_t high_task_wakeup = pdFALSE;
    xSemaphoreGiveFromISR(motor_done_sem_J5, &high_task_wakeup);

    return (high_task_wakeup = pdTRUE);

}

void setup_motor_J5(void){
    motor_done_sem_J5 = xSemaphoreCreateBinary();

    ledc_timer_config_t ledc_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = UNIFORM_SPEED_HZ,
        .clk_cfg = LEDC_AUTO_CLK

    };

    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));


    ledc_channel_config_t ledc_channel = {
        .gpio_num = STEP_MOTOR_GPIO_STEP_J5,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));

    pcnt_unit_config_t unit_config = {
        .low_limit  = -1,
        .high_limit = 30000, 
    };
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &pcnt_motor_unit_J5));

    pcnt_chan_config_t chan_config = {
        .edge_gpio_num = STEP_MOTOR_GPIO_STEP_J5, // Escucha el mismo pin internamente
        .level_gpio_num = -1,
    };
    ESP_ERROR_CHECK(pcnt_new_channel(pcnt_motor_unit_J5, &chan_config, &pcnt_chan_J5));

    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(pcnt_chan_J5, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD));

    pcnt_event_callbacks_t cbs = {
        .on_reach = pcnt_reach_step,
    };
    ESP_ERROR_CHECK(pcnt_unit_register_event_callbacks(pcnt_motor_unit_J5, &cbs, NULL));

    ESP_ERROR_CHECK(pcnt_unit_enable(pcnt_motor_unit_J5));

}

void pcnt_send_steps(uint32_t steps) {
    pcnt_unit_stop(pcnt_motor_unit_J5);
    pcnt_unit_clear_count(pcnt_motor_unit_J5);

    pcnt_unit_add_watch_point(pcnt_motor_unit_J5, steps);

    pcnt_unit_start(pcnt_motor_unit_J5);

    ledc_set_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0, UNIFORM_SPEED_HZ);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 512);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);

    pcnt_J5_running = true;

}