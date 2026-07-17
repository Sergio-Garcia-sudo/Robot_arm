#include "driver/rmt_tx.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "stepper_motor_encoder.h"
#include "motor.h"

#define MAX_STEP_RAMP 50
#define STEP_MOTOR_RESOLUTION_HZ 1000000

uint32_t degrees_to_steps(uint32_t degrees, uint32_t steps_per_revolution, uint8_t motor_teeth, uint8_t output_teeth, uint8_t microstepping) {

    uint64_t total = (uint64_t)degrees * steps_per_revolution * microstepping * output_teeth;
    uint64_t divisor = (uint64_t)360 * motor_teeth;
    return (uint32_t)((total + (divisor / 2)) / divisor);

}

void rmt_send_steps(uint32_t steps, rmt_channel_handle_t motor_channel) {
    uint32_t min_steps = 100;
    const static uint32_t uniform_speed_hz = 500;
    rmt_transmit_config_t tx_config = {
        .loop_count = 0,
    };
    
    uint32_t step_accel;
    uint32_t step_decel;


    // LÓGICA CORREGIDA: Uniforme solo para POCOS pasos
    if(steps < min_steps) {
        tx_config.loop_count = steps;
        ESP_ERROR_CHECK(rmt_transmit(motor_channel, uniform_encoder, &uniform_speed_hz, sizeof(uniform_speed_hz), &tx_config));
        
    }
    else {
        uint16_t step_low_limit = steps / 3;
        step_accel = MAX_STEP_RAMP;
        step_decel = MAX_STEP_RAMP;


        /* Send the RMT to the motor */
        tx_config.loop_count = 0;
        ESP_ERROR_CHECK(rmt_transmit(motor_channel, accel_encoder, &step_accel, sizeof(step_accel), &tx_config));

        tx_config.loop_count = steps - step_accel - step_decel;
        ESP_ERROR_CHECK(rmt_transmit(motor_channel, uniform_encoder, &uniform_speed_hz, sizeof(uniform_speed_hz), &tx_config));

        tx_config.loop_count = 0;
        ESP_ERROR_CHECK(rmt_transmit(motor_channel, decel_encoder, &step_decel, sizeof(step_decel), &tx_config));
        

    }
}