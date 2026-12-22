/*
 * Recepción de la trayectoria por UART.
 *
 * Trama:
 *   0xAA | float num_points | num_points × (5 ángulos + delta_t) floats | CRC8 | 0xBB
 *
 * El CRC8 (polinomio 0x07) cubre todo lo que va entre 0xAA y el CRC.
 * Si a mitad de trama pasan más de RX_TIMEOUT_MS sin bytes, se descarta y se resincroniza.
 */
 
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "motor.h"
 
static const char *TAG = "UART";
 
#define RX_TIMEOUT_MS  100
#define HEADER_SIZE    5                                   // START + float num_points
#define POINT_SIZE     (FLOATS_PER_POINT * sizeof(float))  // 24 bytes
#define MAX_FRAME_SIZE (HEADER_SIZE + MAX_WAYPOINTS * POINT_SIZE + 2)
 
static uint8_t crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}
 
static uint8_t rx_buf[MAX_FRAME_SIZE];
static robot_trajectory_t rx_traj;
 
static bool parse_frame(size_t n_points)
{
    size_t offset = HEADER_SIZE;
    for (size_t i = 0; i < n_points; i++) {
        waypoint_t *wp = &rx_traj.points[i];
        memcpy(wp->pos, &rx_buf[offset], NUM_JOINTS * sizeof(float));
        memcpy(&wp->delta_t_sec, &rx_buf[offset + NUM_JOINTS * sizeof(float)], sizeof(float));
        offset += POINT_SIZE;
 
        for (int j = 0; j < NUM_JOINTS; j++) {
            if (!isfinite(wp->pos[j])) return false;
        }
        if (!isfinite(wp->delta_t_sec) || wp->delta_t_sec < 0.0f) return false;
    }
    rx_traj.num_points = (int)n_points;
    return true;
}
 
void uart_rx_task(void *pvParameters)
{
    uart_config_t cfg = {
        .baud_rate = UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT, 4096, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT, &cfg));
 
    size_t idx = 0;
    size_t expected = 0;
    size_t n_points = 0;
 
    while (1) {
        uint8_t b;
        TickType_t timeout = (idx == 0) ? portMAX_DELAY : pdMS_TO_TICKS(RX_TIMEOUT_MS);
        int len = uart_read_bytes(UART_PORT, &b, 1, timeout);
 
        if (len <= 0) {
            if (idx > 0) {
                ESP_LOGW(TAG, "Timeout a mitad de trama (%u bytes), se descarta", (unsigned)idx);
                idx = 0;
                expected = 0;
            }
            continue;
        }
 
        if (idx == 0) {
            if (b == FRAME_START) rx_buf[idx++] = b;
            continue;
        }
 
        rx_buf[idx++] = b;
 
        if (idx == HEADER_SIZE) {
            float n_f;
            memcpy(&n_f, &rx_buf[1], sizeof(float));
            long n = isfinite(n_f) ? lroundf(n_f) : -1;
            if (n < 2 || n > MAX_WAYPOINTS) {
                ESP_LOGW(TAG, "num_points inválido (%.1f), máximo %d", n_f, MAX_WAYPOINTS);
                idx = 0;
                continue;
            }
            n_points = (size_t)n;
            expected = HEADER_SIZE + n_points * POINT_SIZE + 2;   // + CRC + END
        }
 
        if (expected > 0 && idx == expected) {
            uint8_t crc_rx = rx_buf[expected - 2];
            uint8_t crc_calc = crc8(&rx_buf[1], expected - 3);
 
            if (rx_buf[expected - 1] != FRAME_END) {
                ESP_LOGW(TAG, "Trama descartada: byte final inválido");
            } else if (crc_rx != crc_calc) {
                ESP_LOGW(TAG, "Trama descartada: CRC inválido (0x%02X != 0x%02X)", crc_rx, crc_calc);
            } else if (!parse_frame(n_points)) {
                ESP_LOGW(TAG, "Trama descartada: valores no válidos");
            } else {
                xQueueOverwrite(joint_trajectory_queue, &rx_traj);
                ESP_LOGI(TAG, "Trayectoria recibida: %d puntos", rx_traj.num_points);
            }
            idx = 0;
            expected = 0;
        }
    }
}
 