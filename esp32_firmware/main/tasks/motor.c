/*
 * Control de motores: interpolación en el ESP32 + generador de pasos por timer.
 *
 * Flujo:
 *   1. motor_control_task recibe la trayectoria completa (posiciones + delta_t de MoveIt).
 *   2. Convierte cada punto a pasos (float) y estima la velocidad en cada punto.
 *   3. Interpola con splines cúbicos de Hermite (velocidad continua) y la muestrea
 *      cada SUBSEG_SEC. Cada muestra es un "segmento": N pasos por eje en T ticks.
 *   4. Un solo ISR (GPTimer a STEPPER_TICK_HZ) consume los segmentos y genera los
 *      pulsos de los 5 ejes a la vez con DDA (Bresenham). Como hay un solo reloj,
 *      los ejes no se pueden desincronizar y DIR cambia en el instante exacto.
 *
 * La aceleración y desaceleración salen del perfil de tiempo de MoveIt (TOTG/Ruckig),
 * que ya tiene una sola aceleración al inicio y una sola desaceleración al final.
 */
 
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "soc/gpio_reg.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "motor.h"
 
static const char *TAG = "MOTOR";
 
#define TIMER_RESOLUTION_HZ 1000000
#define SUBSEG_SEC          0.005f   // periodo de interpolación: 5 ms
#define SEG_QUEUE_LEN       64       // ~320 ms de movimiento en cola
#define START_TOL_DEG       2.0f     // diferencia máxima permitida entre el punto 0 y la posición real
 
_Static_assert(TIMER_RESOLUTION_HZ % STEPPER_TICK_HZ == 0, "STEPPER_TICK_HZ debe dividir 1 MHz");
 
QueueHandle_t joint_trajectory_queue = NULL;
 
/* ------------------------------------------------------------------ */
/* Tablas por eje                                                       */
/* ------------------------------------------------------------------ */
 
typedef struct {
    int32_t  delta[NUM_JOINTS];   // pasos con signo en este segmento
    uint32_t ticks;               // duración en ticks del ISR; 0 = fin de trayectoria
} step_segment_t;
 
static const int step_gpio[NUM_JOINTS] = {
    STEP_MOTOR_GPIO_STEP_J1, STEP_MOTOR_GPIO_STEP_J2, STEP_MOTOR_GPIO_STEP_J3,
    STEP_MOTOR_GPIO_STEP_J4, STEP_MOTOR_GPIO_STEP_J5,
};
 
static const float max_step_hz[NUM_JOINTS] = {
    MAX_STEP_HZ_J1, MAX_STEP_HZ_J2, MAX_STEP_HZ_J3, MAX_STEP_HZ_J4, MAX_STEP_HZ_J5,
};
 
static float    steps_per_deg[NUM_JOINTS];
static uint32_t step_bit[NUM_JOINTS];
static uint32_t dir_pos_high[NUM_JOINTS];   // pines DIR que van en 1 cuando delta > 0
static uint32_t dir_pos_low[NUM_JOINTS];    // pines DIR que van en 0 cuando delta > 0
 
/* ------------------------------------------------------------------ */
/* Estado del ISR                                                       */
/* ------------------------------------------------------------------ */
 
static QueueHandle_t     seg_queue;
static SemaphoreHandle_t traj_done_sem;
static gptimer_handle_t  step_timer;
 
static step_segment_t isr_seg;
static uint32_t       isr_ticks_left;
static uint32_t       isr_acc[NUM_JOINTS];
static uint32_t       isr_n[NUM_JOINTS];
static int8_t         isr_dir[NUM_JOINTS];      // último DIR escrito: +1, -1 o 0 (sin definir)
static uint32_t       isr_step_high_mask;
static volatile int32_t  isr_pos[NUM_JOINTS];   // posición real en pasos
static volatile bool     isr_running;
static volatile uint32_t isr_underruns;
 
static bool IRAM_ATTR step_timer_cb(gptimer_handle_t timer,
                                    const gptimer_alarm_event_data_t *edata, void *ctx)
{
    BaseType_t woken = pdFALSE;
 
    // Bajar los pulsos STEP del tick anterior (ancho de pulso = 1 tick)
    if (isr_step_high_mask) {
        REG_WRITE(GPIO_OUT_W1TC_REG, isr_step_high_mask);
        isr_step_high_mask = 0;
    }
    if (!isr_running) {
        return false;
    }
 
    // Cargar el siguiente segmento
    if (isr_ticks_left == 0) {
        if (xQueueReceiveFromISR(seg_queue, &isr_seg, &woken) != pdTRUE) {
            isr_underruns++;            // la tarea no alcanzó a llenar la cola: el motor espera
            return woken == pdTRUE;
        }
        if (isr_seg.ticks == 0) {       // marcador de fin
            isr_running = false;
            xSemaphoreGiveFromISR(traj_done_sem, &woken);
            return woken == pdTRUE;
        }
 
        isr_ticks_left = isr_seg.ticks;
        bool dir_changed = false;
        for (int j = 0; j < NUM_JOINTS; j++) {
            int32_t d = isr_seg.delta[j];
            isr_acc[j] = 0;
            isr_n[j] = (d >= 0) ? (uint32_t)d : (uint32_t)(-d);
            if (d != 0) {
                int8_t s = (d > 0) ? 1 : -1;
                if (s != isr_dir[j]) {
                    if (s > 0) {
                        REG_WRITE(GPIO_OUT_W1TS_REG, dir_pos_high[j]);
                        REG_WRITE(GPIO_OUT_W1TC_REG, dir_pos_low[j]);
                    } else {
                        REG_WRITE(GPIO_OUT_W1TS_REG, dir_pos_low[j]);
                        REG_WRITE(GPIO_OUT_W1TC_REG, dir_pos_high[j]);
                    }
                    isr_dir[j] = s;
                    dir_changed = true;
                }
            }
        }
        // Si cambió DIR, este tick no genera pasos: da tiempo de setup al driver.
        if (dir_changed) {
            return woken == pdTRUE;
        }
    }
 
    // DDA: cada eje da isr_n pasos repartidos uniformemente en isr_seg.ticks ticks.
    // Como isr_n <= ticks/2, nunca hay dos pasos seguidos y el último cae justo al final.
    uint32_t mask = 0;
    const uint32_t T = isr_seg.ticks;
    for (int j = 0; j < NUM_JOINTS; j++) {
        if (isr_n[j]) {
            isr_acc[j] += isr_n[j];
            if (isr_acc[j] >= T) {
                isr_acc[j] -= T;
                mask |= step_bit[j];
                isr_pos[j] += isr_dir[j];
            }
        }
    }
    if (mask) {
        REG_WRITE(GPIO_OUT_W1TS_REG, mask);
        isr_step_high_mask = mask;
    }
    isr_ticks_left--;
 
    return woken == pdTRUE;
}
 
/* ------------------------------------------------------------------ */
/* Inicialización                                                       */
/* ------------------------------------------------------------------ */
 
static float calc_steps_per_deg(uint32_t spr, uint32_t motor_teeth, uint32_t output_teeth, uint32_t microstep)
{
    return (float)spr * microstep * ((float)output_teeth / motor_teeth) / 360.0f;
}
 
static void add_dir_pin(int j, int gpio, int level_when_positive)
{
    if (level_when_positive) dir_pos_high[j] |= (1u << gpio);
    else                     dir_pos_low[j]  |= (1u << gpio);
}
 
static void motor_hw_init(void)
{
    steps_per_deg[0] = calc_steps_per_deg(STEP_MOTOR_SPR, STEP_MOTOR_TEETH,    STEP_MOTOR_OUTPUT_TEETH_J1, STEP_MOTOR_MICROSTEPPING_J1);
    steps_per_deg[1] = calc_steps_per_deg(STEP_MOTOR_SPR, STEP_MOTOR_J2_TEETH, STEP_MOTOR_OUTPUT_TEETH_J2, STEP_MOTOR_MICROSTEPPING_J2);
    steps_per_deg[2] = calc_steps_per_deg(STEP_MOTOR_SPR, STEP_MOTOR_TEETH,    STEP_MOTOR_OUTPUT_TEETH_J3, STEP_MOTOR_MICROSTEPPING_J3);
    steps_per_deg[3] = calc_steps_per_deg(STEP_MOTOR_SPR, STEP_MOTOR_TEETH,    STEP_MOTOR_OUTPUT_TEETH_J4, STEP_MOTOR_MICROSTEPPING);
    steps_per_deg[4] = calc_steps_per_deg(STEP_MOTOR_SPR, STEP_MOTOR_TEETH,    STEP_MOTOR_OUTPUT_TEETH_J5, STEP_MOTOR_MICROSTEPPING);
 
    // Sentido para delta > 0 (igual que el código original)
    add_dir_pin(0, STEP_MOTOR_GPIO_DIR_J1,   J1_DIR_CLOCKWISE);
    add_dir_pin(1, STEP_MOTOR_GPIO_DIR_J2_R, J2_R_DIR_COUNTERCLOCKWISE);
    add_dir_pin(1, STEP_MOTOR_GPIO_DIR_J2_L, J2_L_DIR_COUNTERCLOCKWISE);
    add_dir_pin(2, STEP_MOTOR_GPIO_DIR_J3,   J3_DIR_CLOCKWISE);
    add_dir_pin(3, STEP_MOTOR_GPIO_DIR_J4,   J4_DIR_CLOCKWISE);
    add_dir_pin(4, STEP_MOTOR_GPIO_DIR_J5,   J5_DIR_CLOCKWISE);
 
    uint64_t out_mask = 0;
    for (int j = 0; j < NUM_JOINTS; j++) {
        // El ISR usa el registro GPIO_OUT (pines 0..31)
        if (step_gpio[j] >= 32 || ((dir_pos_high[j] | dir_pos_low[j]) == 0)) {
            ESP_LOGE(TAG, "Pines del eje J%d inválidos (deben ser < 32)", j + 1);
            abort();
        }
        step_bit[j] = 1u << step_gpio[j];
        out_mask |= step_bit[j] | dir_pos_high[j] | dir_pos_low[j];
    }
 
    gpio_config_t io = {
        .pin_bit_mask = out_mask,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    REG_WRITE(GPIO_OUT_W1TC_REG, (uint32_t)out_mask);   // todo en bajo
 
    seg_queue = xQueueCreate(SEG_QUEUE_LEN, sizeof(step_segment_t));
    traj_done_sem = xSemaphoreCreateBinary();
    configASSERT(seg_queue && traj_done_sem);
 
    gptimer_config_t tcfg = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = TIMER_RESOLUTION_HZ,
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&tcfg, &step_timer));
 
    gptimer_event_callbacks_t cbs = { .on_alarm = step_timer_cb };
    // La interrupción queda en el núcleo que llama (núcleo 1, donde corre esta tarea)
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(step_timer, &cbs, NULL));
 
    gptimer_alarm_config_t alarm = {
        .alarm_count = TIMER_RESOLUTION_HZ / STEPPER_TICK_HZ,
        .reload_count = 0,
        .flags.auto_reload_on_alarm = true,
    };
    ESP_ERROR_CHECK(gptimer_set_alarm_action(step_timer, &alarm));
    ESP_ERROR_CHECK(gptimer_enable(step_timer));
 
    for (int j = 0; j < NUM_JOINTS; j++) {
        ESP_LOGI(TAG, "J%d: %.2f pasos/grado, max %.0f pasos/s", j + 1, steps_per_deg[j], max_step_hz[j]);
    }
}
 
static void stepper_start(void)
{
    isr_ticks_left = 0;
    isr_step_high_mask = 0;
    isr_underruns = 0;
    isr_running = true;
    ESP_ERROR_CHECK(gptimer_set_raw_count(step_timer, 0));
    ESP_ERROR_CHECK(gptimer_start(step_timer));
}
 
/* Encola un segmento; arranca el ISR cuando la cola se llena por primera vez,
   para tener margen antes de que empiece el movimiento. */
static void push_segment(const step_segment_t *seg, bool *started)
{
    if (!*started && uxQueueSpacesAvailable(seg_queue) == 0) {
        stepper_start();
        *started = true;
    }
    xQueueSend(seg_queue, seg, portMAX_DELAY);
}
 
/* ------------------------------------------------------------------ */
/* Planificación                                                        */
/* ------------------------------------------------------------------ */
 
static robot_trajectory_t traj;               // estático: ~4.8 KB, fuera del stack
static float s_pts[MAX_WAYPOINTS][NUM_JOINTS]; // posición en pasos (float)
static float v_pts[MAX_WAYPOINTS][NUM_JOINTS]; // velocidad en pasos/s
static double t_pts[MAX_WAYPOINTS];            // tiempo absoluto en s
 
static inline float hermite(float p0, float p1, float m0, float m1, float tau)
{
    // m0, m1 ya multiplicadas por la duración del tramo
    float t2 = tau * tau, t3 = t2 * tau;
    return (2*t3 - 3*t2 + 1) * p0 + (t3 - 2*t2 + tau) * m0
         + (-2*t3 + 3*t2) * p1 + (t3 - t2) * m1;
}
 
/* Velocidad en cada punto: diferencias finitas ponderadas por tiempo, con el
   límite de Fritsch-Carlson para que el spline no se pase del objetivo
   (sin overshoot cuando un eje se detiene o invierte). */
static void estimate_velocities(int n)
{
    for (int j = 0; j < NUM_JOINTS; j++) {
        v_pts[0][j] = 0.0f;          // MoveIt empieza y termina en reposo
        v_pts[n - 1][j] = 0.0f;
        for (int i = 1; i < n - 1; i++) {
            float h0 = (float)(t_pts[i] - t_pts[i - 1]);
            float h1 = (float)(t_pts[i + 1] - t_pts[i]);
            if (h0 <= 0.0f || h1 <= 0.0f) { v_pts[i][j] = 0.0f; continue; }
            float m0 = (s_pts[i][j] - s_pts[i - 1][j]) / h0;
            float m1 = (s_pts[i + 1][j] - s_pts[i][j]) / h1;
            if (m0 * m1 <= 0.0f) { v_pts[i][j] = 0.0f; continue; }
            float v = (m0 * h1 + m1 * h0) / (h0 + h1);
            float lim = 3.0f * fminf(fabsf(m0), fabsf(m1));
            if (fabsf(v) > lim) v = copysignf(lim, v);
            v_pts[i][j] = v;
        }
    }
}
 
static void execute_trajectory(const robot_trajectory_t *tr)
{
    const int n = tr->num_points;
    if (n < 2) {
        ESP_LOGW(TAG, "Trayectoria con menos de 2 puntos, se ignora");
        return;
    }
 
    int32_t cmd[NUM_JOINTS];
    for (int j = 0; j < NUM_JOINTS; j++) cmd[j] = isr_pos[j];
 
    // 1. Convertir a pasos y tiempos absolutos
    double t = 0.0;
    for (int i = 0; i < n; i++) {
        float dt = (i == 0) ? 0.0f : tr->points[i].delta_t_sec;
        if (!(dt >= 0.0f)) dt = 0.0f;
        t += dt;
        t_pts[i] = t;
        for (int j = 0; j < NUM_JOINTS; j++) {
            s_pts[i][j] = tr->points[i].pos[j] * steps_per_deg[j];
        }
    }
    if (t_pts[n - 1] <= 0.0) {
        ESP_LOGE(TAG, "La trayectoria no tiene tiempos (¿falta la parametrización temporal en MoveIt?)");
        return;
    }
 
    // 2. El punto 0 debe coincidir con la posición real del robot
    for (int j = 0; j < NUM_JOINTS; j++) {
        float diff_deg = fabsf(s_pts[0][j] - (float)cmd[j]) / steps_per_deg[j];
        if (diff_deg > START_TOL_DEG) {
            ESP_LOGE(TAG, "J%d: el inicio de la trayectoria (%.2f°) no coincide con la posición real (%.2f°). Se rechaza.",
                     j + 1, tr->points[0].pos[j], cmd[j] / steps_per_deg[j]);
            return;
        }
        s_pts[0][j] = (float)cmd[j];   // arrancar exactamente desde donde está
    }
 
    // 3. Velocidades en los puntos
    estimate_velocities(n);
 
    // 4. Muestrear el spline y encolar segmentos
    bool started = false;
    int64_t last_abs = 0;    // fin del último segmento, en ticks
    int64_t shift = 0;       // ticks agregados por el limitador de velocidad
    uint32_t stretched = 0, total_segments = 0;
 
    for (int i = 0; i < n - 1; i++) {
        float h = (float)(t_pts[i + 1] - t_pts[i]);
        int m = (int)ceilf(h / SUBSEG_SEC);
        if (m < 1) m = 1;
 
        for (int k = 1; k <= m; k++) {
            float tau = (float)k / (float)m;
            step_segment_t seg;
            uint32_t need = 1;
 
            for (int j = 0; j < NUM_JOINTS; j++) {
                float p = (k == m) ? s_pts[i + 1][j]
                        : hermite(s_pts[i][j], s_pts[i + 1][j],
                                  v_pts[i][j] * h, v_pts[i + 1][j] * h, tau);
                int32_t target = (int32_t)lroundf(p);
                int32_t d = target - cmd[j];
                seg.delta[j] = d;
                cmd[j] = target;
 
                uint32_t ad = (uint32_t)(d >= 0 ? d : -d);
                // Límite de velocidad del eje y límite del ISR (máx. 1 paso cada 2 ticks)
                uint32_t need_speed = (uint32_t)ceilf((float)ad * STEPPER_TICK_HZ / max_step_hz[j]);
                if (need_speed > need) need = need_speed;
                if (2 * ad > need) need = 2 * ad;
            }
 
            double t_end = t_pts[i] + (double)h * tau;
            int64_t abs_end = llround(t_end * STEPPER_TICK_HZ) + shift;
            int64_t ticks = abs_end - last_abs;
            if (ticks < (int64_t)need) {
                shift += (int64_t)need - ticks;
                ticks = need;
                stretched++;
            }
            last_abs += ticks;
            seg.ticks = (uint32_t)ticks;
 
            push_segment(&seg, &started);
            total_segments++;
        }
    }
 
    // 5. Marcador de fin
    step_segment_t end = { .ticks = 0 };
    push_segment(&end, &started);
    if (!started) {
        stepper_start();
    }
 
    ESP_LOGI(TAG, "Ejecutando: %d puntos, %lu segmentos, duración %.3f s",
             n, (unsigned long)total_segments, (double)last_abs / STEPPER_TICK_HZ);
 
    // 6. Esperar a que el ISR termine
    xSemaphoreTake(traj_done_sem, portMAX_DELAY);
    ESP_ERROR_CHECK(gptimer_stop(step_timer));
 
    if (stretched) {
        ESP_LOGW(TAG, "%lu segmentos excedían MAX_STEP_HZ y se alargaron (+%.3f s). "
                      "Ajuste joint_limits.yaml en MoveIt.", (unsigned long)stretched,
                 (double)shift / STEPPER_TICK_HZ);
    }
    if (isr_underruns) {
        ESP_LOGW(TAG, "La cola de segmentos se vació %lu ticks", (unsigned long)isr_underruns);
    }
    ESP_LOGI(TAG, "Trayectoria completada. Pos (°): %.2f %.2f %.2f %.2f %.2f",
             isr_pos[0] / steps_per_deg[0], isr_pos[1] / steps_per_deg[1], isr_pos[2] / steps_per_deg[2],
             isr_pos[3] / steps_per_deg[3], isr_pos[4] / steps_per_deg[4]);
}
 
void motor_control_task(void *pvParameters)
{
    motor_hw_init();
    ESP_LOGI(TAG, "Control de motores listo (tick %d Hz, interpolación cada %.0f ms)",
             STEPPER_TICK_HZ, SUBSEG_SEC * 1000.0f);
 
    while (1) {
        if (xQueueReceive(joint_trajectory_queue, &traj, portMAX_DELAY) == pdTRUE) {
            execute_trajectory(&traj);
        }
    }
}