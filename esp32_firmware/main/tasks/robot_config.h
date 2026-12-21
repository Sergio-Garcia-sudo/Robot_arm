#pragma once
/*
 * Configuración única del robot. Antes estaba duplicada (y con valores
 * distintos: J1_DIR_CLOCKWISE era 0 en main.c y 1 en el archivo de la tarea).
 * Aquí se usan los valores del archivo de la tarea, que eran los que movían el robot.
 */
 
#define NUM_JOINTS 5
 
/* ---------------- Pines ---------------- */
#define STEP_MOTOR_GPIO_EN        1     // Enable de los drivers (activo en bajo)
 
#define STEP_MOTOR_GPIO_DIR_J1    11
#define STEP_MOTOR_GPIO_STEP_J1   12
 
#define STEP_MOTOR_GPIO_DIR_J2_L  4
#define STEP_MOTOR_GPIO_DIR_J2_R  6
#define STEP_MOTOR_GPIO_STEP_J2   5
 
#define STEP_MOTOR_GPIO_DIR_J3    14
#define STEP_MOTOR_GPIO_STEP_J3   13
 
#define STEP_MOTOR_GPIO_DIR_J4    18
#define STEP_MOTOR_GPIO_STEP_J4   8
 
#define STEP_MOTOR_GPIO_DIR_J5    7
#define STEP_MOTOR_GPIO_STEP_J5   16
 
/* ---------------- Mecánica ---------------- */
#define STEP_MOTOR_SPR               200
#define STEP_MOTOR_TEETH             10
#define STEP_MOTOR_J2_TEETH          14
 
#define STEP_MOTOR_OUTPUT_TEETH_J1   100
#define STEP_MOTOR_OUTPUT_TEETH_J2   77
#define STEP_MOTOR_OUTPUT_TEETH_J3   61
#define STEP_MOTOR_OUTPUT_TEETH_J4   10
#define STEP_MOTOR_OUTPUT_TEETH_J5   45
 
#define STEP_MOTOR_MICROSTEPPING     8    // J4 y J5
#define STEP_MOTOR_MICROSTEPPING_J1  16
#define STEP_MOTOR_MICROSTEPPING_J2  32
#define STEP_MOTOR_MICROSTEPPING_J3  4
 
/* ---------------- Sentido de giro ---------------- */
#define J1_DIR_CLOCKWISE             1
#define J2_L_DIR_COUNTERCLOCKWISE    1
#define J2_R_DIR_COUNTERCLOCKWISE    0
#define J3_DIR_CLOCKWISE             0
#define J4_DIR_CLOCKWISE             1
#define J5_DIR_CLOCKWISE             1
/* Ángulo positivo de MoveIt -> J1: CW, J2: R y L en CCW, J3/J4/J5: CW
   (igual que en el código original). Si un eje gira al revés, invierta su valor aquí. */
 
/* ---------------- Límites (pasos/s máximos por eje) ----------------
   Son un límite de seguridad. Si un segmento de MoveIt los excede, ese segmento
   se alarga (el movimiento se ve más lento ahí). Lo correcto es poner
   límites equivalentes en joint_limits.yaml de MoveIt para que nunca ocurra. */
#define MAX_STEP_HZ_J1  1000
#define MAX_STEP_HZ_J2  5000
#define MAX_STEP_HZ_J3  250
#define MAX_STEP_HZ_J4  500
#define MAX_STEP_HZ_J5  500
 
/* ---------------- Generador de pasos ----------------
   Frecuencia del ISR. Máximo de pasos por eje = STEPPER_TICK_HZ / 2. */
#define STEPPER_TICK_HZ 40000
 
/* ---------------- Comunicación ---------------- */
#define UART_PORT        UART_NUM_0
#define UART_BAUD        115200
#define FRAME_START      0xAA
#define FRAME_END        0xBB
#define FLOATS_PER_POINT 6           // 5 ángulos + delta_t
#define MAX_WAYPOINTS    200         // debe coincidir con el parámetro max_waypoints en ROS