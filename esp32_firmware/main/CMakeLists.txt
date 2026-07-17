idf_component_register(SRCS "main.c" "tasks/motor.c" "tasks/motor_functions.c"
                    INCLUDE_DIRS "tasks"
                    REQUIRES stepper driver)
