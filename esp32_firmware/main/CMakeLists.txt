idf_component_register(SRCS "main.c" "tasks/motor.c" "tasks/uart_rx.c"
                    INCLUDE_DIRS "tasks"
                    REQUIRES driver)
