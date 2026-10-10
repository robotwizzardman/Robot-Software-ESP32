
idf_component_register(
    SRCS
        "app_main.cpp"
       
        "spi_init.cpp"
        "tasks.cpp"
        "tlc5947.cpp"
        "adc_init.cpp"
        "analog_angle_input.cpp"
        "encoder_input.cpp"
        "gpio_init.cpp"
        "pca9685_servo.cpp"
    INCLUDE_DIRS "."
)
