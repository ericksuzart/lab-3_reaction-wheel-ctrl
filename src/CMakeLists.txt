# GPIO0 seleciona o boot antes da aplicação. Rejeitar seu uso antes de compilar.
foreach(gpio_config IN ITEMS
    BLINK_GPIO ENCODER1_ADC_GPIO ENCODER2_ADC_GPIO
    M0_IN1_GPIO M0_IN2_GPIO M0_IN3_GPIO M0_EN_GPIO
    M1_IN1_GPIO M1_IN2_GPIO M1_IN3_GPIO M1_EN_GPIO
    M0_OUT1_CS_GPIO M0_OUT2_CS_GPIO M1_OUT1_CS_GPIO M1_OUT2_CS_GPIO
    SDA_0_GPIO SCL_0_GPIO SDA_1_GPIO SCL_1_GPIO TXD_GPIO RXD_GPIO I_0_GPIO I_1_GPIO
    ESP_CONSOLE_UART_TX_GPIO ESP_CONSOLE_UART_RX_GPIO
)
    if("${CONFIG_${gpio_config}}" STREQUAL "0")
        message(FATAL_ERROR "CONFIG_${gpio_config}: GPIO0 reservado para boot e gravação")
    endif()
endforeach()

idf_component_register(
    SRCS "main.cpp" "encoders/AS5600_driver.cpp" "filters/low_pass_filter.cpp" "storage/NVSManager.cpp"
         "telemetry/serial_protocol.cpp" "telemetry/generated/telemetry_bp.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES mks_dual_foc_v32 esp_adc esp_driver_i2c esp_driver_gpio esp_driver_uart esp_timer nvs_flash
)
