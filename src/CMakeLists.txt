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

# O Dockerfile fornece bitproto. Regera os codecs quando o esquema muda.
if(NOT CMAKE_SCRIPT_MODE_FILE)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/../proto/telemetry.bitproto"
        "${CMAKE_CURRENT_SOURCE_DIR}/../scripts/generate_protocol.py")
    execute_process(
        COMMAND "${PYTHON}" "${CMAKE_CURRENT_SOURCE_DIR}/../scripts/generate_protocol.py"
        RESULT_VARIABLE protocol_result)
    if(NOT protocol_result EQUAL 0)
        message(FATAL_ERROR "Falha ao gerar o protocolo. Recompile dentro do Devcontainer.")
    endif()
endif()

idf_component_register(
    SRCS "main.cpp" "firmware/firmware_boot.cpp"
         "encoders/AS5600_driver.cpp" "encoders/encoder_acquisition.cpp"
         "encoders/encoder_calibration.cpp"
         "config/bench_settings.cpp" "config/encoder_settings.cpp" "filters/low_pass_filter.cpp"
         "storage/NVSManager.cpp" "storage/firmware_storage.cpp"
         "control/control_loop.cpp" "control/LqrController.cpp" "control/MotorController.cpp"
         "motor/MotorDriver.cpp"
         "motor/MotorCalibration.cpp"
         "telemetry/bench_link.cpp" "telemetry/burst_capture.cpp" "telemetry/serial_commands.cpp"
         "telemetry/serial_protocol.cpp"
         "telemetry/generated/telemetry_bp.c"
    INCLUDE_DIRS "." "${CMAKE_CURRENT_SOURCE_DIR}/../include"
    LDFRAGMENTS "linker.lf"
    PRIV_REQUIRES mks_dual_foc_v32 esp_adc esp_driver_i2c esp_driver_gpio esp_driver_uart esp_driver_ledc esp_timer nvs_flash
)
