#pragma once

#include <esp_err.h>

#include <cstdint>

#include "config/encoder_settings.h"

struct AngleSample
{
    float angle_rad = 0.0F;
    // Ângulo da interface selecionada, após calibração/zero/sentido e antes do IIR/FIR.
    // Identificação e FOC usam este campo; i2c_angle_rad é referência de telemetria.
    float raw_angle_rad = 0.0F;
    int64_t time_us = 0;
    bool valid = false;
    esp_err_t error = ESP_ERR_INVALID_STATE;
    int voltage_mv = -1;  // Disponível apenas no modo analógico.
    // Registradores não lidos recebem -1.
    const char * stage = "INIT";
    int config_register = -1;
    int magnet_status = -1;
    float i2c_angle_rad = 0.0F;
    int64_t i2c_time_us = 0;
    bool i2c_valid = false;
    esp_err_t i2c_error = ESP_ERR_INVALID_STATE;
};

struct EncoderSamples
{
    AngleSample pendulum;
    AngleSample motor;
    ReadMode read_mode = ReadMode::ANALOG;
    uint32_t sequence = 0;
    uint32_t pendulum_missed_periods = 0;
    uint32_t motor_missed_periods = 0;
};

struct TelemetryFrame
{
    EncoderSamples samples;
    uint32_t sequence = 0;
    int64_t time_us = 0;
};
