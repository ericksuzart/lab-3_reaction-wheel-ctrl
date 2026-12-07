#pragma once

#include <esp_err.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

#include "config/motor_command.h"

enum class MotorFault : uint8_t
{
    NONE,
    NOT_READY,
    INVALID_SAMPLE,
    STALE_SAMPLE,
    SAMPLE_TIMING,
    CONTROL_TIMING,
    WHEEL_LIMIT,
    ADC,
    CURRENT_LIMIT,
    PWM,
    POLE_PAIRS,
    ROTOR_MOVED,
    RESISTANCE,
    INDUCTANCE,
    KV_TIMEOUT,
    KV_SIGNAL,
    ENCODER_CONFIG_READ,
    ENCODER_CONFIG_WRITE,
    ENCODER_CONFIG_VERIFY,
    ENCODER_SETTLING,
    ENCODER_ADC,
    ENCODER_ADC_RANGE,
    ENCODER_ADC_SATURATED,
    ENCODER_STATUS,
    ENCODER_MAGNET,
    CURRENT_ALIGNMENT,
    BRIDGE_ENABLE,
    SPIN_STALL
};

enum class InductanceStatus : uint8_t
{
    NONE,
    COLLECTING,
    ACCEPTED,
    SIGNAL_LOW,
    SETTLED,
    TIMING,
    PWM,
    INCONSISTENT,
    RANGE
};

struct InductanceDiagnostic
{
    uint8_t axis = 0;  // 0: inativo; 1: d; 2: q.
    InductanceStatus status = InductanceStatus::NONE;
    uint8_t attempts = 0;
    uint8_t batches = 0;
    uint16_t delay_us = 0;
    int32_t pulse_us = 0;
    float baseline_a = 0;
    float response_a = 0;
    float ratio = 0;
};

struct MotorDiagnostic
{
    int64_t time_us = 0;
    MotorFault fault = MotorFault::NONE;
    uint8_t stage = 0;
    esp_err_t error = ESP_OK;
    int32_t sample_age_us = 0;
    int32_t sample_interval_us = 0;
    int32_t control_interval_us = 0;
    int32_t sample_limit_us = 0;
    bool currents_valid = false;
    float phase_a_a = 0;
    float phase_b_a = 0;
    float phase_c_a = 0;
    float current_limit_a = 0;
    int16_t adc_voltage_a_mv = -1;
    int16_t adc_voltage_b_mv = -1;
    int16_t offset_a_mv = -1;
    int16_t offset_b_mv = -1;
    InductanceDiagnostic inductance;
};

// Proteção de corrente sobre o módulo das três fases medidas.
inline bool currents_within_limit(const MotorDiagnostic & diagnostic)
{
    return std::max({std::abs(diagnostic.phase_a_a),
                     std::abs(diagnostic.phase_b_a),
                     std::abs(diagnostic.phase_c_a)}) <= diagnostic.current_limit_a;
}

// Satura uma diferença temporal na largura usada pelos diagnósticos.
inline int32_t bounded_time_us(int64_t time_us)
{
    return static_cast<int32_t>(std::clamp<int64_t>(
      time_us, std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::max()));
}

struct MotorIdentification
{
    // 0: offsets; 1: parado; 2–4: polos; 5: pronto; 6–8: R/L; 9: KV;
    // 10: concluído; 11: falhou; 12: cancelado; 13–14: teste de acionamento/início e fim.
    uint8_t stage = 0;
    uint8_t progress = 0;
    esp_err_t error = ESP_OK;
    int32_t pole_pairs = 0;
    int32_t resistance_mohm = 0;
    int32_t inductance_d_uh = 0;
    int32_t inductance_q_uh = 0;
    int32_t kv_milli = 0;
    int32_t torque_constant_unm_a = 0;
};

struct MotorDriveDiagnostic
{
    int64_t time_us = 0;
    bool enable_requested = false;
    bool enable_level = false;
    uint16_t duty_a = 0;
    uint16_t duty_b = 0;
    uint16_t duty_c = 0;
    float voltage_d_v = 0;
    float voltage_q_v = 0;
    int64_t previous_sample_time_us = 0;
    float previous_angle_rad = 0;
    float sample_angle_rad = 0;
    float speed_rad_s = 0;
    bool sample_valid = false;
};

enum class ControlFault : uint8_t
{
    NONE,
    INVALID_SAMPLE,
    STALE_SAMPLE,
    SAMPLE_SKEW,
    SAMPLE_TIMING,
    PENDULUM_LIMIT,
    WHEEL_LIMIT,
    DRIVER,
    CONNECTION_TIMEOUT,
    CONTROL_TIMING
};

struct ControlState
{
    float pendulum_angle_rad = 0.0F;
    float pendulum_speed_rad_s = 0.0F;
    float wheel_speed_rad_s = 0.0F;  // Relativa à haste, como medido no encoder do motor.
    float torque_nm = 0.0F;
    bool ready = false;
    bool enabled = false;
    ControlFault fault = ControlFault::NONE;
    float balance_reference_rad = 0.0F;
    float balance_validated_reference_rad = 0.0F;
    float balance_wheel_mean_rad_s = 0.0F;
    float balance_wheel_rms_rad_s = 0.0F;
    // 0: desligado; 1: medindo base; 2: ajustando; 3: validado; 4: limite; 5: pausado.
    uint8_t balance_phase = 0;
};

struct ControlFrame
{
    int64_t time_us = 0;
    ControlState state;
    bool calibrating = false;
    bool calibrated = false;
    esp_err_t driver_error = ESP_OK;
    float target_current_a = 0;
    float current_d_a = 0;
    float current_q_a = 0;
    uint32_t missed_periods = 0;
    MotorIdentification identification;
    MotorDiagnostic motor_diagnostic;
    MotorDriveDiagnostic motor_drive_diagnostic;
    MotorCommand motion;
    float motor_position_rad = 0;
    float motor_speed_rad_s = 0;
    float motor_torque_nm = 0;
    uint8_t balance_save_state = 0;
    esp_err_t balance_save_error = ESP_OK;
};
