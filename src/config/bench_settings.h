#pragma once

#include <array>
#include <cstdint>

#include "config/encoder_settings.h"
#include "filters/low_pass_filter.h"

// Valores iniciais de bancada; os ajustes entram pela serial, não pelo Kconfig.
struct BenchSettings
{
    ReadMode read_mode = ReadMode::ANALOG;
    uint32_t motor_period_us = 5000;
    uint32_t pendulum_period_us = 10000;
    uint32_t i2c_hz = 400000;
    uint32_t i2c_timeout_ms = 20;
    uint32_t oversampling = 8;
    uint32_t motor_filter_cutoff_hz = 20;
    uint32_t adc_vref_mv = 1100;
    // Extremos efetivos da conversão ADC; a extrapolação pode superar 3300 mV.
    int32_t motor_min_mv = 330;
    int32_t motor_max_mv = 2970;
    uint32_t motor_zero_mdeg = 0;
    uint32_t motor_reverse = 0;
    // A haste também usa OUT REDUCED (10–90% VCC) no modo analógico.
    int32_t pendulum_min_mv = 330;
    int32_t pendulum_max_mv = 2970;
    uint32_t pendulum_zero_mdeg = 0;
    uint32_t pendulum_reverse = 0;
    uint32_t telemetry_enabled = 1;
    uint32_t telemetry_period_ms = 5;
    FilterType filter_type = FilterType::IIR;
    uint32_t filter_order = 1;
    uint32_t motor_supply_mv = 12000;  // Tensão da fonte informada pela bancada, não medida.
    uint32_t pendulum_filter_cutoff_hz = 10;
    int32_t control_period_us = 5000;
    int32_t sample_timeout_us = 30000;
    int32_t sample_skew_us = 15000;
    int32_t pendulum_limit_mdeg = 15000;
    int32_t wheel_limit_mrad_s = 100000;
    int32_t lqr_angle_gain_micro = 0;
    int32_t lqr_pendulum_rate_gain_micro = 0;
    int32_t lqr_wheel_rate_gain_micro = 0;
    int32_t torque_limit_unm = 10000;
    int32_t torque_constant_unm_a = 0;
    int32_t current_limit_ma = 250;
    int32_t motor_voltage_limit_mv = 2000;
    int32_t alignment_voltage_mv = 500;
    int32_t current_kp_milli = 1000;
    int32_t current_ki_milli = 100000;
    int32_t command_timeout_ms = 1000;
    int32_t motor_pole_pairs = 0;
    int32_t motor_resistance_mohm = 0;
    int32_t motor_inductance_d_uh = 0;
    int32_t motor_inductance_q_uh = 0;
    int32_t motor_kv_milli = 0;
    // Desvio em mV da reta min/max, a cada 11,25°. Zero conserva a conversão linear.
    std::array<int8_t, 31> motor_adc_correction_mv{};
    std::array<int8_t, 31> pendulum_adc_correction_mv{};
    uint32_t motor_rate_cutoff_hz = 20;
    uint32_t pendulum_rate_cutoff_hz = 10;
    uint32_t balance_adaptation_enabled = 0;
    uint32_t balance_adaptation_time_ms = 5000;
    // Reservado para o layout da NVS: o limite do equilíbrio adaptativo segue
    // pendulum_limit_mdeg, o mesmo limite que encerra o LQR.
    uint32_t balance_max_offset_mdeg = 2000;
    uint32_t balance_max_rate_mdeg_s = 100;
};

static_assert(sizeof(BenchSettings) == 65 * sizeof(uint32_t),
              "Mudanças de layout exigem uma nova chave NVS");

// Projeta os ajustes de bancada em cada canal do encoder: o driver não
// conhece os papéis motor/haste e recebe as fases de manutenção já resolvidas.
EncoderSettings motor_encoder_settings(const BenchSettings & settings);

EncoderSettings pendulum_encoder_settings(const BenchSettings & settings);

std::array<int32_t, 48> settings_values(const BenchSettings & settings);

BenchSettings settings_from_values(ReadMode mode, const std::array<int32_t, 48> & values);

bool valid_settings(const BenchSettings & settings);
