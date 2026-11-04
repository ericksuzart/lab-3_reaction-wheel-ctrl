#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "filters/low_pass_filter.h"

enum class ReadMode : uint32_t
{
    ANALOG,
    I2C
};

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
    int32_t pendulum_min_mv = 0;
    int32_t pendulum_max_mv = 3300;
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
    uint32_t balance_max_offset_mdeg = 2000;
    uint32_t balance_max_rate_mdeg_s = 100;
};

static_assert(sizeof(BenchSettings) == 65 * sizeof(uint32_t),
              "Atualizar a versão NVS ao mudar o registro");
// Registros anteriores podem ser lidos no prefixo; os campos novos conservam seus defaults.
static_assert(offsetof(BenchSettings, filter_type) == 18 * sizeof(uint32_t));
static_assert(offsetof(BenchSettings, motor_supply_mv) == 20 * sizeof(uint32_t));
static_assert(offsetof(BenchSettings, pendulum_filter_cutoff_hz) == 21 * sizeof(uint32_t));

inline std::array<int32_t, 48> settings_values(const BenchSettings & settings)
{
    return {static_cast<int32_t>(settings.motor_period_us),
            static_cast<int32_t>(settings.pendulum_period_us),
            static_cast<int32_t>(settings.i2c_hz),
            static_cast<int32_t>(settings.i2c_timeout_ms),
            static_cast<int32_t>(settings.oversampling),
            static_cast<int32_t>(settings.motor_filter_cutoff_hz),
            static_cast<int32_t>(settings.adc_vref_mv),
            settings.motor_min_mv,
            settings.motor_max_mv,
            static_cast<int32_t>(settings.motor_zero_mdeg),
            static_cast<int32_t>(settings.motor_reverse),
            settings.pendulum_min_mv,
            settings.pendulum_max_mv,
            static_cast<int32_t>(settings.pendulum_zero_mdeg),
            static_cast<int32_t>(settings.pendulum_reverse),
            static_cast<int32_t>(settings.telemetry_enabled),
            static_cast<int32_t>(settings.telemetry_period_ms),
            static_cast<int32_t>(settings.filter_type),
            static_cast<int32_t>(settings.filter_order),
            static_cast<int32_t>(settings.motor_supply_mv),
            static_cast<int32_t>(settings.pendulum_filter_cutoff_hz),
            settings.control_period_us,
            settings.sample_timeout_us,
            settings.sample_skew_us,
            settings.pendulum_limit_mdeg,
            settings.wheel_limit_mrad_s,
            settings.lqr_angle_gain_micro,
            settings.lqr_pendulum_rate_gain_micro,
            settings.lqr_wheel_rate_gain_micro,
            settings.torque_limit_unm,
            settings.torque_constant_unm_a,
            settings.current_limit_ma,
            settings.motor_voltage_limit_mv,
            settings.alignment_voltage_mv,
            settings.current_kp_milli,
            settings.current_ki_milli,
            settings.command_timeout_ms,
            settings.motor_pole_pairs,
            settings.motor_resistance_mohm,
            settings.motor_inductance_d_uh,
            settings.motor_inductance_q_uh,
            settings.motor_kv_milli,
            static_cast<int32_t>(settings.motor_rate_cutoff_hz),
            static_cast<int32_t>(settings.pendulum_rate_cutoff_hz),
            static_cast<int32_t>(settings.balance_adaptation_enabled),
            static_cast<int32_t>(settings.balance_adaptation_time_ms),
            static_cast<int32_t>(settings.balance_max_offset_mdeg),
            static_cast<int32_t>(settings.balance_max_rate_mdeg_s)};
}

inline BenchSettings settings_from_values(ReadMode mode, const std::array<int32_t, 48> & values)
{
    const auto unsigned_value = [&values](std::size_t index) {
        return static_cast<uint32_t>(values[index]);
    };
    return {mode,
            unsigned_value(0),
            unsigned_value(1),
            unsigned_value(2),
            unsigned_value(3),
            unsigned_value(4),
            unsigned_value(5),
            unsigned_value(6),
            values[7],
            values[8],
            unsigned_value(9),
            unsigned_value(10),
            values[11],
            values[12],
            unsigned_value(13),
            unsigned_value(14),
            unsigned_value(15),
            unsigned_value(16),
            static_cast<FilterType>(values[17]),
            unsigned_value(18),
            unsigned_value(19),
            unsigned_value(20),
            values[21],
            values[22],
            values[23],
            values[24],
            values[25],
            values[26],
            values[27],
            values[28],
            values[29],
            values[30],
            values[31],
            values[32],
            values[33],
            values[34],
            values[35],
            values[36],
            values[37],
            values[38],
            values[39],
            values[40],
            values[41], {}, {}, unsigned_value(42), unsigned_value(43),
            unsigned_value(44), unsigned_value(45), unsigned_value(46), unsigned_value(47)};
}

inline bool valid_settings(const BenchSettings & settings)
{
    for (bool motor : {false, true})
    {
        const int64_t minimum_mv = motor ? settings.motor_min_mv : settings.pendulum_min_mv;
        const int64_t maximum_mv = motor ? settings.motor_max_mv : settings.pendulum_max_mv;
        const auto & corrections = motor ? settings.motor_adc_correction_mv
                                        : settings.pendulum_adc_correction_mv;
        int64_t previous_mv = minimum_mv * 32;
        for (std::size_t index = 0; index <= corrections.size(); ++index)
        {
            const int correction = index < corrections.size() ? corrections[index] : 0;
            const int64_t voltage_mv = minimum_mv * 32 +
                                   (maximum_mv - minimum_mv) * static_cast<int>(index + 1) +
                                   correction * 32;
            if (correction < -120 || correction > 120 || voltage_mv <= previous_mv)
                return false;
            previous_mv = voltage_mv;
        }
    }
    constexpr std::array<int32_t, 48> minimum = {
      1000, 1000, 10000, 10,   1,          1,          1000,       -500, 1,     0,  0,
      -500, 1,    0,     0,    0,          5,          0,          1,    12000, 1,  1000,
      2000, 1000, 1000,  1000, -100000000, -100000000, -100000000, 1,    0,     10, 100,
      100,  1,    0,     100,  0,          0,          0,          0,    0, 1, 1, 0, 5000, 100, 1};
    constexpr std::array<int32_t, 48> maximum = {
      1000000,   1000000,   400000,  1000,    64,      1000,    1200,  4000,   4000,
      359999,    1,         4000,    4000,    359999,  1,       1,     10000,  1,
      64,        24000,     1000,    100000,  200000,  200000,  45000, 500000, 100000000,
      100000000, 100000000, 1000000, 1000000, 3000,    12000,   3000,  100000, 10000000,
      10000,     64,        1000000, 1000000, 1000000, 10000000, 1000, 1000,
      1, 120000, 5000, 200};
    const auto values = settings_values(settings);

    for (std::size_t index = 0; index < values.size(); ++index)
        if (values[index] < minimum[index] || values[index] > maximum[index])
            return false;

    if ((settings.read_mode != ReadMode::ANALOG && settings.read_mode != ReadMode::I2C) ||
        settings.motor_min_mv >= settings.motor_max_mv ||
        settings.pendulum_min_mv >= settings.pendulum_max_mv ||
        (settings.filter_type == FilterType::IIR && settings.filter_order > 3) ||
        (settings.filter_type == FilterType::FIR && settings.filter_order < 2))
    {
        return false;
    }

    if (settings.motor_voltage_limit_mv > static_cast<int32_t>(settings.motor_supply_mv / 2) ||
        settings.alignment_voltage_mv > settings.motor_voltage_limit_mv)
        return false;

    // O I2C conserva a leitura direta; estes limites dependem da aquisição analógica.
    return settings.read_mode == ReadMode::I2C ||
           (LowPassFilter::can_configure(settings.filter_type,
                                         settings.filter_order,
                                         settings.motor_filter_cutoff_hz,
                                         settings.motor_period_us) &&
            LowPassFilter::can_configure(settings.filter_type,
                                         settings.filter_order,
                                         settings.pendulum_filter_cutoff_hz,
                                         settings.pendulum_period_us));
}
