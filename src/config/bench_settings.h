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
};

static_assert(sizeof(BenchSettings) == 22 * sizeof(uint32_t),
              "Atualizar a versão NVS ao mudar o registro");
// Registros anteriores podem ser lidos no prefixo; os campos novos conservam seus defaults.
static_assert(offsetof(BenchSettings, filter_type) == 18 * sizeof(uint32_t));
static_assert(offsetof(BenchSettings, motor_supply_mv) == 20 * sizeof(uint32_t));
static_assert(offsetof(BenchSettings, pendulum_filter_cutoff_hz) == 21 * sizeof(uint32_t));

inline std::array<int32_t, 21> settings_values(const BenchSettings & settings)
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
            static_cast<int32_t>(settings.pendulum_filter_cutoff_hz)};
}

inline BenchSettings settings_from_values(ReadMode mode, const std::array<int32_t, 21> & values)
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
            unsigned_value(20)};
}

inline bool valid_settings(const BenchSettings & settings)
{
    constexpr std::array<int32_t, 21> minimum = {
      1000, 1000, 10000, 10, 1, 1, 1000, -500, 1, 0, 0, -500, 1, 0, 0, 0, 5, 0, 1, 12000, 1};
    constexpr std::array<int32_t, 21> maximum = {
      1000000, 1000000, 400000, 1000, 64, 1000,  1200, 4000, 4000,  359999, 1,
      4000,    4000,    359999, 1,    1,  10000, 1,    64,   24000, 1000};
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
