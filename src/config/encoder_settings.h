#pragma once

#include <array>
#include <cstdint>

#include "filters/low_pass_filter.h"

enum class ReadMode : uint32_t
{
    ANALOG,
    I2C
};

// Fases da manutenção I2C na grade absoluta de 100 ms. São fixas por canal e
// não são ajuste de bancada: a projeção de bench_settings as define.
struct EncoderSchedule
{
    int64_t reference_phase_us = 0;  // Referência fora do passe (abaixo de 2 ms).
    int64_t config_phase_us = 0;     // Conferência do registrador CONF.
    bool stagger_reference = false;  // Alterna a referência no passe com o outro canal.
};

// Configuração de um canal de encoder já resolvida pela bancada. O driver
// AS5600 aplica estes valores sem escolher entre motor e haste. Os valores de
// boot são sempre sobrescritos pela projeção de bench_settings.
struct EncoderSettings
{
    ReadMode read_mode = ReadMode::ANALOG;
    uint32_t i2c_hz = 400000;
    uint32_t i2c_timeout_ms = 20;
    uint32_t oversampling = 8;
    uint32_t adc_vref_mv = 1100;
    FilterType filter_type = FilterType::IIR;
    uint32_t filter_order = 1;
    // Período nominal, corte, faixa, zero e sentido do canal.
    uint32_t period_us = 5000;
    uint32_t filter_cutoff_hz = 20;
    int32_t min_mv = 330;
    int32_t max_mv = 2970;
    uint32_t zero_mdeg = 0;
    bool reverse = false;
    std::array<int8_t, 31> adc_correction_mv{};
    EncoderSchedule schedule;
};

bool valid_encoder_settings(const EncoderSettings & settings);
