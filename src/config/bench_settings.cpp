#include "bench_settings.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace
{
// Fases fixas da manutenção I2C na grade absoluta de 100 ms. Abaixo de 2 ms a
// referência I2C sai do passe e usa 25/75 ms; as conferências de CONF ficam em
// 0/50 ms. As fases dos dois canais são cruzadas para não somar transações no
// mesmo passe de aquisição. Em períodos >= 2 ms a referência roda no passe.
constexpr int64_t motor_reference_phase_us = 25000;
constexpr int64_t pendulum_reference_phase_us = 75000;
constexpr int64_t motor_config_phase_us = 0;
constexpr int64_t pendulum_config_phase_us = 50000;

/**
 * @brief Projeta os ajustes de bancada em um dos canais do encoder.
 * @details A escolha de qual metade dos ajustes pertence a cada encoder e as
 * fases fixas da manutenção I2C ficam neste módulo, não no driver. Na grade de
 * 100 ms elas separam as conferências de CONF e, abaixo de 2 ms, as leituras da
 * referência que sai do passe.
 * @param settings Ajustes de bancada.
 * @param motor Verdadeiro para o encoder do motor e falso para o da haste.
 * @return Configuração do canal com todos os valores já selecionados.
 */
EncoderSettings channel_settings(const BenchSettings & settings, bool motor)
{
    EncoderSettings channel;
    channel.read_mode = settings.read_mode;
    channel.i2c_hz = settings.i2c_hz;
    channel.i2c_timeout_ms = settings.i2c_timeout_ms;
    channel.oversampling = settings.oversampling;
    channel.adc_vref_mv = settings.adc_vref_mv;
    channel.filter_type = settings.filter_type;
    channel.filter_order = settings.filter_order;
    channel.period_us = motor ? settings.motor_period_us : settings.pendulum_period_us;
    channel.filter_cutoff_hz =
      motor ? settings.motor_filter_cutoff_hz : settings.pendulum_filter_cutoff_hz;
    channel.min_mv = motor ? settings.motor_min_mv : settings.pendulum_min_mv;
    channel.max_mv = motor ? settings.motor_max_mv : settings.pendulum_max_mv;
    channel.zero_mdeg = motor ? settings.motor_zero_mdeg : settings.pendulum_zero_mdeg;
    channel.reverse = (motor ? settings.motor_reverse : settings.pendulum_reverse) != 0;
    channel.adc_correction_mv =
      motor ? settings.motor_adc_correction_mv : settings.pendulum_adc_correction_mv;
    channel.schedule.reference_phase_us =
      motor ? motor_reference_phase_us : pendulum_reference_phase_us;
    channel.schedule.config_phase_us = motor ? motor_config_phase_us : pendulum_config_phase_us;
    // Referências alternadas: cada passe paga no máximo uma transação de
    // comparação (~390 us a 400 kHz).
    channel.schedule.stagger_reference = !motor;
    return channel;
}
}  // namespace

/**
 * @brief Resolve os ajustes do encoder do motor.
 * @param settings Ajustes de bancada.
 * @return Configuração do canal do motor.
 */
EncoderSettings motor_encoder_settings(const BenchSettings & settings)
{
    return channel_settings(settings, true);
}

/**
 * @brief Resolve os ajustes do encoder da haste.
 * @param settings Ajustes de bancada.
 * @return Configuração do canal da haste.
 */
EncoderSettings pendulum_encoder_settings(const BenchSettings & settings)
{
    return channel_settings(settings, false);
}

/**
 * @brief Converte os ajustes para os 48 valores da ordem fixa do protocolo.
 * @param settings Ajustes de bancada a converter.
 * @return Valores em unidades do protocolo, na ordem de settings_from_values().
 */
std::array<int32_t, 48> settings_values(const BenchSettings & settings)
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

/**
 * @brief Reconstrói os ajustes a partir dos 48 valores do protocolo.
 * @param mode Modo de leitura indicado no quadro de ajustes.
 * @param values Valores na ordem fixa do protocolo (settings_values()).
 * @return Ajustes com as curvas de correção ADC zeradas para a bancada.
 */
BenchSettings settings_from_values(ReadMode mode, const std::array<int32_t, 48> & values)
{
    return {mode,
            static_cast<uint32_t>(values[0]),
            static_cast<uint32_t>(values[1]),
            static_cast<uint32_t>(values[2]),
            static_cast<uint32_t>(values[3]),
            static_cast<uint32_t>(values[4]),
            static_cast<uint32_t>(values[5]),
            static_cast<uint32_t>(values[6]),
            values[7],
            values[8],
            static_cast<uint32_t>(values[9]),
            static_cast<uint32_t>(values[10]),
            values[11],
            values[12],
            static_cast<uint32_t>(values[13]),
            static_cast<uint32_t>(values[14]),
            static_cast<uint32_t>(values[15]),
            static_cast<uint32_t>(values[16]),
            static_cast<FilterType>(values[17]),
            static_cast<uint32_t>(values[18]),
            static_cast<uint32_t>(values[19]),
            static_cast<uint32_t>(values[20]),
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
            values[41],
            {},
            {},
            static_cast<uint32_t>(values[42]),
            static_cast<uint32_t>(values[43]),
            static_cast<uint32_t>(values[44]),
            static_cast<uint32_t>(values[45]),
            static_cast<uint32_t>(values[46]),
            static_cast<uint32_t>(values[47])};
}

namespace
{
struct SettingLimit
{
    int32_t minimum;
    int32_t maximum;
};

// Ordem de settings_values(): cada linha é {mínimo, máximo}.
constexpr std::array<SettingLimit, 48> limits = {{
  {1000, 1000000},          // motor_period_us
  {1000, 1000000},          // pendulum_period_us
  {10000, 400000},          // i2c_hz
  {10, 1000},               // i2c_timeout_ms
  {1, 64},                  // oversampling
  {1, 1000},                // motor_filter_cutoff_hz
  {1000, 1200},             // adc_vref_mv
  {-500, 4000},             // motor_min_mv
  {1, 4000},                // motor_max_mv
  {0, 359999},              // motor_zero_mdeg
  {0, 1},                   // motor_reverse
  {-500, 4000},             // pendulum_min_mv
  {1, 4000},                // pendulum_max_mv
  {0, 359999},              // pendulum_zero_mdeg
  {0, 1},                   // pendulum_reverse
  {0, 1},                   // telemetry_enabled
  {2, 10000},               // telemetry_period_ms
  {0, 2},                   // filter_type
  {1, 64},                  // filter_order
  {12000, 24000},           // motor_supply_mv
  {1, 1000},                // pendulum_filter_cutoff_hz
  {100, 100000},            // control_period_us
  {2000, 200000},           // sample_timeout_us
  {1000, 200000},           // sample_skew_us
  {1000, 45000},            // pendulum_limit_mdeg
  {1000, 500000},           // wheel_limit_mrad_s
  {-100000000, 100000000},  // lqr_angle_gain_micro
  {-100000000, 100000000},  // lqr_pendulum_rate_gain_micro
  {-100000000, 100000000},  // lqr_wheel_rate_gain_micro
  {1, 1000000},             // torque_limit_unm
  {0, 1000000},             // torque_constant_unm_a
  {10, 3000},               // current_limit_ma
  {100, 12000},             // motor_voltage_limit_mv
  {100, 3000},              // alignment_voltage_mv
  {1, 100000},              // current_kp_milli
  {0, 10000000},            // current_ki_milli
  {100, 10000},             // command_timeout_ms
  {0, 64},                  // motor_pole_pairs
  {0, 1000000},             // motor_resistance_mohm
  {0, 1000000},             // motor_inductance_d_uh
  {0, 1000000},             // motor_inductance_q_uh
  {0, 10000000},            // motor_kv_milli
  {1, 1000},                // motor_rate_cutoff_hz
  {1, 1000},                // pendulum_rate_cutoff_hz
  {0, 1},                   // balance_adaptation_enabled
  {1000, 120000},           // balance_adaptation_time_ms
  {100, 45000},             // balance_max_offset_mdeg
  {1, 3000},                // balance_max_rate_mdeg_s
}};

}  // namespace

/**
 * @brief Valida os ajustes do conjunto de bancada.
 * @details Confere a faixa de cada campo do protocolo, os limites de tensão e a
 * validade dos dois canais já resolvidos (curvas ADC, filtros e modo).
 * @param settings Ajustes de bancada a validar.
 * @return true quando o conjunto é aceito; false caso contrário.
 */
bool valid_settings(const BenchSettings & settings)
{
    if (!valid_encoder_settings(motor_encoder_settings(settings)) ||
        !valid_encoder_settings(pendulum_encoder_settings(settings)))
        return false;

    const auto values = settings_values(settings);

    for (std::size_t index = 0; index < values.size(); ++index)
        if (values[index] < limits[index].minimum || values[index] > limits[index].maximum)
            return false;

    if (settings.motor_voltage_limit_mv > static_cast<int32_t>(settings.motor_supply_mv / 2) ||
        settings.alignment_voltage_mv > settings.motor_voltage_limit_mv)
    {
        return false;
    }

    return true;
}
