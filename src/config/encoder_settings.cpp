#include "encoder_settings.h"

/**
 * @brief Valida os ajustes já resolvidos de um canal do encoder.
 * @details Confere o modo de leitura, a faixa de tensão, a monotonicidade da
 * tabela de correção, o tipo e a ordem do filtro e, no modo analógico, a
 * realizabilidade do corte no período do canal. Os limites de cada campo
 * continuam em valid_settings(), que valida o conjunto inteiro da bancada.
 * @param settings Ajustes de um canal.
 * @return true quando o canal pode ser aplicado ao driver; false caso contrário.
 */
bool valid_encoder_settings(const EncoderSettings & settings)
{
    if ((settings.read_mode != ReadMode::ANALOG && settings.read_mode != ReadMode::I2C) ||
        settings.oversampling == 0 || settings.min_mv >= settings.max_mv)
        return false;

    const int64_t minimum_mv = settings.min_mv;
    int64_t previous_mv = minimum_mv * 32;
    for (std::size_t index = 0; index <= settings.adc_correction_mv.size(); ++index)
    {
        const int correction =
          index < settings.adc_correction_mv.size() ? settings.adc_correction_mv[index] : 0;
        const int64_t voltage_mv =
          minimum_mv * 32 +
          (static_cast<int64_t>(settings.max_mv) - settings.min_mv) * static_cast<int>(index + 1) +
          static_cast<int64_t>(correction) * 32;
        if (correction < -120 || correction > 120 || voltage_mv <= previous_mv)
            return false;
        previous_mv = voltage_mv;
    }

    if ((settings.filter_type == FilterType::IIR &&
         settings.filter_order > LowPassFilter::maximum_iir_order) ||
        (settings.filter_type == FilterType::FIR && settings.filter_order < 2))
        return false;

    return settings.read_mode == ReadMode::I2C ||
           LowPassFilter::can_configure(settings.filter_type,
                                        settings.filter_order,
                                        settings.filter_cutoff_hz,
                                        settings.period_us);
}
