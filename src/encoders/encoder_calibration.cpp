#include "encoder_calibration.h"

#include <algorithm>
#include <cmath>

#include "encoders/angle_math.h"

namespace
{
// Limites da curva: a tensão precisa acompanhar o I2C dentro da faixa do ADC.
constexpr double minimum_span_mv = 1000.0;
constexpr double maximum_span_mv = 4500.0;
constexpr double maximum_residual_fraction = 0.02;
constexpr double maximum_residual_rad = 0.005;
constexpr double maximum_peak_rad = 0.015;
constexpr double center_residual_rad = 0.2 * M_PI / 180.0;
constexpr double center_peak_rad = 0.5 * M_PI / 180.0;
constexpr double center_gain_rad = 0.03 * M_PI / 180.0;
constexpr double center_half_range_rad = 18.0 * M_PI / 180.0;
constexpr double center_required_low_rad = -14.0 * M_PI / 180.0;
constexpr double center_required_high_rad = 14.0 * M_PI / 180.0;
constexpr float maximum_curve_speed_rad_s = 2.5F;
constexpr double pendulum_curve_fraction = 0.44;

/**
 * @brief Ajusta uma reta local por mínimos quadrados em até sete pontos.
 * @param points Pontos ordenados por fração.
 * @param count Quantidade de pontos disponíveis.
 * @param fraction Fração central do ajuste.
 * @param[out] estimate Tensão estimada na fração pedida.
 * @param[out] slope Inclinação em mV por fração.
 * @return Verdadeiro quando a reta pôde ser ajustada.
 */
bool fit_nearby(const std::array<EncoderCalibration::Point, 360> & points,
                unsigned count,
                double fraction,
                double & estimate,
                double & slope)
{
    if (count == 0)
        return false;
    unsigned upper = 0;
    while (upper < count && points[upper].fraction < fraction) ++upper;
    unsigned used = std::min(7U, count);
    unsigned start = upper >= used / 2 ? upper - used / 2 : 0;
    if (start + used > count)
        start = count - used;

    double sum_x = 0.0;
    double sum_y = 0.0;
    for (unsigned index = start; index < start + used; ++index)
    {
        sum_x += points[index].fraction;
        sum_y += points[index].voltage;
    }
    const double center = sum_x / used;
    const double mean_y = sum_y / used;
    double numerator = 0.0;
    double denominator = 0.0;
    for (unsigned index = start; index < start + used; ++index)
    {
        const double dx = points[index].fraction - center;
        numerator += dx * (points[index].voltage - mean_y);
        denominator += dx * dx;
    }
    if (!(denominator > 0.0))
        return false;
    slope = numerator / denominator;
    estimate = mean_y + slope * (fraction - center);
    return std::isfinite(slope) && std::isfinite(estimate);
}

/**
 * @brief Extrapola a borda da curva a partir de até três pontos extremos.
 * @param points Pontos ordenados por fração.
 * @param count Quantidade de pontos disponíveis.
 * @param first Verdadeiro para a borda inferior; falso para a superior.
 * @param fraction Fração a extrapolar.
 * @return Tensão estimada em mV.
 */
double extrapolate_edge(const std::array<EncoderCalibration::Point, 360> & points,
                        unsigned count,
                        bool first,
                        double fraction)
{
    if (count == 0)
        return 0.0;
    const unsigned used = std::min(3U, count);
    const unsigned start = first ? 0 : count - used;
    double sum_x = 0.0;
    double sum_y = 0.0;
    for (unsigned index = start; index < start + used; ++index)
    {
        sum_x += points[index].fraction;
        sum_y += points[index].voltage;
    }
    const double center = sum_x / used;
    const double mean_y = sum_y / used;
    double numerator = 0.0;
    double denominator = 0.0;
    for (unsigned index = start; index < start + used; ++index)
    {
        const double dx = points[index].fraction - center;
        numerator += dx * (points[index].voltage - mean_y);
        denominator += dx * dx;
    }
    if (!(denominator > 0.0))
        return mean_y;
    return mean_y + (numerator / denominator) * (fraction - center);
}

/**
 * @brief Mede o resíduo angular de uma tabela de 31 correções.
 * @param points Pontos medidos e ordenados por fração.
 * @param count Quantidade de pontos.
 * @param minimum_mv Tensão mínima da reta.
 * @param span_mv Amplitude da reta em mV.
 * @param corrections Correções em mV.
 * @param[out] rms_rad Erro RMS em radianos.
 * @param[out] peak_rad Maior erro absoluto em radianos.
 * @param[out] mean_rad Erro médio em radianos, usado no alinhamento rígido I2C.
 * @return Falso quando os nós não são estritamente crescentes.
 */
bool curve_residual(const std::array<EncoderCalibration::Point, 360> & points,
                    unsigned count,
                    double minimum_mv,
                    double span_mv,
                    const std::array<int, 31> & corrections,
                    double & rms_rad,
                    double & peak_rad,
                    double & mean_rad)
{
    std::array<double, 33> knots{};
    for (unsigned index = 0; index < knots.size(); ++index)
    {
        const int correction = index == 0 || index == knots.size() - 1 ? 0 : corrections[index - 1];
        knots[index] = minimum_mv + span_mv * static_cast<double>(index) / 32.0 + correction;
        if (index != 0 && knots[index] <= knots[index - 1])
            return false;
    }

    double sum_square = 0.0;
    double sum_rad = 0.0;
    peak_rad = 0.0;
    for (unsigned point = 0; point < count; ++point)
    {
        const double voltage = points[point].voltage;
        unsigned segment = 0;
        while (segment < 31 && voltage > knots[segment + 1]) ++segment;
        const double width = knots[segment + 1] - knots[segment];
        const double fraction =
          width > 0.0 ? (static_cast<double>(segment) + (voltage - knots[segment]) / width) / 32.0
                      : static_cast<double>(segment) / 32.0;
        const double error = (fraction - points[point].fraction) * full_turn_rad;
        sum_square += error * error;
        sum_rad += error;
        peak_rad = std::max(peak_rad, std::fabs(error));
    }
    rms_rad = count > 0 ? std::sqrt(sum_square / count) : 0.0;
    mean_rad = count > 0 ? sum_rad / count : 0.0;
    return std::isfinite(rms_rad) && std::isfinite(peak_rad) && std::isfinite(mean_rad);
}

/**
 * @brief Converte uma correção arredondada para o campo de 8 bits preservando a faixa.
 * @param value Correção em mV.
 * @return Valor limitado a -128..127.
 */
int8_t correction_byte(int64_t value)
{
    return static_cast<int8_t>(std::clamp<int64_t>(value, -128, 127));
}

/**
 * @brief Ajusta a reta global, confere o resíduo e extrapola os extremos.
 * @param points Pontos medidos e ordenados por fração.
 * @param count Quantidade de pontos.
 * @param[out] out_minimum_mv Tensão mínima da reta em mV.
 * @param[out] out_maximum_mv Tensão máxima da reta em mV.
 * @param[out] out_span_mv Amplitude final da reta em mV.
 * @return Falso quando o ajuste ou o resíduo são inválidos.
 */
bool fit_curve_line(const std::array<EncoderCalibration::Point, 360> & points,
                    unsigned count,
                    double & out_minimum_mv,
                    double & out_maximum_mv,
                    double & out_span_mv)
{
    double mean_fraction = 0.0;
    double mean_voltage = 0.0;
    for (unsigned index = 0; index < count; ++index)
    {
        mean_fraction += points[index].fraction;
        mean_voltage += points[index].voltage;
    }
    mean_fraction /= count;
    mean_voltage /= count;

    double denominator = 0.0;
    double numerator = 0.0;
    for (unsigned index = 0; index < count; ++index)
    {
        const double dx = points[index].fraction - mean_fraction;
        denominator += dx * dx;
        numerator += dx * (points[index].voltage - mean_voltage);
    }
    if (!(denominator > 0.0))
        return false;
    double span_mv = numerator / denominator;
    if (!std::isfinite(span_mv) || span_mv < minimum_span_mv || span_mv > maximum_span_mv)
        return false;

    double minimum_mv = mean_voltage - span_mv * mean_fraction;
    double sum_square = 0.0;
    for (unsigned index = 0; index < count; ++index)
    {
        const double residual =
          points[index].voltage - minimum_mv - span_mv * points[index].fraction;
        sum_square += residual * residual;
    }
    if (std::sqrt(sum_square / count) > span_mv * maximum_residual_fraction)
        return false;

    if (points[0].fraction <= 0.1F)
        minimum_mv = static_cast<double>(std::lround(extrapolate_edge(points, count, true, 0.0)));
    double maximum_mv = mean_voltage + span_mv * (1.0 - mean_fraction);
    if (points[count - 1].fraction >= 0.9F)
        maximum_mv = static_cast<double>(std::lround(extrapolate_edge(points, count, false, 1.0)));
    span_mv = maximum_mv - minimum_mv;

    out_minimum_mv = minimum_mv;
    out_maximum_mv = maximum_mv;
    out_span_mv = span_mv;
    return true;
}

/**
 * @brief Monta as 31 correções por interpolação ou extrapolação da curva.
 * @param points Pontos medidos e ordenados por fração.
 * @param count Quantidade de pontos.
 * @param minimum_mv Tensão mínima da reta em mV.
 * @param span_mv Amplitude da reta em mV.
 * @param motor Verdadeiro quando a curva é do encoder do motor.
 * @param[out] corrections Correções arredondadas em mV.
 */
void build_curve_corrections(const std::array<EncoderCalibration::Point, 360> & points,
                             unsigned count,
                             double minimum_mv,
                             double span_mv,
                             bool motor,
                             std::array<int, 31> & corrections)
{
    for (unsigned index = 1; index <= 31; ++index)
    {
        const double fraction = index / 32.0;
        const double baseline_mv = minimum_mv + span_mv * fraction;
        unsigned upper = 0;
        while (upper < count && points[upper].fraction < fraction) ++upper;
        double voltage_mv = baseline_mv;
        if (upper > 0 && upper < count)
        {
            const auto & lower_point = points[upper - 1];
            const auto & upper_point = points[upper];
            const double width = upper_point.fraction - lower_point.fraction;
            if (width > 0.0)
                voltage_mv = lower_point.voltage + (upper_point.voltage - lower_point.voltage) *
                                                     (fraction - lower_point.fraction) / width;
        }
        else if (motor)
        {
            voltage_mv = extrapolate_edge(points, count, upper == 0, fraction);
        }
        corrections[index - 1] = static_cast<int>(std::lround(voltage_mv - baseline_mv));
    }
}

/**
 * @brief Grava mínimo, máximo e correções no encoder escolhido.
 * @param[out] proposed Conjunto que recebe a curva.
 * @param motor Verdadeiro para o encoder do motor.
 * @param minimum_mv Tensão mínima em mV.
 * @param maximum_mv Tensão máxima em mV.
 * @param corrections Correções em mV.
 */
void apply_curve_to_settings(BenchSettings & proposed,
                             bool motor,
                             double minimum_mv,
                             double maximum_mv,
                             const std::array<int, 31> & corrections)
{
    if (motor)
    {
        proposed.motor_min_mv = static_cast<int32_t>(std::lround(minimum_mv));
        proposed.motor_max_mv = static_cast<int32_t>(std::lround(maximum_mv));
        for (unsigned index = 0; index < corrections.size(); ++index)
            proposed.motor_adc_correction_mv[index] = correction_byte(corrections[index]);
    }
    else
    {
        proposed.pendulum_min_mv = static_cast<int32_t>(std::lround(minimum_mv));
        proposed.pendulum_max_mv = static_cast<int32_t>(std::lround(maximum_mv));
        for (unsigned index = 0; index < corrections.size(); ++index)
            proposed.pendulum_adc_correction_mv[index] = correction_byte(corrections[index]);
    }
}

}  // namespace

/**
 * @brief Prepara a coleta da curva para um encoder e uma região.
 * @details A fração angular vem sempre da referência I2C fresca, então o ajuste
 * da reta já incorpora o alinhamento ADC↔I2C da varredura.
 * @param settings Conjunto ativo usado para zero, sentido e períodos.
 * @param motor Verdadeiro para o encoder do motor.
 * @param near_center Verdadeiro para o refinamento local perto do centro.
 */
void EncoderCalibration::begin_curve(const BenchSettings & settings, bool motor, bool near_center)
{
    curve_settings = settings;
    curve_motor = motor;
    curve_near_center = near_center;
    curve_bins = {};
    curve_points = {};
    curve_forward_counts = {};
    curve_backward_counts = {};
    curve_sample_count = 0;
    curve_has_previous = false;
    curve_previous_time_us = 0;
    curve_previous_angle_rad = 0.0F;
    curve_travel_rad = 0.0;
    curve_minimum_travel_rad = 0.0;
    curve_maximum_travel_rad = 0.0;
}

/**
 * @brief Acrescenta uma amostra válida e atualiza a cobertura da coleta.
 * @param sample Amostra angular com ADC e referência I2C.
 * @return Verdadeiro quando a amostra entrou em um setor.
 */
bool EncoderCalibration::add_curve(const AngleSample & sample)
{
    if (!sample.valid || !sample.i2c_valid || sample.voltage_mv < 0)
    {
        curve_has_previous = false;
        return false;
    }

    const int64_t time_us = sample.i2c_time_us;
    if (curve_has_previous && time_us == curve_previous_time_us)
        return false;

    const float direction =
      (curve_motor ? curve_settings.motor_reverse : curve_settings.pendulum_reverse) != 0 ? -1.0F
                                                                                          : 1.0F;
    const float zero_rad = static_cast<float>(
      (curve_motor ? curve_settings.motor_zero_mdeg : curve_settings.pendulum_zero_mdeg) *
      full_turn_rad / 360000.0);
    const float angle_rad = wrap_angle(direction * sample.i2c_angle_rad + zero_rad);

    if (!curve_has_previous)
    {
        curve_previous_time_us = time_us;
        curve_previous_angle_rad = angle_rad;
        curve_has_previous = true;
        return false;
    }

    const int64_t previous_time = curve_previous_time_us;
    const float previous_angle = curve_previous_angle_rad;
    curve_previous_time_us = time_us;
    curve_previous_angle_rad = angle_rad;

    const int64_t dt_us = time_us - previous_time;
    const int64_t period_us =
      curve_motor ? curve_settings.motor_period_us : curve_settings.pendulum_period_us;
    const int64_t guard_us =
      3 *
      std::max<int64_t>(period_us, static_cast<int64_t>(curve_settings.telemetry_period_ms) * 1000);
    if (dt_us <= 0 || dt_us > guard_us)
        return false;

    const float difference = angle_difference(angle_rad, previous_angle);
    const float speed_rad_s = difference * 1000000.0F / static_cast<float>(dt_us);
    const int64_t offset_us = sample.time_us - sample.i2c_time_us;

    // O percurso conta toda amostra com intervalo válido, inclusive as que a
    // guarda de velocidade descarta da curva: a haste andou naquele trecho e o
    // requisito de curso serve para garantir que a varredura cobriu o arco.
    curve_travel_rad += difference;
    curve_minimum_travel_rad = std::min(curve_minimum_travel_rad, curve_travel_rad);
    curve_maximum_travel_rad = std::max(curve_maximum_travel_rad, curve_travel_rad);

    if (std::fabs(speed_rad_s) > maximum_curve_speed_rad_s || std::abs(offset_us) > 5000)
        return false;

    const float compensated_rad =
      angle_rad + speed_rad_s * static_cast<float>(offset_us) / 1000000.0F;
    const float fraction = wrap_angle(compensated_rad) / static_cast<float>(full_turn_rad);
    if (fraction < 0.03F || fraction > 0.97F)
        return false;
    if (curve_near_center && std::fabs(angle_difference(angle_rad, zero_rad)) >
                               static_cast<float>(center_half_range_rad))
        return false;

    const unsigned channels = curve_near_center ? curve_max_bins : curve_full_bins;
    const unsigned index =
      std::min(channels - 1, static_cast<unsigned>(fraction * static_cast<float>(channels)));
    curve_bins[index].fraction_sum += fraction;
    curve_bins[index].voltage_sum += static_cast<float>(sample.voltage_mv);
    ++curve_bins[index].count;
    ++curve_sample_count;
    if (!curve_near_center || std::fabs(speed_rad_s) <= 0.001F)
        return true;
    if (speed_rad_s > 0.0F)
        ++curve_forward_counts[index];
    else
        ++curve_backward_counts[index];
    return true;
}

/**
 * @brief Copia para o cache os setores com pelo menos cinco amostras.
 * @return Quantidade de pontos disponíveis.
 */
unsigned EncoderCalibration::curve_collect_points() const
{
    const unsigned channels = curve_near_center ? curve_max_bins : curve_full_bins;
    unsigned count = 0;
    for (unsigned index = 0; index < channels; ++index)
    {
        if (curve_bins[index].count < 5)
            continue;
        curve_points[count].fraction = curve_bins[index].fraction_sum / curve_bins[index].count;
        curve_points[count].voltage = curve_bins[index].voltage_sum / curve_bins[index].count;
        ++count;
    }
    return count;
}

/**
 * @brief Mede a cobertura em graus a partir dos pontos válidos.
 * @param count Quantidade de pontos.
 * @return Cobertura angular em graus.
 */
uint16_t EncoderCalibration::curve_coverage(unsigned count) const
{
    if (count < 2)
        return 0;
    const double fraction_span =
      static_cast<double>(curve_points[count - 1].fraction) - curve_points[0].fraction;
    return static_cast<uint16_t>(std::lround(std::clamp(fraction_span * 360.0, 0.0, 360.0)));
}

/**
 * @brief Verifica a cobertura exigida pela curva de volta completa.
 * @param count Quantidade de pontos válidos.
 * @return Verdadeiro quando a coleta permite calcular mínimo e máximo.
 */
bool EncoderCalibration::curve_ready_full(unsigned count) const
{
    const unsigned positions = curve_motor ? 24 : 16;
    const double needed_fraction = curve_motor ? 0.8 : pendulum_curve_fraction;
    if (count < positions)
        return false;
    const double fraction_span =
      static_cast<double>(curve_points[count - 1].fraction) - curve_points[0].fraction;
    if (fraction_span < needed_fraction)
        return false;
    if (curve_motor)
    {
        if (curve_points[0].fraction > 0.1F || curve_points[count - 1].fraction < 0.9F)
            return false;
        double maximum_gap = 0.0;
        for (unsigned index = 0; index + 1 < count; ++index)
            maximum_gap = std::max(
              maximum_gap,
              static_cast<double>(curve_points[index + 1].fraction) - curve_points[index].fraction);
        if (maximum_gap > 0.125)
            return false;
    }
    else
    {
        // O anteparo limita o curso da haste a menos de 180°; o percurso mínimo
        // usa a mesma fração de cobertura exigida pelo ajuste (0,44 -> 158,4°).
        const double required_travel = needed_fraction * full_turn_rad;
        if (curve_maximum_travel_rad - curve_minimum_travel_rad < required_travel)
            return false;
    }
    return true;
}

/**
 * @brief Verifica a cobertura local exigida pelo refinamento central.
 * @param count Quantidade de pontos válidos.
 * @return Verdadeiro quando há pontos nos dois sentidos ao redor do zero.
 */
bool EncoderCalibration::curve_ready_center(unsigned count) const
{
    if (count < 24)
        return false;
    const double zero_fraction = curve_settings.pendulum_zero_mdeg / 360000.0;
    double lower = 0.0;
    double upper = 0.0;
    for (unsigned index = 0; index < count; ++index)
    {
        const double offset = std::remainder(
          (static_cast<double>(curve_points[index].fraction) - zero_fraction) * full_turn_rad,
          full_turn_rad);
        if (index == 0)
        {
            lower = offset;
            upper = offset;
        }
        else
        {
            lower = std::min(lower, offset);
            upper = std::max(upper, offset);
        }
    }
    unsigned forward_bins = 0;
    unsigned backward_bins = 0;
    for (unsigned index = 0; index < curve_max_bins; ++index)
    {
        forward_bins += curve_forward_counts[index] >= 5 ? 1 : 0;
        backward_bins += curve_backward_counts[index] >= 5 ? 1 : 0;
    }
    return lower <= center_required_low_rad && upper >= center_required_high_rad &&
           forward_bins >= 20 && backward_bins >= 20;
}

/**
 * @brief Informa se a coleta já permite calcular a curva.
 * @return Verdadeiro quando a cobertura e a região são suficientes.
 */
bool EncoderCalibration::ready_curve() const
{
    const unsigned count = curve_collect_points();
    return curve_near_center ? curve_ready_center(count) : curve_ready_full(count);
}

/**
 * @brief Progresso da coleta em porcentagem, sem fechar antes da hora.
 * @return Valor entre 0 e 99, ou 100 quando pronta.
 */
uint8_t EncoderCalibration::progress_curve() const
{
    if (ready_curve())
        return 100;
    const unsigned count = curve_collect_points();
    if (count == 0)
        return 0;
    if (curve_near_center)
        return static_cast<uint8_t>(std::min(99U, count * 100U / 24U));

    const unsigned positions = curve_motor ? 24 : 16;
    const double needed_fraction = curve_motor ? 0.8 : pendulum_curve_fraction;
    const unsigned count_progress = count * 100U / positions;
    const unsigned coverage_progress = static_cast<unsigned>(std::clamp(
      static_cast<double>(curve_coverage(count)) / 360.0 / needed_fraction * 100.0, 0.0, 99.0));
    return static_cast<uint8_t>(std::min({99U, count_progress, coverage_progress}));
}

/**
 * @brief Devolve a cobertura atual da curva em graus.
 * @return Cobertura angular em graus.
 */
uint16_t EncoderCalibration::coverage_curve_deg() const
{
    return curve_coverage(curve_collect_points());
}

/**
 * @brief Calcula a curva completa ou o refinamento central.
 * @param[out] proposed Conjunto ativo com os campos do encoder atualizados.
 * @return ESP_OK ou o motivo da recusa.
 */
esp_err_t EncoderCalibration::calculate_curve(BenchSettings & proposed)
{
    if (!ready_curve())
        return ESP_ERR_INVALID_STATE;
    proposed = curve_settings;
    return curve_near_center ? curve_calculate_center(proposed) : curve_calculate_full(proposed);
}

/**
 * @brief Calcula mínimo, máximo, 31 correções e resíduo da volta completa.
 * @param[out] proposed Conjunto que recebe a curva.
 * @return ESP_OK ou o motivo da recusa.
 */
esp_err_t EncoderCalibration::curve_calculate_full(BenchSettings & proposed)
{
    const unsigned count = curve_collect_points();
    double minimum_mv = 0.0;
    double maximum_mv = 0.0;
    double span_mv = 0.0;
    if (!fit_curve_line(curve_points, count, minimum_mv, maximum_mv, span_mv))
        return ESP_ERR_INVALID_RESPONSE;

    std::array<int, 31> corrections{};
    build_curve_corrections(curve_points, count, minimum_mv, span_mv, curve_motor, corrections);

    if (span_mv < minimum_span_mv || span_mv > maximum_span_mv)
        return ESP_ERR_INVALID_ARG;
    for (int correction : corrections)
        if (correction < -120 || correction > 120)
            return ESP_ERR_INVALID_ARG;

    double rms_rad = 0.0;
    double peak_rad = 0.0;
    double mean_rad = 0.0;
    if (!curve_residual(
          curve_points, count, minimum_mv, span_mv, corrections, rms_rad, peak_rad, mean_rad))
        return ESP_ERR_INVALID_ARG;
    if (rms_rad > maximum_residual_rad || peak_rad > maximum_peak_rad)
        return ESP_ERR_INVALID_RESPONSE;

    if (std::fabs(mean_rad) > 3.0 * M_PI / 180.0)
        return ESP_ERR_INVALID_RESPONSE;
    const long shift_mv = std::lround(mean_rad * span_mv / full_turn_rad);
    minimum_mv += static_cast<double>(shift_mv);
    maximum_mv += static_cast<double>(shift_mv);
    if (!curve_residual(
          curve_points, count, minimum_mv, span_mv, corrections, rms_rad, peak_rad, mean_rad))
        return ESP_ERR_INVALID_ARG;
    if (rms_rad > maximum_residual_rad || peak_rad > maximum_peak_rad)
        return ESP_ERR_INVALID_RESPONSE;

    apply_curve_to_settings(proposed, curve_motor, minimum_mv, maximum_mv, corrections);
    return valid_settings(proposed) ? ESP_OK : ESP_ERR_INVALID_ARG;
}

/**
 * @brief Refina somente os nós cobertos perto do centro e preserva os extremos.
 * @param[out] proposed Conjunto que recebe a tabela refinada.
 * @return ESP_OK ou o motivo da recusa.
 */
esp_err_t EncoderCalibration::curve_calculate_center(BenchSettings & proposed)
{
    const unsigned count = curve_collect_points();
    const double minimum_mv = curve_settings.pendulum_min_mv;
    const double maximum_mv = curve_settings.pendulum_max_mv;
    const double span_mv = maximum_mv - minimum_mv;
    if (span_mv <= 0.0)
        return ESP_ERR_INVALID_STATE;

    std::array<int, 31> corrections{};
    for (unsigned index = 0; index < corrections.size(); ++index)
        corrections[index] = curve_settings.pendulum_adc_correction_mv[index];

    const double first_fraction = curve_points[0].fraction;
    const double last_fraction = curve_points[count - 1].fraction;
    unsigned updated = 0;
    for (unsigned index = 1; index <= 31; ++index)
    {
        const double fraction = index / 32.0;
        if (fraction < first_fraction + 2.0 / 360.0 || fraction > last_fraction - 2.0 / 360.0)
            continue;
        double estimate_mv = 0.0;
        double slope = 0.0;
        if (!fit_nearby(curve_points, count, fraction, estimate_mv, slope))
            continue;
        const double baseline_mv = minimum_mv + span_mv * fraction;
        corrections[index - 1] = static_cast<int>(std::lround(estimate_mv - baseline_mv));
        ++updated;
    }
    if (updated < 2)
        return ESP_ERR_INVALID_STATE;
    for (int correction : corrections)
        if (correction < -120 || correction > 120)
            return ESP_ERR_INVALID_ARG;

    double before_rms = 0.0;
    double before_peak = 0.0;
    double ignored_mean = 0.0;
    std::array<int, 31> previous = {};
    for (unsigned index = 0; index < previous.size(); ++index)
        previous[index] = curve_settings.pendulum_adc_correction_mv[index];
    if (!curve_residual(curve_points,
                        count,
                        minimum_mv,
                        span_mv,
                        previous,
                        before_rms,
                        before_peak,
                        ignored_mean))
        return ESP_ERR_INVALID_ARG;

    double after_rms = 0.0;
    double after_peak = 0.0;
    if (!curve_residual(curve_points,
                        count,
                        minimum_mv,
                        span_mv,
                        corrections,
                        after_rms,
                        after_peak,
                        ignored_mean))
        return ESP_ERR_INVALID_ARG;
    if (after_rms > center_residual_rad || after_peak > center_peak_rad ||
        after_rms > before_rms + center_gain_rad)
        return ESP_ERR_INVALID_RESPONSE;

    for (unsigned index = 0; index < corrections.size(); ++index)
        proposed.pendulum_adc_correction_mv[index] = correction_byte(corrections[index]);
    return valid_settings(proposed) ? ESP_OK : ESP_ERR_INVALID_ARG;
}

/**
 * @brief Inicia a coleta escolhida com o conjunto ativo.
 * @param request Encoder, modo e início/cancelamento.
 * @param settings Conjunto ativo da aquisição.
 * @param now_us Instante atual em microssegundos.
 * @return Verdadeiro quando a coleta começou.
 */
bool EncoderCalibration::start(const EncoderCalibrationRequest & request,
                               const BenchSettings & settings,
                               int64_t now_us)
{
    // O refinamento local só existe na haste; a volta completa serve aos dois.
    if (request.mode == CalibrationMode::CENTER && request.encoder != CalibrationEncoder::PENDULUM)
    {
        status = {
          request.encoder, request.mode, CalibrationState::ERROR, 0, 0, 0, ESP_ERR_INVALID_ARG};
        state = CalibrationState::ERROR;
        return false;
    }
    if (settings.read_mode != ReadMode::ANALOG)
    {
        status = {
          request.encoder, request.mode, CalibrationState::ERROR, 0, 0, 0, ESP_ERR_INVALID_STATE};
        state = CalibrationState::ERROR;
        return false;
    }

    this->request = request;
    started_us = now_us;
    proposed = settings;
    begin_curve(settings,
                request.encoder == CalibrationEncoder::MOTOR,
                request.mode == CalibrationMode::CENTER);
    timeout_us = request.mode == CalibrationMode::CENTER
                   ? 60000000
                   : (request.encoder == CalibrationEncoder::MOTOR ? 30000000 : 90000000);
    state = CalibrationState::COLLECTING;
    status = {request.encoder, request.mode, state, 0, 0, 0, 0};
    return true;
}

/**
 * @brief Alimenta a coleta e fecha o cálculo quando a cobertura termina.
 * @param samples Últimas amostras publicadas pela aquisição.
 * @param now_us Instante atual em microssegundos.
 * @return Evento produzido pela máquina de estados.
 */
EncoderCalibration::Event EncoderCalibration::update(const EncoderSamples & samples, int64_t now_us)
{
    if (state != CalibrationState::COLLECTING)
        return Event::NONE;

    const AngleSample & sample =
      request.encoder == CalibrationEncoder::MOTOR ? samples.motor : samples.pendulum;
    add_curve(sample);

    bool complete = ready_curve();
    if (finish_requested)
    {
        finish_requested = false;
        // A coleta manual só fecha com a mesma cobertura mínima do cálculo;
        // abaixo disso o ajuste extrapolaria demais e é recusado.
        if (!complete)
            return fail(ESP_ERR_INVALID_RESPONSE);
        complete = true;
    }
    refresh_status();
    if (complete)
    {
        const esp_err_t error = calculate();
        if (error != ESP_OK)
            return fail(error);
        state = CalibrationState::READY;
        status.state = state;
        status.progress = 100;
        return Event::READY;
    }
    if (now_us - started_us >= timeout_us)
        return fail(ESP_ERR_TIMEOUT);
    return Event::NONE;
}

/**
 * @brief Cancela a coleta sem alterar os ajustes ativos.
 * @return Evento de cancelamento.
 */
EncoderCalibration::Event EncoderCalibration::cancel()
{
    if (!is_active())
        return Event::NONE;
    state = CalibrationState::IDLE;
    status.state = state;
    status.progress = 0;
    status.samples = 0;
    status.coverage_deg = 0;
    status.error = 0;
    return Event::CANCELED;
}

/**
 * @brief Confirma a aplicação do conjunto calculado na RAM do firmware.
 * @param error Resultado da aplicação; a gravação na NVS é só pelo comando SAVE.
 * @return Evento APPLIED ou FAILED.
 */
EncoderCalibration::Event EncoderCalibration::confirm_applied(esp_err_t error)
{
    if (state != CalibrationState::READY)
        return Event::NONE;
    if (error == ESP_OK)
    {
        state = CalibrationState::APPLIED;
        status.state = state;
        status.error = 0;
        return Event::APPLIED;
    }
    return fail(error);
}

/**
 * @brief Publica a falha e encerra a coleta.
 * @param error Código da falha.
 * @return Evento FAILED.
 */
EncoderCalibration::Event EncoderCalibration::fail(esp_err_t error)
{
    state = CalibrationState::ERROR;
    status.state = state;
    status.error = error;
    return Event::FAILED;
}

/**
 * @brief Recalcula o conjunto proposto com a curva coletada.
 * @return ESP_OK ou o motivo da recusa.
 */
esp_err_t EncoderCalibration::calculate()
{
    return calculate_curve(proposed);
}

/**
 * @brief Atualiza progresso, cobertura e contagem publicados.
 */
void EncoderCalibration::refresh_status()
{
    status.state = state;
    status.error = 0;
    status.progress = progress_curve();
    status.samples = samples_curve();
    status.coverage_deg = coverage_curve_deg();
}
