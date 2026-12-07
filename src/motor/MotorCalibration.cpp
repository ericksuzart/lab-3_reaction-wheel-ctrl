#include "MotorCalibration.h"

#include <esp_rom_sys.h>
#include <esp_timer.h>

#include <algorithm>
#include <cmath>

#include "MotorDriver.h"
#include "encoders/angle_math.h"
#include "motor/fast_sincos.h"

static constexpr float sqrt_three = 1.732050808F;

/**
 * @brief Identifica a geometria e a calibração de leitura usadas pelo motor.
 * @param settings Ajustes a usar na operação.
 * @return Assinatura armazenada com o alinhamento.
 */
uint32_t MotorCalibration::encoder_signature(const BenchSettings & settings)
{
    // A assinatura descreve só a geometria do encoder do motor, que é a mesma
    // nas leituras analógica e I2C. O modo de aquisição fica de fora para que
    // trocar de fonte não invalide um alinhamento já válido.
    uint32_t result = 2166136261U;
    signature_value(result, settings.motor_zero_mdeg);
    signature_value(result, settings.motor_reverse);
    signature_value(result, settings.adc_vref_mv);
    signature_value(result, static_cast<uint32_t>(settings.motor_min_mv));
    signature_value(result, static_cast<uint32_t>(settings.motor_max_mv));
    for (const auto correction : settings.motor_adc_correction_mv)
        signature_value(result, static_cast<uint32_t>(correction));
    return result;
}

/**
 * @brief Calcula a assinatura legada do encoder, que inclui o modo de aquisição.
 * @param settings Ajustes usados no cálculo.
 * @param mode Modo de aquisição incluído na assinatura.
 * @return Assinatura no formato legado aceito na restauração da NVS.
 */
uint32_t MotorCalibration::legacy_encoder_signature(const BenchSettings & settings, ReadMode mode)
{
    uint32_t result = 2166136261U;
    signature_value(result, static_cast<uint32_t>(mode));
    signature_value(result, settings.motor_zero_mdeg);
    signature_value(result, settings.motor_reverse);
    if (mode == ReadMode::ANALOG)
    {
        signature_value(result, settings.adc_vref_mv);
        signature_value(result, static_cast<uint32_t>(settings.motor_min_mv));
        signature_value(result, static_cast<uint32_t>(settings.motor_max_mv));
        for (const auto correction : settings.motor_adc_correction_mv)
            signature_value(result, static_cast<uint32_t>(correction));
    }
    return result;
}

/**
 * @brief Guarda os ajustes e reinicia os resultados da identificação.
 * @param requested Ajustes ativos da bancada.
 */
void MotorCalibration::apply_settings(const BenchSettings & requested)
{
    const uint32_t requested_signature = encoder_signature(requested);
    // Uma falha operacional desliga calibrated mas preserva a referência
    // elétrica; o SET pode reativá-la se a assinatura continuar igual.
    const bool keep_alignment =
      alignment.valid == 1 && encoder_signature_value == requested_signature &&
      (requested.motor_pole_pairs == 0 || requested.motor_pole_pairs == alignment.pole_pairs);
    const int32_t kept_pole_pairs = alignment.pole_pairs;
    alignment_voltage_mv = requested.alignment_voltage_mv;
    configured_pole_pairs = requested.motor_pole_pairs;
    encoder_signature_value = requested_signature;
    legacy_analog_signature_value = legacy_encoder_signature(requested, ReadMode::ANALOG);
    legacy_i2c_signature_value = legacy_encoder_signature(requested, ReadMode::I2C);
    if (!keep_alignment)
    {
        calibrated = false;
        alignment = {};
    }
    identification = {};
    identification.resistance_mohm = requested.motor_resistance_mohm;
    identification.inductance_d_uh = requested.motor_inductance_d_uh;
    identification.inductance_q_uh = requested.motor_inductance_q_uh;
    identification.kv_milli = requested.motor_kv_milli;
    identification.torque_constant_unm_a = requested.torque_constant_unm_a;
    if (keep_alignment)
        identification.pole_pairs = kept_pole_pairs;
    step = CalibrationStage::IDLE;
    calibration_voltage_v = 0;
    finished = false;
    last_fault = MotorFault::NONE;
}

/**
 * @brief Restaura o zero elétrico e os polos de um registro compatível.
 * @param stored Registro de alinhamento lido da NVS.
 * @return Verdadeiro se o hardware, o encoder e os parâmetros correspondem ao registro.
 */
bool MotorCalibration::restore_alignment(const MotorAlignment & stored)
{
    const bool signature_match = stored.encoder_signature == encoder_signature_value ||
                                 stored.encoder_signature == legacy_analog_signature_value ||
                                 stored.encoder_signature == legacy_i2c_signature_value;
    if (stored.valid != 1 || stored.hardware_signature != MotorDriver::hardware_signature() ||
        !signature_match || stored.pole_pairs < 1 || stored.pole_pairs > 64 ||
        (configured_pole_pairs != 0 && stored.pole_pairs != configured_pole_pairs) ||
        !std::isfinite(stored.electrical_zero_rad) || stored.electrical_zero_rad < 0 ||
        stored.electrical_zero_rad >= full_turn_rad ||
        (stored.sensor_direction != 1 && stored.sensor_direction != -1))
        return false;
    alignment = stored;
    electrical_zero_rad = stored.electrical_zero_rad;
    sensor_direction = stored.sensor_direction;
    identification.pole_pairs = stored.pole_pairs;
    calibrated = true;
    return true;
}

/**
 * @brief Prepara a etapa inicial e zera os acumuladores comuns aos ensaios.
 * @param stage Etapa inicial do ensaio.
 * @param now_us Instante atual em microssegundos.
 */
void MotorCalibration::begin(CalibrationStage stage, int64_t now_us)
{
    step = stage;
    identification.stage = static_cast<uint8_t>(stage);
    identification.progress = 0;
    identification.error = ESP_OK;
    calibration_voltage_v = 0;
    spin_electrical_rate_rad_s = 1.0F;
    spin_angle_rad = 0.0F;
    spin_speed_rad_s = 0.0F;
    travel_rad = 0;
    test_sum = 0;
    test_phase_b_sum = 0;
    test_count = 0;
    next_test_us = now_us;
    finished = false;
    last_fault = MotorFault::NONE;
}

/**
 * @brief Marca o instante em que a ponte foi habilitada para o ensaio.
 * @param now_us Instante atual em microssegundos.
 */
void MotorCalibration::begin_timing(int64_t now_us)
{
    calibration_start_us = now_us;
}

/**
 * @brief Reinicia o alinhamento antes de medir os polos.
 */
void MotorCalibration::start_alignment_test()
{
    calibrated = false;
    alignment = {};
    alignment_start_rad = alignment_sum_rad = 0;
    alignment_count = 0;
    alignment_last_sample_us = 0;
}

/**
 * @brief Descarta o alinhamento antes do teste de acionamento em malha aberta.
 */
void MotorCalibration::start_drive_test()
{
    calibrated = false;
    alignment = {};
}

/**
 * @brief Prepara as janelas da medição de KV.
 * @param now_us Instante atual em microssegundos.
 */
void MotorCalibration::start_kv_test(int64_t now_us)
{
    window_start_rad = 0;
    previous_window_speed = 0;
    next_test_us = now_us + 2000000;
}

/**
 * @brief Publica a etapa de offsets concluída.
 * @param alignment_valid Indica se já existe alinhamento restaurado.
 */
void MotorCalibration::mark_offsets_ready(bool alignment_valid)
{
    identification.stage =
      static_cast<uint8_t>(alignment_valid ? CalibrationStage::ALIGNED : CalibrationStage::READY);
}

/**
 * @brief Reinicia a duração e os acumuladores dos pulsos de um eixo.
 */
void MotorCalibration::reset_inductance_axis()
{
    inductance_delay_us = 100;
    inductance_attempts = inductance_batch_count = inductance_batches = 0;
    inductance_baseline_sum = inductance_response_sum = inductance_time_sum = 0;
    inductance_ratio_square_sum = inductance_square_sum = test_sum = 0;
}

/**
 * @brief Mede um pulso e agrega lotes para calcular a indutância do eixo.
 * @param driver Driver de hardware usado no pulso.
 * @param now_us Instante atual em microssegundos.
 * @param voltage Amplitude de tensão de ensaio em volts.
 * @param electrical Ângulo elétrico em radianos.
 * @param[in,out] diagnostic Diagnóstico que recebe o pulso e as correntes.
 * @return ESP_OK enquanto o ensaio progride ou código de falha do ensaio.
 */
esp_err_t MotorCalibration::update_inductance(MotorDriver & driver,
                                              int64_t now_us,
                                              float voltage,
                                              float electrical,
                                              MotorDiagnostic & diagnostic)
{
    const bool q_axis = step == CalibrationStage::MEASURE_INDUCTANCE_Q;
    auto & pulse = diagnostic.inductance;
    pulse.axis = q_axis ? 2 : 1;
    pulse.status = InductanceStatus::COLLECTING;
    pulse.attempts = static_cast<uint8_t>(++inductance_attempts);
    pulse.batches = static_cast<uint8_t>(inductance_batches);
    pulse.delay_us = static_cast<uint16_t>(inductance_delay_us);

    float projection = 0.0F;
    const unsigned channel = select_inductance_channel(q_axis, electrical, projection);
    esp_err_t error = read_inductance_baseline(driver, channel, projection, diagnostic);
    if (error != ESP_OK)
        return error;

    error = measure_inductance_pulse(
      driver, q_axis, voltage, electrical, channel, projection, diagnostic);
    if (error != ESP_OK)
        return error;

    inductance_baseline_sum += pulse.baseline_a;
    inductance_response_sum += pulse.response_a;
    inductance_time_sum += pulse.pulse_us;
    inductance_ratio_square_sum += pulse.ratio * pulse.ratio;
    ++inductance_batch_count;
    next_test_us = now_us + 20000;
    if (inductance_batch_count < 8)
        return ESP_OK;
    return process_inductance_batch(q_axis, voltage, diagnostic);
}

/**
 * @brief Escolhe a fase com maior projeção no eixo excitado.
 * @details Com apenas um eixo excitado, uma fase basta; a maior projeção evita
 * combinar ADCs adquiridos em instantes diferentes.
 * @param q_axis Verdadeiro para o eixo q.
 * @param electrical Ângulo elétrico em radianos.
 * @param[out] projection Projeção da fase escolhida.
 * @return Índice da fase: 0 para A e 1 para B.
 */
unsigned MotorCalibration::select_inductance_channel(bool q_axis,
                                                     float electrical,
                                                     float & projection) const
{
    float sine = 0.0F;
    float cosine = 0.0F;
    fast_sincos::evaluate(electrical, sine, cosine);
    const float alpha = q_axis ? -sine : cosine;
    const float beta = q_axis ? cosine : sine;
    const float projections[] = {alpha, -0.5F * alpha + sqrt_three * 0.5F * beta};
    const unsigned channel = std::abs(projections[0]) >= std::abs(projections[1]) ? 0 : 1;
    projection = projections[channel];
    return channel;
}

/**
 * @brief Lê a corrente de repouso e calcula a linha de base do pulso.
 * @param driver Driver de hardware.
 * @param channel Fase escolhida.
 * @param projection Projeção da fase escolhida.
 * @param[in,out] diagnostic Diagnóstico que recebe as correntes e a linha de base.
 * @return ESP_OK ou erro de ADC ou de limite de corrente.
 */
esp_err_t MotorCalibration::read_inductance_baseline(MotorDriver & driver,
                                                     unsigned channel,
                                                     float projection,
                                                     MotorDiagnostic & diagnostic)
{
    float phase_a = 0.0F;
    float phase_b = 0.0F;
    esp_err_t error = driver.read_currents(diagnostic, phase_a, phase_b);
    if (error != ESP_OK)
    {
        last_fault = MotorFault::ADC;
        return error;
    }
    driver.record_currents(diagnostic, phase_a, phase_b);
    if (!currents_within_limit(diagnostic))
    {
        last_fault = MotorFault::CURRENT_LIMIT;
        return ESP_ERR_INVALID_STATE;
    }
    diagnostic.inductance.baseline_a = (channel == 0 ? phase_a : phase_b) / projection;
    return ESP_OK;
}

/**
 * @brief Espera o hardware confirmar a nova tensão de PWM.
 * @param driver Driver de hardware.
 * @param command_us Instante do comando em microssegundos.
 * @return Verdadeiro se a tensão foi carregada dentro do prazo.
 */
bool MotorCalibration::wait_voltage_loaded(const MotorDriver & driver, int64_t command_us) const
{
    bool loaded = false;
    do
    {
        loaded = driver.voltage_loaded();
        if (!loaded)
            esp_rom_delay_us(1);
    } while (!loaded && esp_timer_get_time() - command_us < 2 * MotorDriver::pwm_period_us);
    return loaded;
}

/**
 * @brief Aplica o pulso, espera o PWM e mede a resposta de corrente.
 * @details O tempo começa quando o hardware confirma a tensão; a leitura do
 * pulso usa a fase escolhida e o instante de cada conversão.
 * @param driver Driver de hardware.
 * @param q_axis Verdadeiro para o eixo q.
 * @param voltage Amplitude do pulso em volts.
 * @param electrical Ângulo elétrico em radianos.
 * @param channel Fase escolhida.
 * @param projection Projeção da fase escolhida.
 * @param[in,out] diagnostic Diagnóstico que recebe o pulso.
 * @return ESP_OK ou erro de PWM, ADC ou limite de corrente.
 */
esp_err_t MotorCalibration::measure_inductance_pulse(MotorDriver & driver,
                                                     bool q_axis,
                                                     float voltage,
                                                     float electrical,
                                                     unsigned channel,
                                                     float projection,
                                                     MotorDiagnostic & diagnostic)
{
    auto & pulse = diagnostic.inductance;
    esp_err_t error = driver.set_voltage(q_axis ? 0 : voltage, q_axis ? voltage : 0, electrical);
    if (error != ESP_OK)
    {
        last_fault = MotorFault::PWM;
        return error;
    }

    // DUTY_RD só muda quando o hardware carrega o novo PWM. Cronometrar a
    // partir dessa confirmação evita incluir uma espera desconhecida de até 40 us.
    const int64_t command_us = esp_timer_get_time();
    const bool loaded = wait_voltage_loaded(driver, command_us);
    const int64_t pulse_start_us = esp_timer_get_time();
    int64_t sample_times_us[2]{};
    float phase_a = 0.0F;
    float phase_b = 0.0F;
    if (loaded)
    {
        esp_rom_delay_us(inductance_delay_us);
        error = driver.read_currents(diagnostic, phase_a, phase_b, false, sample_times_us);
    }

    const esp_err_t stopped = driver.set_voltage(0, 0, electrical);
    if (!loaded)
    {
        pulse.status = InductanceStatus::PWM;
        last_fault = MotorFault::PWM;
        return ESP_ERR_INVALID_STATE;
    }
    if (error != ESP_OK || stopped != ESP_OK)
    {
        last_fault = stopped != ESP_OK ? MotorFault::PWM : MotorFault::ADC;
        return error != ESP_OK ? error : stopped;
    }
    driver.record_currents(diagnostic, phase_a, phase_b);
    if (!currents_within_limit(diagnostic))
    {
        last_fault = MotorFault::CURRENT_LIMIT;
        return ESP_ERR_INVALID_STATE;
    }

    pulse.pulse_us = bounded_time_us(sample_times_us[channel] - pulse_start_us);
    pulse.response_a = (channel == 0 ? phase_a : phase_b) / projection - pulse.baseline_a;
    const double resistance = identification.resistance_mohm / 1000.0;
    pulse.ratio = static_cast<float>(resistance * pulse.response_a / voltage);
    if (pulse.pulse_us <= 0 || esp_timer_get_time() - command_us > 350)
    {
        pulse.status = InductanceStatus::TIMING;
        last_fault = MotorFault::INDUCTANCE;
        return ESP_ERR_INVALID_RESPONSE;
    }
    return ESP_OK;
}

/**
 * @brief Consolida oito pulsos e aceita ou rejeita o lote.
 * @details A inversão logarítmica amplifica ruído perto de 0 e 1; a média de
 * oito pulsos reduz o erro antes de aceitar quatro lotes por eixo.
 * @param q_axis Verdadeiro para o eixo q.
 * @param voltage Amplitude do pulso em volts.
 * @param[in,out] diagnostic Diagnóstico do lote.
 * @return ESP_OK, erro do ensaio ou erro de faixa.
 */
esp_err_t MotorCalibration::process_inductance_batch(bool q_axis,
                                                     float voltage,
                                                     MotorDiagnostic & diagnostic)
{
    auto & pulse = diagnostic.inductance;
    pulse.baseline_a = static_cast<float>(inductance_baseline_sum / 8);
    pulse.response_a = static_cast<float>(inductance_response_sum / 8);
    pulse.pulse_us = static_cast<int32_t>(std::lround(inductance_time_sum / 8));
    const double resistance = identification.resistance_mohm / 1000.0;
    pulse.ratio = static_cast<float>(resistance * pulse.response_a / voltage);
    const double ratio = pulse.ratio;
    const double standard_error =
      std::sqrt(std::max(0.0, inductance_ratio_square_sum / 8 - ratio * ratio) / 8);
    inductance_batch_count = 0;
    inductance_baseline_sum = inductance_response_sum = inductance_time_sum =
      inductance_ratio_square_sum = 0;

    if (ratio < 0.1)
    {
        pulse.status = InductanceStatus::SIGNAL_LOW;
        inductance_delay_us = std::min(200U, std::max(10U, inductance_delay_us * 2));
    }
    else if (ratio > 0.85)
    {
        pulse.status = InductanceStatus::SETTLED;
        inductance_delay_us = inductance_delay_us > 5 ? inductance_delay_us / 2 : 0;
    }
    else if (standard_error > std::max(0.02, 0.25 * ratio))
        pulse.status = InductanceStatus::INCONSISTENT;
    else
    {
        const double inductance = -resistance * pulse.pulse_us / 1e6 / std::log1p(-ratio);
        test_sum += inductance;
        inductance_square_sum += inductance * inductance;
        ++inductance_batches;
        pulse.batches = static_cast<uint8_t>(inductance_batches);
        pulse.status = InductanceStatus::ACCEPTED;
        identification.progress =
          static_cast<uint8_t>((q_axis ? 65 : 30) + inductance_batches * 35 / 4);
        if (inductance_batches == 4)
            return finish_inductance_axis(q_axis, diagnostic);
    }

    if (inductance_attempts >= 96)
    {
        last_fault = MotorFault::INDUCTANCE;
        return ESP_ERR_INVALID_RESPONSE;
    }
    return ESP_OK;
}

/**
 * @brief Valida a média de quatro lotes e publica a indutância do eixo.
 * @param q_axis Verdadeiro para o eixo q.
 * @param[in,out] diagnostic Diagnóstico do lote.
 * @return ESP_OK ou erro de faixa ou consistência.
 */
esp_err_t MotorCalibration::finish_inductance_axis(bool q_axis, MotorDiagnostic & diagnostic)
{
    const double mean = test_sum / 4;
    const double deviation = std::sqrt(std::max(0.0, inductance_square_sum / 4 - mean * mean));
    const auto value_uh = static_cast<int32_t>(std::lround(mean * 1e6));
    if (value_uh <= 0 || value_uh > 1000000 || deviation > 0.25 * mean)
    {
        diagnostic.inductance.status =
          deviation > 0.25 * mean ? InductanceStatus::INCONSISTENT : InductanceStatus::RANGE;
        last_fault = MotorFault::INDUCTANCE;
        return ESP_ERR_INVALID_RESPONSE;
    }
    if (q_axis)
    {
        identification.inductance_q_uh = value_uh;
        finish(CalibrationStage::MEASURED, identification.progress);
    }
    else
    {
        identification.inductance_d_uh = value_uh;
        step = CalibrationStage::MEASURE_INDUCTANCE_Q;
        reset_inductance_axis();
    }
    return ESP_OK;
}

/**
 * @brief Avança a etapa ativa de giro, alinhamento ou identificação elétrica.
 * @param driver Driver de hardware usado no ensaio.
 * @param sample Amostra angular usada na operação.
 * @param now_us Instante atual em microssegundos.
 * @param control_interval_us Intervalo desde o tick anterior em microssegundos.
 * @param current_d_a Corrente direta medida no ciclo em ampères.
 * @param current_q_a Corrente de quadratura medida no ciclo em ampères.
 * @param[in,out] diagnostic Diagnóstico que recebe corrente, ADC e pulsos.
 * @return ESP_OK em andamento ou no fim, ou erro da etapa.
 */
esp_err_t MotorCalibration::update(MotorDriver & driver,
                                   const AngleSample & sample,
                                   int64_t now_us,
                                   int64_t control_interval_us,
                                   float current_d_a,
                                   float current_q_a,
                                   MotorDiagnostic & diagnostic)
{
    const float voltage = static_cast<float>(alignment_voltage_mv) / 1000.0F;
    const int64_t elapsed_us = now_us - calibration_start_us;
    const float electrical = electrical_angle(sample.raw_angle_rad);
    identification.stage = static_cast<uint8_t>(step);
    const bool aligning = is_alignment_stage(step);
    if (aligning || step == CalibrationStage::DRIVE_TEST || step == CalibrationStage::SPIN_ENCODER)
    {
        ramp_calibration_voltage(diagnostic, voltage, control_interval_us);
        if (step == CalibrationStage::DRIVE_TEST)
            return run_drive_test(driver, elapsed_us);
        if (step == CalibrationStage::SPIN_ENCODER)
            return run_spin_encoder(driver, elapsed_us, control_interval_us);
        return run_alignment(driver, sample, elapsed_us, diagnostic);
    }
    if (is_rl_measurement_stage(step))
        return run_rl_measurement(
          driver, now_us, elapsed_us, voltage, electrical, current_d_a, diagnostic);
    if (step == CalibrationStage::MEASURE_KV)
        return run_kv_measurement(driver, now_us, elapsed_us, voltage, electrical, current_q_a);
    return ESP_OK;
}

/**
 * @brief Regula a amplitude do ensaio pela maior corrente de fase medida.
 * @param diagnostic Diagnóstico com as correntes e o limite ativo.
 * @param voltage Tensão alvo em V.
 * @param control_interval_us Intervalo entre ticks de controle em microssegundos.
 */
void MotorCalibration::ramp_calibration_voltage(const MotorDiagnostic & diagnostic,
                                                float voltage,
                                                int64_t control_interval_us)
{
    // O ensaio não conhece R nem o zero elétrico. Regular a amplitude pela
    // maior corrente de fase, com alvo em metade do limite, sem depender de Id/Iq.
    // A proteção instantânea acima do limite continua ativa em update().
    const float peak_a = std::max({std::abs(diagnostic.phase_a_a),
                                   std::abs(diagnostic.phase_b_a),
                                   std::abs(diagnostic.phase_c_a)});
    const float target_a = diagnostic.current_limit_a * 0.5F;
    if (peak_a > target_a)
        calibration_voltage_v *= target_a / peak_a;
    else
        calibration_voltage_v = std::min(
          voltage,
          calibration_voltage_v + voltage * static_cast<float>(control_interval_us) / 200000.0F);
}

/**
 * @brief Executa o teste manual de três segundos da ponte.
 * @param driver Driver que recebe a tensão aplicada.
 * @param elapsed_us Tempo decorrido desde o início do ensaio em microssegundos.
 * @return ESP_OK ao concluir ou o erro do driver.
 */
esp_err_t MotorCalibration::run_drive_test(MotorDriver & driver, int64_t elapsed_us)
{
    // Teste manual de três segundos. Não usa encoder nem estima parâmetros.
    identification.progress = static_cast<uint8_t>(std::min<int64_t>(99, elapsed_us / 30000));
    if (elapsed_us >= 3000000)
    {
        finish(CalibrationStage::DRIVE_TEST_DONE, 100);
        return ESP_OK;
    }
    const float angle_rad =
      static_cast<float>(M_PI * std::max<int64_t>(0, elapsed_us - 500000) / 1000000.0);
    return driver.set_voltage(calibration_voltage_v, 0, angle_rad);
}

/**
 * @brief Gira o rotor em malha aberta para calibrar o encoder do motor.
 * @param driver Driver que recebe a tensão aplicada.
 * @param elapsed_us Tempo decorrido desde o início do ensaio em microssegundos.
 * @param control_interval_us Intervalo entre ticks de controle em microssegundos.
 * @return ESP_OK ao concluir, ESP_ERR_TIMEOUT em stall ou o erro do driver.
 */
esp_err_t MotorCalibration::run_spin_encoder(MotorDriver & driver,
                                             int64_t elapsed_us,
                                             int64_t control_interval_us)
{
    // Calibração do encoder do motor pelo próprio giro. O campo fica parado
    // por 300 ms para acomodar o rotor e depois gira em malha aberta; a taxa
    // elétrica é corrigida pela velocidade medida, sem depender do alinhamento.
    static constexpr float target_speed_rad_s = 0.5F;
    static constexpr float spin_turns = 1.25F;
    static constexpr int64_t spin_hold_us = 300000;
    const int64_t expected_us =
      static_cast<int64_t>(spin_turns * full_turn_rad / target_speed_rad_s * 1000000.0F);
    identification.progress = static_cast<uint8_t>(
      std::min<int64_t>(99, std::max<int64_t>(0, elapsed_us - spin_hold_us) * 100 / expected_us));
    if (elapsed_us < spin_hold_us)
        return driver.set_voltage(calibration_voltage_v, 0, 0);
    if (std::abs(travel_rad) >= spin_turns * full_turn_rad)
    {
        finish(CalibrationStage::SPIN_ENCODER_DONE, 100);
        return ESP_OK;
    }
    if (elapsed_us > 2 * expected_us)
    {
        last_fault = MotorFault::SPIN_STALL;
        return ESP_ERR_TIMEOUT;
    }
    const float step_s =
      std::clamp(static_cast<float>(control_interval_us) / 1000000.0F, 0.0F, 0.01F);
    const float speed_error = target_speed_rad_s - std::abs(spin_speed_rad_s);
    spin_electrical_rate_rad_s =
      std::clamp(spin_electrical_rate_rad_s + 12.0F * speed_error * step_s, 1.0F, 25.0F);
    spin_angle_rad += spin_electrical_rate_rad_s * step_s;
    return driver.set_voltage(calibration_voltage_v, 0, spin_angle_rad);
}

/**
 * @brief Alinha o zero elétrico e identifica os pares de polos do motor.
 * @param driver Driver que recebe as tensões do perfil de alinhamento.
 * @param sample Amostra angular usada no zero elétrico.
 * @param elapsed_us Tempo decorrido desde o início do ensaio em microssegundos.
 * @param diagnostic Diagnóstico que registra as correntes da rejeição.
 * @return ESP_OK ao concluir ou o motivo da recusa.
 */
esp_err_t MotorCalibration::run_alignment(MotorDriver & driver,
                                          const AngleSample & sample,
                                          int64_t elapsed_us,
                                          MotorDiagnostic & diagnostic)
{
    // Medir as posições nos patamares, não durante a inversão do rotor.
    // As médias descartam o ruído ADC sem filtrar o ângulo usado pelo FOC.
    const bool position_window = (elapsed_us >= 300000 && elapsed_us < 500000) ||
                                 (elapsed_us >= 2250000 && elapsed_us < 2500000) ||
                                 (elapsed_us >= 4750000 && elapsed_us < 5000000);
    if (position_window && sample.time_us != alignment_last_sample_us)
    {
        alignment_sum_rad += travel_rad;
        ++alignment_count;
        alignment_last_sample_us = sample.time_us;
    }
    identification.progress = static_cast<uint8_t>(std::min<int64_t>(99, elapsed_us / 50000));
    if (elapsed_us < 500000)
    {
        // Campo no eixo alfa: Ia positivo e Ib próximo de -Ia/2.
        // Conferir a resposta medida antes de confiar no PI de corrente.
        if (elapsed_us >= 250000)
        {
            test_sum += diagnostic.phase_a_a;
            test_phase_b_sum += diagnostic.phase_b_a;
            ++test_count;
        }
        return driver.set_voltage(calibration_voltage_v, 0, 0);
    }
    if (step == CalibrationStage::ALIGN_HOLD)
    {
        const double phase_a = test_count > 0 ? test_sum / test_count : 0;
        const double phase_b = test_count > 0 ? test_phase_b_sum / test_count : 0;
        if (phase_a < 0.01 || phase_b > -0.003 ||
            std::abs(phase_a + 2 * phase_b) > std::max(0.01, 0.5 * phase_a))
        {
            // A decisão usa médias da janela; preservá-las para explicar a rejeição.
            driver.record_currents(
              diagnostic, static_cast<float>(phase_a), static_cast<float>(phase_b));
            last_fault = MotorFault::CURRENT_ALIGNMENT;
            return ESP_ERR_INVALID_RESPONSE;
        }
        step = CalibrationStage::ALIGN_FORWARD;
        if (alignment_count == 0)
        {
            last_fault = MotorFault::POLE_PAIRS;
            return ESP_ERR_INVALID_RESPONSE;
        }
        alignment_start_rad = alignment_sum_rad / alignment_count;
        alignment_sum_rad = 0;
        alignment_count = 0;
    }
    // Perfil cosseno: a velocidade começa e termina em zero. Os patamares
    // permitem acomodar a roda antes de medir o deslocamento e o zero.
    if (elapsed_us < 2000000)
    {
        float sine = 0.0F;
        float cosine = 0.0F;
        fast_sincos::evaluate(
          static_cast<float>(M_PI) * static_cast<float>(elapsed_us - 500000) / 1500000.0F,
          sine,
          cosine);
        return driver.set_voltage(calibration_voltage_v, 0, fast_sincos::two_pi * (1.0F - cosine));
    }
    if (elapsed_us < 2500000)
        return driver.set_voltage(calibration_voltage_v, 0, 2.0F * fast_sincos::two_pi);
    if (step == CalibrationStage::ALIGN_FORWARD)
    {
        if (alignment_count == 0)
        {
            last_fault = MotorFault::POLE_PAIRS;
            return ESP_ERR_INVALID_RESPONSE;
        }
        step = CalibrationStage::ALIGN_RETURN;
        forward_travel_rad = alignment_sum_rad / alignment_count - alignment_start_rad;
        alignment_sum_rad = 0;
        alignment_count = 0;
    }
    if (elapsed_us < 4000000)
    {
        float sine = 0.0F;
        float cosine = 0.0F;
        fast_sincos::evaluate(
          static_cast<float>(M_PI) * static_cast<float>(elapsed_us - 2500000) / 1500000.0F,
          sine,
          cosine);
        return driver.set_voltage(calibration_voltage_v, 0, fast_sincos::two_pi * (1.0F + cosine));
    }
    if (elapsed_us < 5000000)
        return driver.set_voltage(calibration_voltage_v, 0, 0);
    if (alignment_count == 0)
    {
        last_fault = MotorFault::POLE_PAIRS;
        return ESP_ERR_INVALID_RESPONSE;
    }
    const double final_travel_rad = alignment_sum_rad / alignment_count;
    const double return_error_rad = final_travel_rad - alignment_start_rad;
    const double backward_travel = return_error_rad - forward_travel_rad;
    const double rotation = std::abs(forward_travel_rad);
    const double estimated_pairs = 4 * M_PI / std::max(rotation, 1e-6);
    const int pairs = static_cast<int>(std::lround(estimated_pairs));
    if (pairs < 1 || pairs > 64 || std::abs(estimated_pairs - pairs) > 0.15 ||
        forward_travel_rad * backward_travel >= 0 || std::abs(return_error_rad) > rotation * 0.1 ||
        (configured_pole_pairs != 0 && pairs != configured_pole_pairs))
    {
        last_fault = MotorFault::POLE_PAIRS;
        return ESP_ERR_INVALID_RESPONSE;
    }
    sensor_direction = forward_travel_rad > 0 ? 1.0F : -1.0F;
    identification.pole_pairs = pairs;
    electrical_zero_rad =
      wrap_angle(sensor_direction * static_cast<float>(pairs) *
                 static_cast<float>(sample.raw_angle_rad + final_travel_rad - travel_rad));
    alignment = {1,
                 MotorDriver::hardware_signature(),
                 encoder_signature_value,
                 pairs,
                 electrical_zero_rad,
                 sensor_direction};
    calibrated = true;
    finish(CalibrationStage::ALIGNED, 100);
    return ESP_OK;
}

/**
 * @brief Mede resistência e indutância com o rotor imobilizado.
 * @param driver Driver que recebe as tensões do ensaio.
 * @param now_us Instante atual em microssegundos.
 * @param elapsed_us Tempo decorrido desde o início do ensaio em microssegundos.
 * @param voltage Tensão alvo em V.
 * @param electrical Ângulo elétrico extrapolado em radianos.
 * @param current_d_a Corrente d medida em A.
 * @param diagnostic Diagnóstico que recebe as leituras de indutância.
 * @return ESP_OK, o erro do driver ou o motivo da recusa.
 */
esp_err_t MotorCalibration::run_rl_measurement(MotorDriver & driver,
                                               int64_t now_us,
                                               int64_t elapsed_us,
                                               float voltage,
                                               float electrical,
                                               float current_d_a,
                                               MotorDiagnostic & diagnostic)
{
    // R/L exige rotor imobilizado. Movimento invalida a aproximação elétrica.
    if (std::abs(travel_rad) > 0.03)
    {
        last_fault = MotorFault::ROTOR_MOVED;
        return ESP_ERR_INVALID_STATE;
    }
    if (step == CalibrationStage::MEASURE_RESISTANCE)
    {
        identification.progress = static_cast<uint8_t>(std::min<int64_t>(30, elapsed_us / 20000));
        if (elapsed_us > 400000)
        {
            test_sum += current_d_a;
            ++test_count;
        }
        if (elapsed_us < 600000)
            return driver.set_voltage(
              voltage * std::min(1.0F, static_cast<float>(elapsed_us) / 300000.0F), 0, electrical);
        const double current = test_count > 0 ? test_sum / test_count : 0;
        const double resistance = voltage / std::max(current, 1e-9);
        if (current < 0.01 || resistance > 1000)
        {
            last_fault = MotorFault::RESISTANCE;
            return ESP_ERR_INVALID_RESPONSE;
        }
        identification.resistance_mohm = static_cast<int32_t>(std::lround(resistance * 1000));
        step = CalibrationStage::MEASURE_INDUCTANCE_D;
        reset_inductance_axis();
        next_test_us = now_us + 20000;
        return driver.set_voltage(0, 0, electrical);
    }
    if (now_us < next_test_us)
        return ESP_OK;
    return update_inductance(driver, now_us, voltage, electrical, diagnostic);
}

/**
 * @brief Identifica KV e a constante de torque por janelas de velocidade.
 * @param driver Driver que recebe a tensão aplicada.
 * @param now_us Instante atual em microssegundos.
 * @param elapsed_us Tempo decorrido desde o início do ensaio em microssegundos.
 * @param voltage Tensão alvo em V.
 * @param electrical Ângulo elétrico extrapolado em radianos.
 * @param current_q_a Corrente q medida em A.
 * @return ESP_OK ao concluir, ESP_ERR_TIMEOUT ou o erro do driver.
 */
esp_err_t MotorCalibration::run_kv_measurement(MotorDriver & driver,
                                               int64_t now_us,
                                               int64_t elapsed_us,
                                               float voltage,
                                               float electrical,
                                               float current_q_a)
{
    identification.progress = static_cast<uint8_t>(std::min<int64_t>(99, elapsed_us / 100000));
    test_sum += sensor_direction * current_q_a;
    ++test_count;
    if (elapsed_us > 10000000)
    {
        last_fault = MotorFault::KV_TIMEOUT;
        return ESP_ERR_TIMEOUT;
    }
    if (now_us >= next_test_us)
    {
        const float speed = static_cast<float>(travel_rad - window_start_rad);
        const float current = static_cast<float>(test_sum / test_count);
        if (previous_window_speed > 1 && speed > 1 &&
            std::abs(speed - previous_window_speed) < 0.05F * speed)
        {
            const float bemf_v =
              voltage - static_cast<float>(identification.resistance_mohm) / 1000.0F * current;
            if (bemf_v < voltage * 0.2F)
            {
                last_fault = MotorFault::KV_SIGNAL;
                return ESP_ERR_INVALID_RESPONSE;
            }
            identification.kv_milli =
              static_cast<int32_t>(std::lround(speed * 60 / full_turn_rad / bemf_v * 1000));
            // Clarke/Park com amplitude de pico: P = 3/2 * Vq * Iq.
            identification.torque_constant_unm_a =
              static_cast<int32_t>(std::lround(1.5F * bemf_v / speed * 1000000));
            finish(CalibrationStage::MEASURED, 100);
            return ESP_OK;
        }
        previous_window_speed = speed;
        window_start_rad = travel_rad;
        next_test_us += 1000000;
        test_sum = 0;
        test_count = 0;
    }
    return driver.set_voltage(0, sensor_direction * voltage, electrical);
}

/**
 * @brief Publica a etapa terminal e libera o coordenador para desligar a ponte.
 * @param stage Etapa final publicada em MotorIdentification.
 * @param progress Progresso final em porcentagem.
 */
void MotorCalibration::finish(CalibrationStage stage, uint8_t progress)
{
    step = CalibrationStage::IDLE;
    identification.stage = static_cast<uint8_t>(stage);
    identification.progress = progress;
    finished = true;
    last_fault = MotorFault::NONE;
}

/**
 * @brief Cancela o ensaio ativo e zera a tensão de excitação.
 */
void MotorCalibration::cancel()
{
    if (is_active())
        identification.stage = static_cast<uint8_t>(CalibrationStage::CANCELED);
    step = CalibrationStage::IDLE;
    calibration_voltage_v = 0;
    finished = false;
}

/**
 * @brief Registra a falha do ensaio nos resultados publicados.
 * @param error Código de erro que causou a parada.
 */
void MotorCalibration::fail(esp_err_t error)
{
    identification.stage = static_cast<uint8_t>(CalibrationStage::FAILED);
    identification.error = error;
    calibrated = false;
    finished = false;
}
