#include "MotorController.h"

#include <esp_timer.h>

#include <algorithm>
#include <cmath>
#include <cstring>

#include "encoders/angle_math.h"
#include "motor/fast_sincos.h"

namespace
{
constexpr float inv_sqrt_three = 0.577350269F;
constexpr float microseconds_to_seconds = 1.0e-6F;
}  // namespace

/**
 * @brief Inicializa o hardware e aplica os ajustes iniciais desarmado.
 * @param initial_settings Ajustes iniciais já validados.
 * @return ESP_OK ou erro de inicialização do hardware.
 */
esp_err_t MotorController::init(const BenchSettings & initial_settings)
{
    const esp_err_t error = driver.init(initial_settings);
    if (error != ESP_OK)
        return error;
    apply_settings(initial_settings);
    return ESP_OK;
}

/**
 * @brief Prepara os recursos de hardware dos ajustes solicitados.
 * @param requested Ajustes solicitados pela bancada.
 * @return ESP_OK ou erro de configuração do hardware.
 */
esp_err_t MotorController::prepare_settings(const BenchSettings & requested)
{
    return driver.prepare_settings(requested);
}

/**
 * @brief Descarta os recursos preparados para ajustes não aplicados.
 */
void MotorController::cancel_settings()
{
    driver.cancel_settings();
}

/**
 * @brief Troca os ajustes ativos e recompõe os controladores desarmado.
 * @param requested Ajustes solicitados pela bancada.
 */
void MotorController::apply_settings(const BenchSettings & requested)
{
    const MotorAlignment previous_alignment = calibration.get_alignment();
    disable();
    driver.apply_settings(requested);
    settings = requested;
    apply_foc_settings(settings);
    apply_motion_settings(settings);
    calibration.apply_settings(settings);
    previous_sample = {};
    raw_speed_rad_s = 0.0F;
    foc_extrapolation_speed_rad_s = 0.0F;
    diagnostic = {};
    drive_diagnostic = {};
    calibration.restore_alignment(previous_alignment);
    set_foc_direction(calibration.get_sensor_direction());
}

/**
 * @brief Restaura o alinhamento persistido com a ponte desligada.
 * @param stored Registro de alinhamento lido da NVS.
 * @return Verdadeiro se o registro corresponde ao hardware e aos ajustes ativos.
 */
bool MotorController::restore_alignment(const MotorAlignment & stored)
{
    if (!driver.is_initialized() || enabled || calibration.is_active())
        return false;
    if (!calibration.restore_alignment(stored))
        return false;
    set_foc_direction(calibration.get_sensor_direction());
    return true;
}

/**
 * @brief Arma a ponte alinhada com alvo de corrente zero.
 * @details A operação dispensa a constante de torque e os ganhos do LQR.
 * @return Verdadeiro quando o motor fica armado.
 */
bool MotorController::arm()
{
    reset_motion();
    // Armar energiza a ponte com alvo zero. Kt e ganhos ficam para o LQR,
    // que continua desligado; sem alinhamento o zero elétrico não existe.
    if (!driver.is_initialized() || !calibration.is_calibrated() || !driver.offsets_ready() ||
        calibration.is_active() ||
        settings.wheel_limit_mrad_s / 1000.0 * settings.motor_period_us / 1000000.0 >= M_PI / 2)
        return false;
    return start_bridge();
}

/**
 * @brief Habilita o acionamento com alinhamento e constante de torque válidos.
 * @return Verdadeiro quando o acionamento fica habilitado.
 */
bool MotorController::enable()
{
    reset_motion();
    if (!driver.is_initialized() || !calibration.is_calibrated() || !driver.offsets_ready() ||
        calibration.is_active() || settings.torque_constant_unm_a <= 0 ||
        settings.wheel_limit_mrad_s / 1000.0 * settings.motor_period_us / 1000000.0 >= M_PI / 2)
        return false;
    return start_bridge();
}

/**
 * @brief Zera as malhas FOC e confirma o acionamento da ponte.
 * @return Verdadeiro quando a ponte está habilitada.
 */
bool MotorController::start_bridge()
{
    reset_foc();
    previous_update_us = 0;
    const esp_err_t error = driver.enable_bridge();
    if (error != ESP_OK)
    {
        fail(error, driver.is_bridge_enabled() ? MotorFault::BRIDGE_ENABLE : MotorFault::PWM);
        return false;
    }
    enabled = true;
    return true;
}

/**
 * @brief Baixa EN, cancela o ensaio ativo e zera as malhas e o PWM.
 */
void MotorController::disable()
{
    reset_motion();
    driver.lower_enable();
    enabled = false;
    calibration.cancel();
    skipped_samples = 0;
    reset_foc();
    driver.clear_applied_voltage();
    previous_update_us = 0;
    driver.disable_pwm();
}

/**
 * @brief Envia um alvo de torque ao laço FOC quando a ponte está habilitada.
 * @param torque_nm Alvo de torque em N·m.
 */
void MotorController::set_torque(float torque_nm)
{
    set_foc_torque(torque_nm, enabled);
}

/**
 * @brief Valida e aplica uma referência temporária de movimento.
 * @param command Comando pedido pela bancada.
 * @param sample Amostra angular usada na operação.
 * @param now_us Instante atual em microssegundos.
 * @return Verdadeiro se o modo e a referência foram aceitos.
 */
bool MotorController::command_motion(const MotorCommand & command,
                                     const AngleSample & sample,
                                     int64_t now_us)
{
    if (!valid_motor_command(command, settings) || !calibration.is_calibrated() ||
        calibration.is_active() || settings.torque_constant_unm_a <= 0 ||
        check_sample(sample, now_us) != MotorFault::NONE)
        return false;
    const bool starting = motion.mode == MotorMode::DISABLED;
    if (starting && !enable())
        return false;
    set_motion_command(command, sample, starting);
    // Sentido positivo acompanha a leitura configurada do encoder.
    set_foc_torque(
      command.mode == MotorMode::TORQUE ? static_cast<float>(command.torque_unm) / 1000000.0F : 0,
      enabled);
    return true;
}

/**
 * @brief Inicia a identificação dos polos e o alinhamento elétrico.
 * @param sample Amostra angular usada na operação.
 * @param now_us Instante atual em microssegundos.
 * @return Verdadeiro se o ensaio começou.
 */
bool MotorController::calibrate(const AngleSample & sample, int64_t now_us)
{
    if (!start_test(sample, now_us, CalibrationStage::ALIGN_HOLD))
        return false;
    calibration.start_alignment_test();
    return true;
}

/**
 * @brief Inicia o teste de acionamento em malha aberta sem usar o encoder.
 * @param sample Amostra angular usada na operação.
 * @param now_us Instante atual em microssegundos.
 * @return Verdadeiro se o ensaio começou.
 */
bool MotorController::test_drive(const AngleSample & sample, int64_t now_us)
{
    if (!start_test(sample, now_us, CalibrationStage::DRIVE_TEST))
        return false;
    calibration.start_drive_test();
    return true;
}

/**
 * @brief Gira o motor para a calibração do encoder pela bancada.
 * @param sample Amostra angular usada na operação.
 * @param now_us Instante atual em microssegundos.
 * @return Verdadeiro se o ensaio começou.
 */
bool MotorController::spin(const AngleSample & sample, int64_t now_us)
{
    // O giro de calibração não exige alinhamento: o campo gira em malha aberta e
    // a velocidade é corrigida pela própria leitura do encoder.
    return start_test(sample, now_us, CalibrationStage::SPIN_ENCODER);
}

/**
 * @brief Inicia a medição de resistência e indutância com o rotor parado.
 * @param sample Amostra angular usada na operação.
 * @param now_us Instante atual em microssegundos.
 * @return Verdadeiro se o driver alinhado aceitou o ensaio.
 */
bool MotorController::measure_rl(const AngleSample & sample, int64_t now_us)
{
    return calibration.is_calibrated() &&
           start_test(sample, now_us, CalibrationStage::MEASURE_RESISTANCE);
}

/**
 * @brief Inicia a medição de velocidade por tensão com resistência conhecida.
 * @param sample Amostra angular usada na operação.
 * @param now_us Instante atual em microssegundos.
 * @return Verdadeiro se o driver aceitou o ensaio.
 */
bool MotorController::measure_kv(const AngleSample & sample, int64_t now_us)
{
    if (!calibration.is_calibrated() || calibration.get_identification().resistance_mohm <= 0 ||
        !start_test(sample, now_us, CalibrationStage::MEASURE_KV))
        return false;
    calibration.start_kv_test(now_us);
    return true;
}

/**
 * @brief Prepara a etapa inicial do ensaio e habilita a ponte.
 * @details Os ensaios que dependem do encoder usam o ângulo bruto da fonte ativa.
 * @param sample Amostra angular usada na operação.
 * @param now_us Instante atual em microssegundos.
 * @param stage Etapa inicial do ensaio.
 * @return Verdadeiro quando o ensaio pode começar.
 */
bool MotorController::start_test(const AngleSample & sample, int64_t now_us, CalibrationStage stage)
{
    if (!driver.is_initialized() || enabled || calibration.is_active() || !driver.offsets_ready())
        return false;
    diagnostic = {};
    record_timing(sample, now_us);
    const MotorFault sample_fault =
      stage == CalibrationStage::DRIVE_TEST ? MotorFault::NONE : check_sample(sample, now_us);
    if (sample_fault != MotorFault::NONE)
    {
        fail(sample.valid || sample.error == ESP_OK ? ESP_ERR_INVALID_STATE : sample.error,
             sample_fault);
        return false;
    }
    float starting_speed_rad_s = 0;
    const int64_t interval_us = sample.time_us - previous_sample.time_us;
    if (stage != CalibrationStage::DRIVE_TEST && previous_sample.time_us > 0 &&
        (interval_us == 0 || valid_sample_interval(interval_us)))
    {
        starting_speed_rad_s =
          interval_us == 0 ? raw_speed_rad_s
                           : static_cast<float>(angle_difference(sample.raw_angle_rad,
                                                                 previous_sample.raw_angle_rad) *
                                                1000000.0 / static_cast<double>(interval_us));
        if (std::abs(starting_speed_rad_s) >
            static_cast<float>(settings.wheel_limit_mrad_s) / 1000.0F)
        {
            drive_diagnostic.speed_rad_s = starting_speed_rad_s;
            fail(ESP_ERR_TIMEOUT, MotorFault::WHEEL_LIMIT);
            return false;
        }
    }
    calibration.begin(stage, now_us);
    diagnostic.stage = calibration.get_stage();
    // O ensaio começa nesta amostra. Uma pausa anterior não pertence à sua derivada.
    previous_sample = sample;
    last_sample_us = sample.time_us;
    skipped_samples = 0;
    raw_speed_rad_s = starting_speed_rad_s;
    foc_extrapolation_speed_rad_s = starting_speed_rad_s;
    const esp_err_t enabled_error = driver.enable_bridge();
    if (enabled_error != ESP_OK)
    {
        fail(enabled_error,
             driver.is_bridge_enabled() ? MotorFault::BRIDGE_ENABLE : MotorFault::PWM);
        return false;
    }
    const int64_t started_us = esp_timer_get_time();
    calibration.begin_timing(started_us);
    previous_update_us = started_us;
    return true;
}

/**
 * @brief Valida o ângulo e o tempo da amostra usada no acionamento.
 * @param sample Amostra angular usada na operação.
 * @param now_us Instante atual em microssegundos.
 * @return MotorFault::NONE ou a causa da rejeição.
 */
MotorFault MotorController::check_sample(const AngleSample & sample, int64_t now_us) const
{
    if (!sample.valid)
    {
        static constexpr struct
        {
            const char * stage;
            MotorFault fault;
        } encoder_faults[] = {{"CONFIG_READ", MotorFault::ENCODER_CONFIG_READ},
                              {"CONFIG_WRITE", MotorFault::ENCODER_CONFIG_WRITE},
                              {"CONFIG_VERIFY", MotorFault::ENCODER_CONFIG_VERIFY},
                              {"SETTLING", MotorFault::ENCODER_SETTLING},
                              {"ADC", MotorFault::ENCODER_ADC},
                              {"ADC_RANGE", MotorFault::ENCODER_ADC_RANGE},
                              {"ADC_SATURATED", MotorFault::ENCODER_ADC_SATURATED},
                              {"STATUS_READ", MotorFault::ENCODER_STATUS},
                              {"MAGNET", MotorFault::ENCODER_MAGNET}};
        for (const auto & entry : encoder_faults)
            if (std::strcmp(sample.stage, entry.stage) == 0)
                return entry.fault;
        return MotorFault::INVALID_SAMPLE;
    }
    if (!std::isfinite(sample.raw_angle_rad))
        return MotorFault::INVALID_SAMPLE;
    if (sample.time_us <= 0 || sample.time_us > now_us ||
        now_us - sample.time_us > settings.sample_timeout_us)
        return MotorFault::STALE_SAMPLE;
    return MotorFault::NONE;
}

/**
 * @brief Confere se a diferença entre ângulos pode ser interpretada sem ambiguidade.
 * @param interval_us Intervalo entre amostras em microssegundos.
 * @return Verdadeiro quando o intervalo é positivo, recente e admite menos de meia volta.
 */
bool MotorController::valid_sample_interval(int64_t interval_us) const
{
    // A derivada usa o intervalo medido, não os coeficientes do filtro angular.
    // Até meia volta o desenrolar é unívoco mesmo com períodos perdidos; o teto
    // pré-calculado em apply_foc_settings aplica o limite de amostra e de giro.
    return interval_us > 0 && interval_us <= max_valid_sample_interval_us;
}

/**
 * @brief Atualiza idade, intervalos e limites de corrente do diagnóstico do ciclo.
 * @param sample Amostra angular usada na operação.
 * @param now_us Instante atual em microssegundos.
 */
void MotorController::record_timing(const AngleSample & sample, int64_t now_us)
{
    drive_diagnostic.time_us = now_us;
    drive_diagnostic.previous_sample_time_us = previous_sample.time_us;
    drive_diagnostic.previous_angle_rad = previous_sample.raw_angle_rad;
    drive_diagnostic.sample_angle_rad = sample.raw_angle_rad;
    drive_diagnostic.sample_valid = sample.valid && std::isfinite(sample.raw_angle_rad);
    drive_diagnostic.speed_rad_s = raw_speed_rad_s;
    // A leitura da ponte alimenta o diagnóstico de 20 Hz e a checagem de
    // habilitação do próprio update; no ESP32 o nível de EN roda em IRAM e os
    // duties são lidos diretamente dos registradores do LEDC.
    driver.record_bridge(drive_diagnostic);
    diagnostic.time_us = now_us;
    diagnostic.stage = calibration.get_stage();
    diagnostic.sample_age_us = bounded_time_us(now_us - sample.time_us);
    diagnostic.sample_interval_us =
      previous_sample.time_us == 0 ? 0 : bounded_time_us(sample.time_us - previous_sample.time_us);
    diagnostic.control_interval_us =
      previous_update_us == 0 ? 0 : bounded_time_us(now_us - previous_update_us);
    diagnostic.sample_limit_us = settings.sample_timeout_us;
    diagnostic.current_limit_a = foc_current_limit_a;
    diagnostic.currents_valid = false;
}

/**
 * @brief Registra a falha e desabilita a ponte.
 * @param error Código de erro da operação.
 * @param fault Causa da parada do controle.
 * @return Mesmo código de erro recebido.
 */
esp_err_t MotorController::fail(esp_err_t error, MotorFault fault)
{
    // Conservar o contexto antes de disable() apagar a etapa e os alvos.
    diagnostic.fault = fault;
    diagnostic.error = error;
    driver.record_bridge(drive_diagnostic);
    disable();
    calibration.fail(error);
    return error;
}

/**
 * @brief Conta as leituras perdidas e rejeita a amostra inválida.
 * @param sample Amostra angular recebida no ciclo.
 * @param now_us Instante atual em microssegundos.
 * @param active Verdadeiro quando há ponte armada ou calibração em curso.
 * @param first_instance Verdadeiro quando o timestamp mudou desde o último ciclo.
 * @param[out] stop Verdadeiro quando o ciclo deve encerrar com o valor devolvido.
 * @return ESP_OK ou o código de falha da amostra.
 */
esp_err_t MotorController::validate_sample(
  const AngleSample & sample, int64_t now_us, bool active, bool first_instance, bool & stop)
{
    const MotorFault sample_fault = check_sample(sample, now_us);
    if (sample_fault == MotorFault::NONE)
    {
        stop = false;
        return ESP_OK;
    }
    stop = true;
    if (!active)
        return ESP_OK;
    previous_update_us = now_us;
    // Amostra velha é falha de aquisição. Uma leitura perdida é apenas
    // descartada: a anterior permanece como referência do giro.
    if (sample_fault == MotorFault::STALE_SAMPLE ||
        (first_instance && ++skipped_samples >= max_skipped_samples))
        return fail(sample.valid || sample.error == ESP_OK ? ESP_ERR_INVALID_STATE : sample.error,
                    sample_fault);
    return ESP_OK;
}

/**
 * @brief Integra a amostra nova e valida o intervalo e o salto de velocidade.
 * @param sample Amostra angular recebida no ciclo.
 * @param now_us Instante atual em microssegundos.
 * @param active Verdadeiro quando há ponte armada ou calibração em curso.
 * @param first_instance Verdadeiro quando o timestamp mudou desde o último ciclo.
 * @param[out] stop Verdadeiro quando o ciclo deve encerrar com o valor devolvido.
 * @return ESP_OK ou o código de falha do intervalo ou do salto.
 */
esp_err_t MotorController::integrate_sample(
  const AngleSample & sample, int64_t now_us, bool active, bool first_instance, bool & stop)
{
    stop = false;
    if (previous_sample.time_us <= 0)
        return ESP_OK;
    const int64_t interval_us = sample.time_us - previous_sample.time_us;
    if (interval_us <= 0)
    {
        // Carimbo fora de ordem: sequência quebrada, não leitura perdida.
        previous_update_us = now_us;
        stop = true;
        return active ? fail(ESP_ERR_INVALID_STATE, MotorFault::SAMPLE_TIMING) : ESP_OK;
    }
    if (!valid_sample_interval(interval_us))
        return handle_sample_gap(sample, now_us, active, first_instance, stop);
    const float difference = angle_difference(sample.raw_angle_rad, previous_sample.raw_angle_rad);
    const float speed =
      difference * 1000000.0F / static_cast<float>(static_cast<int32_t>(interval_us));
    if (active && std::abs(speed) > wheel_limit_rad_s)
    {
        // Salto incompatível com o movimento: descartar sem integrar.
        drive_diagnostic.speed_rad_s = speed;
        previous_update_us = now_us;
        stop = true;
        if (first_instance && ++skipped_samples >= max_skipped_samples)
            return fail(ESP_ERR_TIMEOUT, MotorFault::WHEEL_LIMIT);
        return ESP_OK;
    }
    raw_speed_rad_s = speed;
    // Filtra a derivada bruta (tau = 5 ms) só para extrapolar o ângulo elétrico
    // entre leituras do encoder, reduzindo o jitter de fase no FOC em repouso.
    const float filter_weight =
      interval_us == static_cast<int64_t>(settings.motor_period_us)
        ? foc_speed_filter_weight
        : static_cast<float>(static_cast<int32_t>(interval_us)) /
            (5000.0F + static_cast<float>(static_cast<int32_t>(interval_us)));
    foc_extrapolation_speed_rad_s += filter_weight * (speed - foc_extrapolation_speed_rad_s);
    calibration.record_speed(speed, interval_us);
    drive_diagnostic.speed_rad_s = raw_speed_rad_s;
    calibration.add_travel(static_cast<double>(difference));
    return ESP_OK;
}

/**
 * @brief Descarta a lacuna longa e retoma a integração a partir da amostra nova.
 * @param sample Amostra angular recebida no ciclo.
 * @param now_us Instante atual em microssegundos.
 * @param active Verdadeiro quando há ponte armada ou calibração em curso.
 * @param first_instance Verdadeiro quando o timestamp mudou desde o último ciclo.
 * @param[out] stop Verdadeiro quando o ciclo deve encerrar com o valor devolvido.
 * @return ESP_OK, salvo quando a lacuna é tratada como falha de temporização.
 */
esp_err_t MotorController::handle_sample_gap(
  const AngleSample & sample, int64_t now_us, bool active, bool first_instance, bool & stop)
{
    stop = true;
    if (is_motion_active())
        return fail(ESP_ERR_INVALID_STATE, MotorFault::SAMPLE_TIMING);
    // Lacuna longa: o giro entre as leituras é ambíguo. Retomar a
    // partir desta amostra sem integrar um deslocamento desconhecido.
    previous_sample = sample;
    raw_speed_rad_s = 0.0F;
    foc_extrapolation_speed_rad_s = 0.0F;
    if (!active)
        return ESP_OK;
    previous_update_us = now_us;
    if (first_instance && ++skipped_samples >= max_skipped_samples)
        return fail(ESP_ERR_INVALID_STATE, MotorFault::SAMPLE_TIMING);
    return ESP_OK;
}

/**
 * @brief Executa um ciclo de medição, proteção e acionamento do motor.
 * @param sample Amostra angular usada na operação.
 * @param now_us Instante atual em microssegundos.
 * @return ESP_OK em operação normal ou código de falha do driver.
 */
esp_err_t MotorController::update(const AngleSample & sample, int64_t now_us)
{
    if (!driver.is_initialized())
        return ESP_ERR_INVALID_STATE;
    if (diagnostic.fault != MotorFault::NONE)
        return diagnostic.error;  // Preservar o contexto da falha até reiniciar explicitamente.
    record_timing(sample, now_us);
    float phase_a = 0;
    float phase_b = 0;
    if (!driver.offsets_ready())
    {
        const esp_err_t error = driver.read_currents(diagnostic, phase_a, phase_b, true);
        if (error != ESP_OK)
            return fail(error, MotorFault::ADC);
        if (driver.take_offset_sample())
            calibration.mark_offsets_ready(calibration.is_calibrated());
        return ESP_OK;
    }
    // Medir as fases mesmo com o motor parado ou quando o encoder falhar neste ciclo.
    // A proteção de corrente não depende da validade do ângulo.
    const bool active = enabled || calibration.is_active();
    if (active && !drive_diagnostic.enable_level)
        return fail(ESP_ERR_INVALID_STATE, MotorFault::BRIDGE_ENABLE);
    esp_err_t error = driver.read_currents(diagnostic, phase_a, phase_b);
    if (error != ESP_OK)
        return fail(error, MotorFault::ADC);
    driver.record_currents(diagnostic, phase_a, phase_b);
    if (active && !currents_within_limit(diagnostic))
        return fail(ESP_ERR_INVALID_STATE, MotorFault::CURRENT_LIMIT);
    const bool drive_test = calibration.is_drive_test();
    // A leitura é reprocessada a cada ciclo de controle enquanto não chega outra.
    const bool first_instance = sample.time_us != last_sample_us;
    last_sample_us = sample.time_us;
    if (!drive_test)
    {
        bool stop = false;
        const esp_err_t sample_error =
          validate_sample(sample, now_us, active, first_instance, stop);
        if (stop)
            return sample_error;
    }
    if (!drive_test && sample.time_us != previous_sample.time_us)
    {
        bool stop = false;
        const esp_err_t sample_error =
          integrate_sample(sample, now_us, active, first_instance, stop);
        if (stop)
            return sample_error;
        float torque_nm = 0;
        if (update_motion(sample, raw_speed_rad_s, is_foc_voltage_saturated(), torque_nm))
            set_foc_torque(torque_nm, enabled);
        previous_sample = sample;
        skipped_samples = 0;
    }
    if (!enabled && !calibration.is_active())
        return ESP_OK;
    const int64_t elapsed_us = previous_update_us == 0 ? 500 : now_us - previous_update_us;
    previous_update_us = now_us;
    if (elapsed_us <= 0 || elapsed_us > 2000)
        return fail(ESP_ERR_TIMEOUT, MotorFault::CONTROL_TIMING);
    if (!drive_test && std::abs(raw_speed_rad_s) > wheel_limit_rad_s)
        return fail(ESP_ERR_TIMEOUT, MotorFault::WHEEL_LIMIT);
    // Usa o ângulo sem filtro e extrapola até o instante atual para reduzir a defasagem.
    const float predicted_angle =
      drive_test ? 0.0F
                 : sample.raw_angle_rad +
                     foc_extrapolation_speed_rad_s *
                       static_cast<float>(static_cast<int32_t>(now_us - sample.time_us)) *
                       microseconds_to_seconds;
    const float electrical = calibration.electrical_angle(predicted_angle);
    update_foc_currents(phase_a, phase_b, electrical);
    if (calibration.is_active())
    {
        error = calibration.update(
          driver, sample, now_us, elapsed_us, foc_current_d_a, foc_current_q_a, diagnostic);
        if (calibration.is_finished())
        {
            set_foc_direction(calibration.get_sensor_direction());
            disable();
            return error;
        }
        if (error == ESP_OK)
            return ESP_OK;
        return fail(
          error,
          calibration.get_fault() == MotorFault::NONE ? MotorFault::PWM : calibration.get_fault());
    }
    error = update_foc(driver, now_us, elapsed_us);
    return error == ESP_OK ? ESP_OK : fail(error, MotorFault::PWM);
}

/**
 * @brief Estima o torque a partir da corrente alvo e da constante do motor.
 * @return Torque estimado em N·m.
 */
float MotorController::get_torque_nm() const
{
    const float direction = motion.mode == MotorMode::DISABLED ? 1.0F : foc_sensor_direction;
    return get_foc_torque_nm(direction);
}

/**
 * @brief Guarda os ajustes usados pelos modos manuais.
 * @param requested Ajustes ativos da bancada.
 */
void MotorController::apply_motion_settings(const BenchSettings & requested)
{
    motion_torque_constant_nm_a = static_cast<float>(requested.torque_constant_unm_a) / 1000000.0F;
    motion_current_limit_a = static_cast<float>(requested.current_limit_ma) / 1000.0F;
    motion_rate_cutoff_hz = static_cast<float>(requested.motor_rate_cutoff_hz);
}

/**
 * @brief Cancela o modo ativo sem apagar a posição multivoltas já integrada.
 */
void MotorController::reset_motion()
{
    motion = {};
    motion_integral_nm = 0;
}

/**
 * @brief Valida a referência e reinicia a origem quando o modo sai de DISABLED.
 * @param command Referência pedida pela bancada.
 * @param sample Amostra angular usada na operação.
 * @param starting Verdadeiro quando o modo anterior estava desligado.
 */
void MotorController::set_motion_command(const MotorCommand & command,
                                         const AngleSample & sample,
                                         bool starting)
{
    if (starting)
    {
        motion_position_rad = motion_speed_rad_s = 0;
        motion_previous_sample = sample;
    }
    motion = command;
    motion_integral_nm = 0;
}

/**
 * @brief Atualiza posição, velocidade e torque a partir de uma amostra nova.
 * @param sample Amostra angular usada na operação.
 * @param raw_speed_rad_s Velocidade bruta do encoder em rad/s.
 * @param voltage_saturated Indica saturação do vetor de tensão do FOC.
 * @param[out] torque_nm Torque calculado para o modo ativo em N·m.
 * @return Verdadeiro quando a amostra avançou o modo e o torque deve ser aplicado.
 */
bool MotorController::update_motion(const AngleSample & sample,
                                    float raw_speed_rad_s,
                                    bool voltage_saturated,
                                    float & torque_nm)
{
    if (!is_active_motor_mode(motion.mode) || sample.time_us <= motion_previous_sample.time_us)
        return false;
    // Só integrar leituras aceitas. Repetir a amostra no FOC não avança posição nem PI.
    const int64_t interval_us = sample.time_us - motion_previous_sample.time_us;
    const float dt_s = static_cast<float>(interval_us) / 1000000.0F;
    const float difference = static_cast<float>(
      angle_difference(sample.raw_angle_rad, motion_previous_sample.raw_angle_rad));
    motion_previous_sample = sample;
    motion_position_rad += difference;
    // Derivar o ângulo sem filtro amplifica ruído ADC e quantização. Filtrar a
    // velocidade, sem atrasar a posição acumulada nem as proteções de amostra/giro.
    const float time_constant_s = 1.0F / (2.0F * static_cast<float>(M_PI) * motion_rate_cutoff_hz);
    const float weight = dt_s / (time_constant_s + dt_s);
    motion_speed_rad_s += weight * (difference / dt_s - motion_speed_rad_s);
    const float speed_limit = static_cast<float>(motion.speed_limit_mrad_s) / 1000.0F;
    const float torque_limit = std::min(static_cast<float>(motion.torque_limit_unm) / 1000000.0F,
                                        motion_torque_constant_nm_a * motion_current_limit_a);

    torque_nm = static_cast<float>(motion.torque_unm) / 1000000.0F;
    float requested_speed = 0.0F;
    switch (motion.mode)
    {
        case MotorMode::TORQUE:
            if (torque_nm * raw_speed_rad_s > 0 && std::abs(raw_speed_rad_s) >= speed_limit)
                torque_nm =
                  0;  // O teto de velocidade impede continuar acelerando em torque direto.
            return true;

        case MotorMode::VELOCITY:
            requested_speed = static_cast<float>(motion.speed_mrad_s) / 1000.0F;
            break;

        case MotorMode::POSITION:
            requested_speed =
              static_cast<float>(motion.position_kp_milli) / 1000.0F *
              (static_cast<float>(motion.position_mrad) / 1000.0F - motion_position_rad);
            break;

        case MotorMode::DISABLED:
        default:
            return false;
    }
    const float error = std::clamp(requested_speed, -speed_limit, speed_limit) - motion_speed_rad_s;
    const float proportional = static_cast<float>(motion.velocity_kp_micro) / 1000000.0F * error;
    const float integral = std::clamp(
      motion_integral_nm + static_cast<float>(motion.velocity_ki_micro) / 1000000.0F * error * dt_s,
      -torque_limit,
      torque_limit);
    // Congelar na saturação, mas permitir descarregar o integrador.
    if ((!voltage_saturated && std::abs(proportional + integral) <= torque_limit) ||
        error * motion_integral_nm < 0)
        motion_integral_nm = integral;
    torque_nm = std::clamp(proportional + motion_integral_nm, -torque_limit, torque_limit);
    return true;
}

/**
 * @brief Guarda os ajustes usados pelo laço de corrente e pela rampa.
 * @param requested Ajustes ativos da bancada.
 */
void MotorController::apply_foc_settings(const BenchSettings & requested)
{
    // A rampa suaviza o degrau de alvo. O alvo só muda quando o LQR roda e o
    // estado muda; com o LQR mais rápido que a aquisição, usar só o período do
    // LQR encurtaria a rampa e devolveria o degrau. Vale o maior dos dois.
    const int32_t ramp_period_us = std::max<int32_t>(
      requested.control_period_us, static_cast<int32_t>(requested.motor_period_us));
    foc_ramp_period_us = ramp_period_us;
    foc_control_period_inverse_us = 1.0F / static_cast<float>(ramp_period_us);
    foc_voltage_limit_v = static_cast<float>(requested.motor_voltage_limit_mv) / 1000.0F;
    foc_torque_limit_nm = static_cast<float>(requested.torque_limit_unm) * microseconds_to_seconds;
    foc_current_limit_a = static_cast<float>(requested.current_limit_ma) * 0.001F;
    foc_torque_constant_nm_a =
      static_cast<float>(requested.torque_constant_unm_a) * microseconds_to_seconds;
    foc_inverse_torque_constant_a_nm =
      foc_torque_constant_nm_a > 0.0F ? 1.0F / foc_torque_constant_nm_a : 0.0F;
    wheel_limit_rad_s = static_cast<float>(requested.wheel_limit_mrad_s) * 0.001F;
    max_valid_sample_interval_us = requested.sample_timeout_us;
    if (requested.wheel_limit_mrad_s > 0)
    {
        const double max_unambiguous_us =
          M_PI * 1000000000.0 / static_cast<double>(requested.wheel_limit_mrad_s);
        const int64_t strict_limit_us = static_cast<int64_t>(std::ceil(max_unambiguous_us)) - 1;
        max_valid_sample_interval_us =
          std::min<int64_t>(max_valid_sample_interval_us, strict_limit_us);
    }
    foc_current_kp = static_cast<float>(requested.current_kp_milli) * 0.001F;
    foc_current_ki = static_cast<float>(requested.current_ki_milli) * 0.001F;
    foc_resistance_ohm = static_cast<float>(requested.motor_resistance_mohm) * 0.001F;
    const float motor_period_f = static_cast<float>(requested.motor_period_us);
    foc_speed_filter_weight = motor_period_f / (5000.0F + motor_period_f);
}

/**
 * @brief Zera integradores, alvo e rampa sem escrever no hardware.
 */
void MotorController::reset_foc()
{
    foc_target_current_a = foc_applied_current_a = 0;
    foc_integral_d_v = foc_integral_q_v = 0;
    foc_ramp_from_current_a = foc_ramp_target_current_a = 0;
    foc_ramp_start_us = 0;
    foc_applied_voltage_d_v = foc_applied_voltage_q_v = 0;
}

/**
 * @brief Converte o torque limitado em alvo de corrente para o motor.
 * @param torque_nm Alvo de torque em N·m.
 * @param enabled Indica se a ponte está habilitada e aceita o alvo.
 */
void MotorController::set_foc_torque(float torque_nm, bool enabled)
{
    if (!enabled || !std::isfinite(torque_nm) || foc_torque_constant_nm_a <= 0)
    {
        foc_target_current_a = 0;
        // Desligado (ou sem Kt): nada é entregue e a próxima habilitação
        // começa do zero, sem herdar rampa antiga.
        foc_applied_current_a = foc_ramp_from_current_a = foc_ramp_target_current_a = 0;
        foc_ramp_start_us = 0;
        return;
    }
    foc_target_current_a =
      foc_sensor_direction *
      std::clamp(std::clamp(torque_nm, -foc_torque_limit_nm, foc_torque_limit_nm) *
                   foc_inverse_torque_constant_a_nm,
                 -foc_current_limit_a,
                 foc_current_limit_a);
}

/**
 * @brief Aplica Clarke e Park às fases medidas e guarda o ângulo do ciclo.
 * @param phase_a Corrente da fase A em ampères.
 * @param phase_b Corrente da fase B em ampères.
 * @param electrical_angle_rad Ângulo elétrico em radianos para o próximo ciclo.
 */
void MotorController::update_foc_currents(float phase_a, float phase_b, float electrical_angle_rad)
{
    // Tabela local no lugar de sinf/cosf: no laço do FOC o libm custa mais que todo o resto da
    // matemática.
    fast_sincos::evaluate(electrical_angle_rad, foc_sine, foc_cosine);
    const float beta = (phase_a + 2.0F * phase_b) * inv_sqrt_three;
    foc_current_d_a = phase_a * foc_cosine + beta * foc_sine;
    foc_current_q_a = -phase_a * foc_sine + beta * foc_cosine;
}

/**
 * @brief Executa a rampa, o PI d/q e o feedforward e aplica a tensão.
 * @param driver Driver de hardware que recebe a referência de tensão.
 * @param now_us Instante atual em microssegundos.
 * @param elapsed_us Intervalo desde o tick anterior em microssegundos.
 * @return ESP_OK ou erro do PWM propagado pelo driver.
 */
esp_err_t MotorController::update_foc(MotorDriver & driver, int64_t now_us, int64_t elapsed_us)
{
    // foc_target_current_a muda em degraus a 200 Hz; repetir o ZOH no FOC de 2 kHz gera
    // degraus audíveis, que a rampa em control_period_us suaviza com o mesmo atraso médio.
    if (foc_ramp_target_current_a != foc_target_current_a || foc_ramp_start_us == 0)
    {
        // Novo alvo (ou primeiro tick habilitado): a rampa parte do valor já
        // aplicado para não haver degrau, inclusive quando o alvo muda no meio.
        foc_ramp_from_current_a = foc_applied_current_a;
        foc_ramp_target_current_a = foc_target_current_a;
        // O primeiro tick já avança dt/control_period: a rampa começa no tick
        // anterior, como se o degrau tivesse chegado ao fim do período passado.
        foc_ramp_start_us = now_us - elapsed_us;
    }
    const int64_t ramp_elapsed_us = now_us - foc_ramp_start_us;
    const float ramp_fraction =
      ramp_elapsed_us <= 0 ? 0.0F
      : ramp_elapsed_us >= foc_ramp_period_us
        ? 1.0F
        : static_cast<float>(static_cast<int32_t>(ramp_elapsed_us)) * foc_control_period_inverse_us;
    foc_applied_current_a = foc_ramp_from_current_a +
                            (foc_ramp_target_current_a - foc_ramp_from_current_a) * ramp_fraction;

    const float dt_s =
      static_cast<float>(static_cast<int32_t>(elapsed_us)) * microseconds_to_seconds;
    const float kp = foc_current_kp;
    const float ki = foc_current_ki;
    const float error_d = -foc_current_d_a;
    // PI e feedforward usam o valor suavizado; o alvo final fica só na
    // telemetria. Assim o torque acompanha a rampa nas duas parcelas.
    const float error_q = foc_applied_current_a - foc_current_q_a;
    const float integral_d = foc_integral_d_v + ki * error_d * dt_s;
    const float integral_q = foc_integral_q_v + ki * error_q * dt_s;
    const float voltage_d = kp * error_d + integral_d;
    // Antecipar a queda resistiva medida evita esperar o integral construir R·Iq
    // a cada mudança de torque. O PI corrige o erro e a força contraeletromotriz.
    const float resistance = foc_resistance_ohm;
    const float voltage_q = resistance * foc_applied_current_a + kp * error_q + integral_q;
    // Congela os integradores quando o vetor de tensão satura. Comparar os
    // quadrados evita a chamada de sqrtf em todo tick (só a raiz é paga no
    // caminho saturado, dentro de set_voltage_rotation).
    const float voltage_limit = foc_voltage_limit_v;
    if (voltage_d * voltage_d + voltage_q * voltage_q <= voltage_limit * voltage_limit)
    {
        foc_integral_d_v = integral_d;
        foc_integral_q_v = integral_q;
    }
    // Reusa o cosseno/seno do Park: o inverso de Park usa o mesmo ângulo.
    const esp_err_t error = driver.set_voltage_rotation(voltage_d, voltage_q, foc_cosine, foc_sine);
    if (error == ESP_OK)
    {
        foc_applied_voltage_d_v = driver.get_applied_voltage_d_v();
        foc_applied_voltage_q_v = driver.get_applied_voltage_q_v();
    }
    return error;
}

/**
 * @brief Estima o torque a partir da corrente alvo e da constante do motor.
 * @param direction Sentido elétrico a aplicar (1 ou -1).
 * @return Torque estimado em N·m.
 */
float MotorController::get_foc_torque_nm(float direction) const
{
    return direction * foc_target_current_a * foc_torque_constant_nm_a;
}

/**
 * @brief Informa se o último vetor de tensão encostou no limite.
 * @return Verdadeiro quando o vetor aplicado está a menos de 1% do limite.
 */
bool MotorController::is_foc_voltage_saturated() const
{
    return foc_applied_voltage_d_v * foc_applied_voltage_d_v +
             foc_applied_voltage_q_v * foc_applied_voltage_q_v >=
           foc_voltage_limit_v * foc_voltage_limit_v * 0.9801F;
}
