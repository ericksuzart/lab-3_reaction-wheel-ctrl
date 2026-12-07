#include "LqrController.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include "encoders/angle_math.h"

namespace
{
#if defined(ESP_PLATFORM)
#define LQR_DRAM_ATTR DRAM_ATTR
#else
#define LQR_DRAM_ATTR
#endif

constexpr float pi_f = static_cast<float>(M_PI);
constexpr float full_turn_f = static_cast<float>(full_turn_rad);
constexpr float pi_over_120_f = static_cast<float>(M_PI / 120.0);
constexpr float pi_over_3600_f = static_cast<float>(M_PI / 3600.0);
constexpr float microseconds_to_seconds = 1.0e-6F;
constexpr uint32_t balance_batch_ticks = 32;
LQR_DRAM_ATTR constexpr float inverse_window_count[17] = {0.0F,
                                                          1.0F,
                                                          1.0F / 2.0F,
                                                          1.0F / 3.0F,
                                                          1.0F / 4.0F,
                                                          1.0F / 5.0F,
                                                          1.0F / 6.0F,
                                                          1.0F / 7.0F,
                                                          1.0F / 8.0F,
                                                          1.0F / 9.0F,
                                                          1.0F / 10.0F,
                                                          1.0F / 11.0F,
                                                          1.0F / 12.0F,
                                                          1.0F / 13.0F,
                                                          1.0F / 14.0F,
                                                          1.0F / 15.0F,
                                                          1.0F / 16.0F};

/**
 * @brief Incorpora um campo inteiro à assinatura persistida da leitura da haste.
 * @param signature Assinatura acumulada a atualizar.
 * @param value Valor de entrada da operação.
 */
inline void add_balance_signature_value(uint32_t & signature, uint32_t value)
{
    signature = (signature ^ value) * 16777619U;
}

/**
 * @brief Informa se a leitura angular não pode alimentar o estimador.
 * @param sample Amostra angular recebida.
 * @return Verdadeiro quando a amostra é inválida, não finita ou fora de uma volta.
 */
IRAM_ATTR inline bool sample_is_invalid(const AngleSample & sample)
{
    return !sample.valid || !std::isfinite(sample.angle_rad) || sample.angle_rad < 0.0F ||
           sample.angle_rad >= full_turn_f;
}

}  // namespace

/**
 * @brief Aplica os limites e ganhos e reinicia a estimação e o equilíbrio adaptativo.
 * @param requested Ajustes solicitados pela bancada.
 */
void LqrController::apply_settings(const BenchSettings & requested)
{
    settings = requested;
    state = {};
    previous_pendulum = {};
    previous_motor = {};
    pendulum_ready = motor_ready = false;
    next_control_us = 0;
    pendulum_skipped_samples = motor_skipped_samples = 0;
    last_pendulum_sample_us = last_motor_sample_us = 0;
    balance_calibration = {};
    reset_balance_learning();

    // Pré-calcula aqui os limites e coeficientes usados a cada tick.
    pendulum_limit_rad = static_cast<float>(settings.pendulum_limit_mdeg * M_PI / 180000.0);
    wheel_limit_rad_s = static_cast<float>(settings.wheel_limit_mrad_s) / 1000.0F;
    torque_limit_nm = static_cast<float>(
      std::min(settings.torque_limit_unm / 1000000.0,
               settings.torque_constant_unm_a / 1000000.0 * settings.current_limit_ma / 1000.0));
    balance_stall_torque_nm = torque_limit_nm;
    balance_emf_torque_per_rad_s = 0.0F;
    if (settings.motor_resistance_mohm > 0)
    {
        // Vq ≈ R*Iq + Ke*ω, com Ke = Kt/1,5 nas convenções do FOC.
        const float kt_nm_a = settings.torque_constant_unm_a * microseconds_to_seconds;
        const float inverse_resistance = 1000.0F / settings.motor_resistance_mohm;
        balance_stall_torque_nm =
          settings.motor_voltage_limit_mv * .001F * kt_nm_a * inverse_resistance;
        balance_emf_torque_per_rad_s = kt_nm_a * kt_nm_a * inverse_resistance / 1.5F;
    }
    pendulum_rate_time_constant_s =
      1.0F / (2.0F * pi_f * static_cast<float>(settings.pendulum_rate_cutoff_hz));
    motor_rate_time_constant_s =
      1.0F / (2.0F * pi_f * static_cast<float>(settings.motor_rate_cutoff_hz));
    const float pendulum_dt_s =
      static_cast<float>(settings.pendulum_period_us) * microseconds_to_seconds;
    const float motor_dt_s = static_cast<float>(settings.motor_period_us) * microseconds_to_seconds;
    pendulum_rate_nominal_weight = pendulum_dt_s / (pendulum_rate_time_constant_s + pendulum_dt_s);
    motor_rate_nominal_weight = motor_dt_s / (motor_rate_time_constant_s + motor_dt_s);

    reset_rate_window(pendulum_rate_window);
    reset_rate_window(motor_rate_window);

    // A referência adaptativa fica dentro do limite de segurança da haste, o
    // mesmo que encerra o LQR. Os batentes físicos estão além dele: um apoio
    // neles não é ponto de equilíbrio do controle.
    balance_max_reference_rad = pendulum_limit_rad;

    balance_max_step_rate_rad_s =
      static_cast<float>(settings.balance_max_rate_mdeg_s * M_PI / 180000.0);

    balance_ratio = settings.lqr_angle_gain_micro == 0
                      ? 0.0F
                      : static_cast<float>(settings.lqr_wheel_rate_gain_micro) /
                          static_cast<float>(settings.lqr_angle_gain_micro);

    const float adaptation_s = settings.balance_adaptation_time_ms * 0.001F;
    balance_inverse_adaptation_s = 1.0F / adaptation_s;
    balance_filter_time_constant_s = adaptation_s * 0.2F;
    const float control_dt_s =
      static_cast<float>(settings.control_period_us) * microseconds_to_seconds;
    balance_nominal_weight = control_dt_s / (balance_filter_time_constant_s + control_dt_s);
    balance_nominal_slow_weight = control_dt_s / (0.5F + control_dt_s);
    balance_validation_us = std::max<int64_t>(
      60000000LL, 3000LL * static_cast<int64_t>(settings.balance_adaptation_time_ms));
}

/**
 * @brief Confere a validade, idade e defasagem entre amostras dos encoders.
 * @param samples Conjunto de amostras dos dois encoders.
 * @param now_us Instante atual em microssegundos.
 * @return Primeira falha encontrada ou ControlFault::NONE.
 */
ControlFault LqrController::check_samples(const EncoderSamples & samples, int64_t now_us) const
{
    for (const AngleSample * sample : {&samples.pendulum, &samples.motor})
    {
        // A idade vem antes da validade: uma leitura inválida que parou de ser
        // publicada precisa encerrar como amostra antiga, não como transitória.
        if (sample->time_us <= 0 || sample->time_us > now_us ||
            now_us - sample->time_us > settings.sample_timeout_us)
            return ControlFault::STALE_SAMPLE;

        if (sample_is_invalid(*sample))
            return ControlFault::INVALID_SAMPLE;
    }

    if (samples.read_mode != settings.read_mode)
        return ControlFault::INVALID_SAMPLE;

    if (std::llabs(samples.pendulum.time_us - samples.motor.time_us) > settings.sample_skew_us)
        return ControlFault::SAMPLE_SKEW;

    return ControlFault::NONE;
}

/**
 * @brief Descarta o histórico usado na regressão da velocidade.
 * @param window Janela de amostras da regressão.
 */
void LqrController::reset_rate_window(RateWindow & window)
{
    window = {};
}

/**
 * @brief Descarta a estimação de velocidade para recomeçar na próxima amostra válida.
 */
void LqrController::reset_estimation()
{
    previous_pendulum = previous_motor = {};
    reset_rate_window(pendulum_rate_window);
    reset_rate_window(motor_rate_window);
    pendulum_ready = motor_ready = state.ready = false;
}

/**
 * @brief Estima e filtra a velocidade a partir de ângulos e timestamps da janela.
 * @param sample Amostra angular usada na operação.
 * @param previous Amostra anterior mantida para a próxima atualização.
 * @param window Janela de amostras da regressão.
 * @param[in,out] ready Indica se a janela reúne amostras para estimar a velocidade.
 * @param[in,out] speed_rad_s Velocidade filtrada em rad/s.
 * @param period_us Período nominal de aquisição em microssegundos.
 * @param time_constant_s Constante de tempo do filtro de velocidade em segundos.
 * @param nominal_weight Peso pré-calculado do filtro para o período nominal.
 * @return Falso se o intervalo entre amostras viola o período esperado ou se a regressão
 * não produz uma inclinação válida.
 */
bool LqrController::estimate_speed(const AngleSample & sample,
                                   AngleSample & previous,
                                   RateWindow & window,
                                   bool & ready,
                                   float & speed_rad_s,
                                   uint32_t period_us,
                                   float time_constant_s,
                                   float nominal_weight)
{
    if (sample.time_us == previous.time_us)
        return true;  // FOC pode repetir a amostra; não derivar novamente.

    if (previous.time_us == 0)
    {
        start_rate_window(sample, previous, window);
        return true;
    }

    const int64_t elapsed_us = sample.time_us - previous.time_us;
    if (elapsed_us <= 0 || elapsed_us > static_cast<int64_t>(period_us) * 2)
        return false;

    append_rate_sample(sample, previous, window);
    trim_rate_window(window, sample.time_us, period_us);

    float slope = 0.0F;
    if (!fit_rate_window(window, sample.time_us, slope))
        return false;

    // Passa-baixas de primeira ordem aplicado após a regressão, com dt real,
    // para respeitar os cortes de velocidade configurados.
    float weight = nominal_weight;
    if (elapsed_us != static_cast<int64_t>(period_us))
    {
        const float dt_s =
          static_cast<float>(static_cast<int32_t>(elapsed_us)) * microseconds_to_seconds;
        weight = dt_s / (time_constant_s + dt_s);
    }
    speed_rad_s = ready ? speed_rad_s + weight * (slope - speed_rad_s) : slope;
    previous = sample;
    ready = true;
    return true;
}

/**
 * @brief Inicia a janela de regressão com a primeira amostra válida.
 * @param sample Amostra angular recebida.
 * @param[out] previous Amostra anterior a preencher.
 * @param[out] window Janela a reiniciar e preencher.
 */
void LqrController::start_rate_window(const AngleSample & sample,
                                      AngleSample & previous,
                                      RateWindow & window)
{
    previous = sample;
    reset_rate_window(window);
    window.time_us[0] = sample.time_us;
    window.step_rad[0] = 0.0F;
    window.count = 1;
    window.head = 1;
}

/**
 * @brief Desenrola o ângulo e insere a amostra no fim da janela.
 * @param sample Amostra angular recebida.
 * @param previous Amostra anterior usada para desenrolar o ângulo.
 * @param[in,out] window Janela que recebe a amostra.
 */
void LqrController::append_rate_sample(const AngleSample & sample,
                                       const AngleSample & previous,
                                       RateWindow & window)
{
    // Armazena o incremento angular em float: o deslocamento dentro da janela
    // curta cabe em precisão simples sem perda por acúmulo de voltas.
    window.time_us[window.head] = sample.time_us;
    window.step_rad[window.head] = angle_difference(sample.angle_rad, previous.angle_rad);
    window.head = (window.head + 1) & RateWindow::index_mask;

    if (window.count < RateWindow::capacity)
        ++window.count;
}

/**
 * @brief Descarta as amostras mais antigas que a janela alvo.
 * @param[in,out] window Janela a podar.
 * @param newest_us Instante da amostra mais nova em microssegundos.
 * @param period_us Período nominal de aquisição em microssegundos.
 */
void LqrController::trim_rate_window(RateWindow & window, int64_t newest_us, uint32_t period_us)
{
    // Janela alvo de ~6 ms (limitada a 3–12 ms e à capacidade): a diferença de
    // uma amostra a 1 ms tem ruído de quantização de 1,53 rad/s; a regressão
    // sobre a janela reduz o ruído sem o atraso de um passa-baixas lento.
    const int64_t target_span_us =
      std::clamp<int64_t>(6 * static_cast<int64_t>(period_us), 3000, 12000);

    while (window.count > 3)
    {
        const int oldest =
          (window.head + RateWindow::capacity - window.count) & RateWindow::index_mask;
        if (newest_us - window.time_us[oldest] <= target_span_us)
            break;
        --window.count;
    }
}

/**
 * @brief Calcula a velocidade por mínimos quadrados sobre a janela.
 * @param window Janela de amostras.
 * @param newest_us Instante da amostra mais nova em microssegundos.
 * @param[out] slope_rad_s Velocidade estimada em rad/s.
 * @return Falso se não há varredura temporal ou se a inclinação é inválida.
 */
bool LqrController::fit_rate_window(const RateWindow & window,
                                    int64_t newest_us,
                                    float & slope_rad_s) const
{
    const int count = window.count;
    const int oldest = (window.head + RateWindow::capacity - count) & RateWindow::index_mask;
    float x[RateWindow::capacity];
    float y[RateWindow::capacity];
    float sum_x = 0.0F;
    float sum_y = 0.0F;
    float accum_y = 0.0F;
    for (int i = 0; i < count; ++i)
    {
        const int offset = (oldest + i) & RateWindow::index_mask;
        if (i > 0)
            accum_y += window.step_rad[offset];
        const float xi =
          static_cast<float>(static_cast<int32_t>(window.time_us[offset] - newest_us)) *
          microseconds_to_seconds;
        x[i] = xi;
        y[i] = accum_y;
        sum_x += xi;
        sum_y += accum_y;
    }
    const float inv_count = inverse_window_count[static_cast<std::size_t>(count)];
    const float mean_x = sum_x * inv_count;
    const float mean_y = sum_y * inv_count;

    // x é relativo à amostra mais nova e y ao início da janela; a inclinação
    // é a velocidade média da janela calculada na FPU em float.
    float sxx = 0.0F;
    float sxy = 0.0F;
    for (int i = 0; i < count; ++i)
    {
        const float dx = x[i] - mean_x;
        sxx += dx * dx;
        sxy += dx * (y[i] - mean_y);
    }
    if (sxx <= 0.0F)
        return false;

    slope_rad_s = sxy / sxx;
    return std::isfinite(slope_rad_s) && std::abs(slope_rad_s) <= 2000.0F;
}

/**
 * @brief Compara o estado estimado com os limites da haste e da roda.
 * @return Primeira falha de limite ou ControlFault::NONE.
 */
ControlFault LqrController::check_limits() const
{
    if (std::abs(state.pendulum_angle_rad) > pendulum_limit_rad)
        return ControlFault::PENDULUM_LIMIT;

    if (std::abs(state.wheel_speed_rad_s) > wheel_limit_rad_s)
        return ControlFault::WHEEL_LIMIT;

    return ControlFault::NONE;
}

/**
 * @brief Atualiza o estado e calcula torque quando o prazo do LQR é atingido.
 * @param samples Conjunto de amostras dos dois encoders.
 * @param now_us Instante atual em microssegundos.
 */
void LqrController::update(const EncoderSamples & samples, int64_t now_us)
{
    ControlFault fault = check_samples(samples, now_us);
    if (fault == ControlFault::INVALID_SAMPLE)
    {
        // A leitura I2C pode falhar isoladamente quando a ponte começa a
        // chavear. Como no MotorController, até duas leituras perdidas por
        // encoder são descartadas antes de encerrar; troca de modo é falha imediata.
        if (samples.read_mode != settings.read_mode)
        {
            if (state.enabled)
                trip(ControlFault::INVALID_SAMPLE);
            reset_estimation();
            return;
        }

        if (samples.pendulum.time_us != last_pendulum_sample_us)
        {
            last_pendulum_sample_us = samples.pendulum.time_us;
            pendulum_skipped_samples =
              sample_is_invalid(samples.pendulum) ? pendulum_skipped_samples + 1 : 0;
        }
        if (samples.motor.time_us != last_motor_sample_us)
        {
            last_motor_sample_us = samples.motor.time_us;
            motor_skipped_samples =
              sample_is_invalid(samples.motor) ? motor_skipped_samples + 1 : 0;
        }
        if (state.enabled && (pendulum_skipped_samples >= max_skipped_samples ||
                              motor_skipped_samples >= max_skipped_samples))
            trip(ControlFault::INVALID_SAMPLE);
        reset_estimation();
        return;
    }

    if (fault == ControlFault::NONE && (!estimate_speed(samples.pendulum,
                                                        previous_pendulum,
                                                        pendulum_rate_window,
                                                        pendulum_ready,
                                                        state.pendulum_speed_rad_s,
                                                        settings.pendulum_period_us,
                                                        pendulum_rate_time_constant_s,
                                                        pendulum_rate_nominal_weight) ||
                                        !estimate_speed(samples.motor,
                                                        previous_motor,
                                                        motor_rate_window,
                                                        motor_ready,
                                                        state.wheel_speed_rad_s,
                                                        settings.motor_period_us,
                                                        motor_rate_time_constant_s,
                                                        motor_rate_nominal_weight)))
        fault = ControlFault::SAMPLE_TIMING;

    if (fault != ControlFault::NONE)
    {
        // Com o controle desligado, qualquer amostra transitória (settle do
        // ADC/CONF, lacuna da NVS, leitura inválida na troca de ajustes) só
        // reinicia a estimação. Latchear falha aqui deixaria a placa com
        // bloqueio de ENABLE sem motivo depois de um SET/SAVE. Com o controle
        // ligado as proteções continuam latcheando normalmente.
        if (state.enabled)
            trip(fault);

        reset_estimation();
        return;
    }

    last_pendulum_sample_us = samples.pendulum.time_us;
    last_motor_sample_us = samples.motor.time_us;
    pendulum_skipped_samples = motor_skipped_samples = 0;
    state.pendulum_angle_rad = angle_difference(samples.pendulum.angle_rad, 0.0F);
    state.ready = pendulum_ready && motor_ready;
    if (!state.enabled)
        return;
    fault = check_limits();
    if (fault != ControlFault::NONE)
    {
        trip(fault);
        return;
    }
    if (now_us < next_control_us)
        return;
    // Grade absoluta: o próximo instante soma o período, não o "agora". Um tick
    // atrasado não desloca a fase do LQR; períodos vencidos são contados e a
    // grade é reancorada ao instante atual.
    if (next_control_us == 0)
        next_control_us = now_us + settings.control_period_us;
    else
    {
        next_control_us += settings.control_period_us;
        if (next_control_us <= now_us)
        {
            const int64_t late_periods =
              (now_us - next_control_us) / settings.control_period_us + 1;
            next_control_us += late_periods * settings.control_period_us;
        }
    }
    // LQR em float: o resultado é calculado em N·m e limitado pelo teto
    // pré-calculado em apply_settings, sem double no tick.
    const float torque_nm =
      -(static_cast<float>(settings.lqr_angle_gain_micro) *
          (state.pendulum_angle_rad - state.balance_reference_rad) +
        static_cast<float>(settings.lqr_pendulum_rate_gain_micro) * state.pendulum_speed_rad_s +
        static_cast<float>(settings.lqr_wheel_rate_gain_micro) * state.wheel_speed_rad_s) *
      microseconds_to_seconds;

    state.torque_nm = std::clamp(torque_nm, -torque_limit_nm, torque_limit_nm);

    update_balance(now_us, torque_nm, torque_limit_nm);
}

/**
 * @brief Habilita o LQR após conferir estado, ganhos, limites e falhas.
 * @return Verdadeiro se o controle foi habilitado.
 */
bool LqrController::enable()
{
    if (!valid_settings(settings) || !state.ready || settings.torque_constant_unm_a <= 0 ||
        (settings.lqr_angle_gain_micro == 0 && settings.lqr_pendulum_rate_gain_micro == 0 &&
         settings.lqr_wheel_rate_gain_micro == 0))
        return false;

    const ControlFault fault = check_limits();
    if (fault != ControlFault::NONE)
    {
        // Uma tentativa de habilitar informa o limite atual. Fora dela,
        // conservar a primeira causa da parada, mesmo após a haste cair.
        state.fault = fault;
        disable();
        return false;
    }

    state.fault = ControlFault::NONE;
    state.balance_reference_rad = state.balance_validated_reference_rad;
    state.enabled = true;
    state.torque_nm = 0.0F;
    next_control_us = 0;
    pendulum_skipped_samples = motor_skipped_samples = 0;
    last_pendulum_sample_us = last_motor_sample_us = 0;
    reset_balance_learning();
    return true;
}

/**
 * @brief Desativa o LQR e zera o torque pedido.
 */
void LqrController::disable()
{
    state.enabled = false;
    state.torque_nm = 0.0F;
}

/**
 * @brief Registra a causa da parada e desativa o controle.
 * @param fault Causa da parada do controle.
 */
void LqrController::trip(ControlFault fault)
{
    if (state.enabled || state.fault == ControlFault::NONE)
        state.fault = fault;
    disable();
}

/**
 * @brief Atualiza os campos derivados usados somente pela telemetria.
 */
void LqrController::refresh_telemetry_state()
{
    state.balance_wheel_rms_rad_s = std::sqrt(std::max(0.0F, balance_wheel_square));
}

/**
 * @brief Identifica o modo e a calibração de leitura da haste.
 * @return Assinatura armazenada com a referência de equilíbrio.
 */
uint32_t LqrController::balance_sensor_signature() const
{
    uint32_t signature = 2166136261U;
    add_balance_signature_value(signature, static_cast<uint32_t>(settings.read_mode));
    add_balance_signature_value(signature, settings.pendulum_zero_mdeg);
    add_balance_signature_value(signature, settings.pendulum_reverse);

    if (settings.read_mode == ReadMode::ANALOG)
    {
        add_balance_signature_value(signature, settings.adc_vref_mv);
        add_balance_signature_value(signature, static_cast<uint32_t>(settings.pendulum_min_mv));
        add_balance_signature_value(signature, static_cast<uint32_t>(settings.pendulum_max_mv));

        for (const auto correction : settings.pendulum_adc_correction_mv)
            add_balance_signature_value(signature, static_cast<uint32_t>(correction));
    }

    return signature;
}

/**
 * @brief Converte a velocidade da roda para o referencial inercial.
 * @return Velocidade absoluta da roda em rad/s.
 */
float LqrController::absolute_wheel_speed() const
{
    // O sinal do ganho angular identifica a orientação da haste em relação
    // ao torque/encoder da roda no modelo identificado.
    const float direction = settings.lqr_angle_gain_micro < 0 ? 1.0F : -1.0F;
    return state.wheel_speed_rad_s + direction * state.pendulum_speed_rad_s;
}

/**
 * @brief Restaura a referência compatível com a leitura ativa.
 * @param calibration Registro de calibração a restaurar.
 * @return Verdadeiro se a validade, assinatura e amplitude foram aceitas.
 */
bool LqrController::restore_balance(const BalanceCalibration & calibration)
{
    const float reference_rad = static_cast<float>(calibration.reference_mdeg * M_PI / 180000.0);
    if (calibration.valid != 1 || calibration.sensor_signature != balance_sensor_signature() ||
        std::abs(reference_rad) > balance_max_reference_rad)
        return false;
    balance_calibration = calibration;
    state.balance_reference_rad = state.balance_validated_reference_rad = reference_rad;
    return true;
}

/**
 * @brief Reinicia o aprendizado a partir da velocidade atual da roda.
 */
void LqrController::reset_balance_learning()
{
    last_balance_us = 0;
    clear_balance_window();
    balance_body_rate_rad_s = balance_torque_nm = 0;
    state.balance_wheel_mean_rad_s = absolute_wheel_speed();
    balance_wheel_square = state.balance_wheel_mean_rad_s * state.balance_wheel_mean_rad_s;
    balance_previous_rms_rad_s = -1;
}

/**
 * @brief Zera o acumulador e a duração da janela de avaliação.
 */
void LqrController::clear_balance_window()
{
    balance_window_us = 0;
    balance_batch_us = 0;
    balance_window_s = 0;
    balance_window_sum = 0;
    balance_window_square = 0;
    balance_reference_sum = 0;
    balance_reference_time_sum = 0;
    balance_batch_s = 0.0F;
    balance_batch_sum = 0.0F;
    balance_batch_square = 0.0F;
    balance_batch_ref_sum = 0.0F;
    balance_batch_ref_time_sum = 0.0F;
    balance_batch_count = 0;
}

/**
 * @brief Transfere o sublote em float para os acumuladores double da janela.
 */
void LqrController::flush_balance_batch()
{
    if (balance_batch_count == 0)
        return;
    balance_reference_time_sum += balance_window_s * static_cast<double>(balance_batch_ref_sum) +
                                  static_cast<double>(balance_batch_ref_time_sum);
    balance_window_us += balance_batch_us;
    balance_window_s = static_cast<double>(balance_window_us) * 1.0e-6;
    balance_window_sum += static_cast<double>(balance_batch_sum);
    balance_window_square += static_cast<double>(balance_batch_square);
    balance_reference_sum += static_cast<double>(balance_batch_ref_sum);
    balance_batch_us = 0;
    balance_batch_s = 0.0F;
    balance_batch_sum = 0.0F;
    balance_batch_square = 0.0F;
    balance_batch_ref_sum = 0.0F;
    balance_batch_ref_time_sum = 0.0F;
    balance_batch_count = 0;
}

/**
 * @brief Ajusta e valida uma referência para descarregar a velocidade média da roda.
 * @param now_us Instante atual em microssegundos.
 * @param requested_nm Torque pedido pelo controle em N·m.
 * @param limit_nm Limite de torque em N·m.
 */
void LqrController::update_balance(int64_t now_us, float requested_nm, float limit_nm)
{
    // Caso comum (adaptação desligada): sai antes de calcular dt e sem tocar na
    // janela. last_balance_us é registrado mesmo nesse caso.
    if (!settings.balance_adaptation_enabled || settings.lqr_angle_gain_micro == 0 ||
        settings.lqr_wheel_rate_gain_micro == 0)
    {
        state.balance_phase = 0;
        last_balance_us = now_us;
        return;
    }
    const int64_t elapsed_us = last_balance_us == 0
                                 ? static_cast<int64_t>(settings.control_period_us)
                                 : now_us - last_balance_us;
    last_balance_us = now_us;
    if (elapsed_us <= 0 || elapsed_us > 100000)
    {
        state.balance_phase = 0;
        return;
    }
    const float dt_s =
      static_cast<float>(static_cast<int32_t>(elapsed_us)) * microseconds_to_seconds;
    const bool nominal_dt = elapsed_us == static_cast<int64_t>(settings.control_period_us);
    const float wheel_absolute = absolute_wheel_speed();
    update_balance_filters(dt_s, nominal_dt, wheel_absolute);
    const float direction = requested_nm < 0.0F ? -1.0F : 1.0F;
    const float available_nm = std::clamp(
      balance_stall_torque_nm - direction * balance_emf_torque_per_rad_s * state.wheel_speed_rad_s,
      0.0F,
      limit_nm);
    const float steady_limit_nm = std::min(limit_nm, balance_stall_torque_nm);
    const bool saturated = requested_nm != 0.0F && std::abs(requested_nm) >= .9F * available_nm;
    // O passo em referência altera o torque no sentido de -K_roda*ω_absoluta.
    const bool step_reduces_torque =
      requested_nm * static_cast<float>(settings.lqr_wheel_rate_gain_micro) * wheel_absolute > 0.0F;
    const bool body_in_range = std::abs(state.pendulum_angle_rad) < balance_max_reference_rad &&
                               std::abs(state.pendulum_speed_rad_s) < 1.0F;
    const bool may_integrate = body_in_range && (!saturated || step_reduces_torque);
    float max_step_rad = balance_max_step_rate_rad_s * dt_s;
    if (saturated && may_integrate)
    {
        // Limita o alívio ao ponto de torque zero durante saturação.
        const float angle_gain_nm_rad =
          std::abs(static_cast<float>(settings.lqr_angle_gain_micro)) * microseconds_to_seconds;
        max_step_rad = std::min(max_step_rad, std::abs(requested_nm) / angle_gain_nm_rad);
    }
    if (may_integrate && apply_balance_step(dt_s, wheel_absolute, max_step_rad))
    {
        clear_balance_window();
        state.balance_phase = 4;
        return;
    }

    if (!body_in_range || saturated)
    {
        // Um pico isolado pausa a coleta. A janela é descartada quando
        // também há afastamento, movimento ou esforço sustentado.
        if (std::abs(state.pendulum_angle_rad - state.balance_reference_rad) >= pi_over_120_f ||
            std::abs(balance_body_rate_rad_s) >= .12F || balance_torque_nm >= .5F * steady_limit_nm)
            clear_balance_window();
        state.balance_phase = may_integrate ? 2 : 5;
        return;
    }

    validate_balance_window(elapsed_us, dt_s, wheel_absolute, steady_limit_nm);
}

/**
 * @brief Atualiza as médias e os filtros lentos do visor e da validação.
 * @param dt_s Intervalo real desde a última atualização em segundos.
 * @param nominal_dt Indica intervalo igual ao período nominal do LQR.
 * @param wheel_absolute Velocidade absoluta da roda em rad/s.
 */
void LqrController::update_balance_filters(float dt_s, bool nominal_dt, float wheel_absolute)
{
    // Estes filtros atendem ao visor e à validação. A compensação usa a
    // velocidade já filtrada pelo estimador, sem acrescentar atraso à malha.
    const float weight =
      nominal_dt ? balance_nominal_weight : dt_s / (balance_filter_time_constant_s + dt_s);
    state.balance_wheel_mean_rad_s += weight * (wheel_absolute - state.balance_wheel_mean_rad_s);
    balance_wheel_square += weight * (wheel_absolute * wheel_absolute - balance_wheel_square);
    const float slow_weight = nominal_dt ? balance_nominal_slow_weight : dt_s / (0.5F + dt_s);
    balance_body_rate_rad_s += slow_weight * (state.pendulum_speed_rad_s - balance_body_rate_rad_s);
    balance_torque_nm += slow_weight * (std::abs(state.torque_nm) - balance_torque_nm);
}

/**
 * @brief Aplica o passo integral na referência e informa a saturação.
 * @param dt_s Intervalo real desde a última atualização em segundos.
 * @param wheel_absolute Velocidade absoluta da roda em rad/s.
 * @param max_step_rad Magnitude máxima da mudança de referência em radianos.
 * @return Verdadeiro quando a referência atingiu o limite.
 */
bool LqrController::apply_balance_step(float dt_s, float wheel_absolute, float max_step_rad)
{
    if (std::abs(wheel_absolute) > .1F)
    {
        // Ação integral sobre o momento da roda. O LQR pode frear e inverter
        // o giro enquanto estabiliza a haste, sem aguardar a janela de RMS.
        const float step_rad =
          std::clamp(-balance_ratio * wheel_absolute * dt_s * balance_inverse_adaptation_s,
                     -max_step_rad,
                     max_step_rad);
        state.balance_reference_rad = std::clamp(state.balance_reference_rad + step_rad,
                                                 -balance_max_reference_rad,
                                                 balance_max_reference_rad);
    }
    return std::abs(state.balance_reference_rad) >= balance_max_reference_rad - 1e-6F;
}

/**
 * @brief Acumula a janela de validação e publica a referência validada.
 * @param elapsed_us Intervalo inteiro desde a última atualização em microssegundos.
 * @param dt_s Intervalo real desde a última atualização em segundos.
 * @param wheel_absolute Velocidade absoluta da roda em rad/s.
 * @param limit_nm Limite de torque em N·m.
 */
void LqrController::validate_balance_window(int64_t elapsed_us,
                                            float dt_s,
                                            float wheel_absolute,
                                            float limit_nm)
{
    state.balance_phase =
      balance_calibration.valid == 1 && std::abs(state.balance_wheel_mean_rad_s) < .5F &&
          std::abs(state.balance_reference_rad - state.balance_validated_reference_rad) <
            pi_over_3600_f
        ? 3
        : 2;

    const bool steady =
      std::abs(state.pendulum_angle_rad - state.balance_reference_rad) < pi_over_120_f &&
      std::abs(balance_body_rate_rad_s) < .12F && balance_torque_nm < .5F * limit_nm;
    if (!steady)
    {
        clear_balance_window();
        return;
    }

    const float reference_dt = state.balance_reference_rad * dt_s;
    balance_batch_ref_time_sum += reference_dt * (balance_batch_s + dt_s * 0.5F);
    balance_batch_us += elapsed_us;
    balance_batch_s += dt_s;
    balance_batch_sum += wheel_absolute * dt_s;
    balance_batch_square += wheel_absolute * wheel_absolute * dt_s;
    balance_batch_ref_sum += reference_dt;

    // A velocidade é corrigida desde o primeiro ciclo. A janela completa
    // apenas decide se a referência pode substituir a calibração persistida.
    if (++balance_batch_count < balance_batch_ticks &&
        balance_window_us + balance_batch_us < balance_validation_us)
        return;

    flush_balance_batch();
    if (balance_window_us < balance_validation_us)
        return;

    const float mean_rad_s = static_cast<float>(balance_window_sum / balance_window_s);
    const float rms_rad_s = static_cast<float>(std::sqrt(balance_window_square / balance_window_s));
    const float reference_rad = static_cast<float>(balance_reference_sum / balance_window_s);
    // Tendência linear da referência: não confundir oscilação rápida com
    // deslocamento sustentado do ponto de equilíbrio.
    const double reference_drift_rad =
      12 * (balance_reference_time_sum - balance_window_s * balance_reference_sum * .5) /
      (balance_window_s * balance_window_s);
    const float tolerance_rad_s = std::max(.05F, balance_previous_rms_rad_s * .1F);

    if (std::abs(mean_rad_s) < .5F && std::abs(reference_drift_rad) < M_PI / 3600 &&
        (balance_previous_rms_rad_s < 0 ||
         rms_rad_s <= balance_previous_rms_rad_s + tolerance_rad_s))
    {
        balance_calibration = {1,
                               balance_sensor_signature(),
                               static_cast<int32_t>(std::lround(reference_rad * 180000 / M_PI))};
        state.balance_validated_reference_rad =
          static_cast<float>(balance_calibration.reference_mdeg * M_PI / 180000);
        state.balance_phase = 3;
    }

    balance_previous_rms_rad_s = rms_rad_s;
    clear_balance_window();
}
