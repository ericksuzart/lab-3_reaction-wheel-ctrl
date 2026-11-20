#include "Controller.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include "encoders/angle_math.h"

namespace
{
constexpr float pi_f = static_cast<float>(M_PI);
constexpr float full_turn_f = static_cast<float>(full_turn_rad);
constexpr float pi_over_120_f = static_cast<float>(M_PI / 120.0);
constexpr float pi_over_3600_f = static_cast<float>(M_PI / 3600.0);
constexpr float microseconds_to_seconds = 1.0e-6F;

}  // namespace

void Controller::apply_settings(const BenchSettings & requested)
{
    settings = requested;
    state = {};
    previous_pendulum = {};
    previous_motor = {};
    pendulum_ready = motor_ready = false;
    next_control_us = 0;
    balance_calibration = {};
    reset_balance_learning();

    // Deriva em apply_settings o que antes era recalculado a cada tick.
    pendulum_limit_rad = static_cast<float>(settings.pendulum_limit_mdeg * M_PI / 180000.0);
    wheel_limit_rad_s = static_cast<float>(settings.wheel_limit_mrad_s) / 1000.0F;
    torque_limit_nm = static_cast<float>(std::min(
      settings.torque_limit_unm / 1000000.0,
      settings.torque_constant_unm_a / 1000000.0 * settings.current_limit_ma / 1000.0));
    pendulum_rate_time_constant_s =
      1.0F / (2.0F * pi_f * static_cast<float>(settings.pendulum_rate_cutoff_hz));
    motor_rate_time_constant_s =
      1.0F / (2.0F * pi_f * static_cast<float>(settings.motor_rate_cutoff_hz));
    reset_rate_window(pendulum_rate_window);
    reset_rate_window(motor_rate_window);
    balance_recovering_angle_rad = static_cast<float>(
      std::min(static_cast<double>(M_PI / 36.0), settings.pendulum_limit_mdeg * M_PI / 360000.0));
    balance_max_reference_rad = static_cast<float>(
      std::min(static_cast<double>(settings.balance_max_offset_mdeg),
               settings.pendulum_limit_mdeg * .25) * M_PI / 180000.0);
    balance_max_step_rate_rad_s =
      static_cast<float>(settings.balance_max_rate_mdeg_s * M_PI / 180000.0);
    balance_ratio = settings.lqr_angle_gain_micro == 0
                      ? 0.0F
                      : static_cast<float>(settings.lqr_wheel_rate_gain_micro) /
                          static_cast<float>(settings.lqr_angle_gain_micro);
    const float adaptation_s = settings.balance_adaptation_time_ms / 1000.0F;
    balance_inverse_adaptation_s = 1.0F / adaptation_s;
    balance_filter_time_constant_s = adaptation_s / 5.0F;
    balance_validation_s = std::max(60.0F, 3.0F * adaptation_s);
}

ControlFault Controller::check_samples(const EncoderSamples & samples, int64_t now_us) const
{
    // O laço de duas amostras já compila compacto em -O2 (sem memset/calls);
    // mantê-lo preserva a ordem e a semântica originais.
    for (const AngleSample * sample : {&samples.pendulum, &samples.motor})
    {
        if (!sample->valid || !std::isfinite(sample->angle_rad) || sample->angle_rad < 0.0F ||
            sample->angle_rad >= full_turn_f)
            return ControlFault::INVALID_SAMPLE;
        if (sample->time_us <= 0 || sample->time_us > now_us ||
            now_us - sample->time_us > settings.sample_timeout_us)
            return ControlFault::STALE_SAMPLE;
    }
    if (samples.read_mode != settings.read_mode)
        return ControlFault::INVALID_SAMPLE;
    if (std::llabs(samples.pendulum.time_us - samples.motor.time_us) > settings.sample_skew_us)
        return ControlFault::SAMPLE_SKEW;
    return ControlFault::NONE;
}

void Controller::reset_rate_window(RateWindow & window)
{
    window = {};
}

bool Controller::estimate_speed(const AngleSample & sample,
                                AngleSample & previous,
                                RateWindow & window,
                                bool & ready,
                                float & speed_rad_s,
                                uint32_t period_us,
                                float time_constant_s)
{
    if (sample.time_us == previous.time_us)
        return true;  // FOC pode repetir a amostra; não derivar novamente.
    if (previous.time_us == 0)
    {
        previous = sample;
        reset_rate_window(window);
        window.time_us[0] = sample.time_us;
        window.angle_rad[0] = sample.angle_rad;
        window.last_unwrapped_rad = sample.angle_rad;
        window.initialized = true;
        window.count = 1;
        window.head = 1;
        return true;
    }
    const int64_t elapsed_us = sample.time_us - previous.time_us;
    if (elapsed_us <= 0 || elapsed_us > period_us * 3 / 2)
        return false;
    // angle_difference(float, float) de angle_math.h cobre a passagem de 0/2π
    // e mantém o ângulo contínuo dentro da janela.
    window.last_unwrapped_rad +=
      static_cast<double>(angle_difference(sample.angle_rad, previous.angle_rad));
    window.time_us[window.head] = sample.time_us;
    window.angle_rad[window.head] = window.last_unwrapped_rad;
    window.head = (window.head + 1) % RateWindow::capacity;
    if (window.count < RateWindow::capacity)
        ++window.count;

    // Janela alvo de ~6 ms (limitada a 3–12 ms e à capacidade): a diferença de
    // uma amostra a 1 ms tem ruído de quantização de 1,53 rad/s; a regressão
    // sobre a janela reduz o ruído sem o atraso de um passa-baixas lento.
    const int64_t target_span_us =
      std::clamp<int64_t>(6 * static_cast<int64_t>(period_us), 3000, 12000);
    const int64_t newest_us = sample.time_us;
    while (window.count > 3)
    {
        const int oldest = (window.head + RateWindow::capacity - window.count) % RateWindow::capacity;
        if (newest_us - window.time_us[oldest] <= target_span_us)
            break;
        --window.count;
    }

    const int count = window.count;
    const int oldest = (window.head + RateWindow::capacity - count) % RateWindow::capacity;
    double mean_x = 0.0;
    double mean_y = 0.0;
    for (int i = 0; i < count; ++i)
    {
        const int offset = (oldest + i) % RateWindow::capacity;
        mean_x += static_cast<double>(window.time_us[offset] - newest_us) * microseconds_to_seconds;
        mean_y += window.angle_rad[offset];
    }
    mean_x /= count;
    mean_y /= count;
    double sxx = 0.0;
    double sxy = 0.0;
    for (int i = 0; i < count; ++i)
    {
        const int offset = (oldest + i) % RateWindow::capacity;
        const double dx =
          static_cast<double>(window.time_us[offset] - newest_us) * microseconds_to_seconds - mean_x;
        sxx += dx * dx;
        sxy += dx * (window.angle_rad[offset] - mean_y);
    }
    if (sxx <= 0.0)
        return false;
    const double slope_rad_s = sxy / sxx;
    if (!std::isfinite(slope_rad_s) || std::abs(slope_rad_s) > 2000.0)
        return false;
    // O passa-baixas de primeira ordem continua depois da regressão, com dt
    // real, para manter o comportamento dos cortes de velocidade configurados.
    const float dt_s = static_cast<float>(elapsed_us) * microseconds_to_seconds;
    const float weight = dt_s / (time_constant_s + dt_s);
    const float slope = static_cast<float>(slope_rad_s);
    speed_rad_s = ready ? speed_rad_s + weight * (slope - speed_rad_s) : slope;
    previous = sample;
    ready = true;
    return true;
}

ControlFault Controller::check_limits() const
{
    if (std::abs(state.pendulum_angle_rad) > pendulum_limit_rad)
        return ControlFault::PENDULUM_LIMIT;
    if (std::abs(state.wheel_speed_rad_s) > wheel_limit_rad_s)
        return ControlFault::WHEEL_LIMIT;
    return ControlFault::NONE;
}

void Controller::update(const EncoderSamples & samples, int64_t now_us)
{
    ControlFault fault = check_samples(samples, now_us);
    if (fault == ControlFault::NONE && (!estimate_speed(samples.pendulum,
                                                        previous_pendulum,
                                                        pendulum_rate_window,
                                                        pendulum_ready,
                                                        state.pendulum_speed_rad_s,
                                                        settings.pendulum_period_us,
                                                        pendulum_rate_time_constant_s) ||
                                        !estimate_speed(samples.motor,
                                                        previous_motor,
                                                        motor_rate_window,
                                                        motor_ready,
                                                        state.wheel_speed_rad_s,
                                                        settings.motor_period_us,
                                                        motor_rate_time_constant_s)))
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
        previous_pendulum = previous_motor = {};
        reset_rate_window(pendulum_rate_window);
        reset_rate_window(motor_rate_window);
        pendulum_ready = motor_ready = state.ready = false;
        return;
    }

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
    // LQR em float: o resultado continua em N·m e o clamp usa o limite
    // pré-calculado em apply_settings; não há mais soft-float double no tick.
    const float torque_nm =
      -(static_cast<float>(settings.lqr_angle_gain_micro) *
          (state.pendulum_angle_rad - state.balance_reference_rad) +
        static_cast<float>(settings.lqr_pendulum_rate_gain_micro) *
          state.pendulum_speed_rad_s +
        static_cast<float>(settings.lqr_wheel_rate_gain_micro) * state.wheel_speed_rad_s) *
      microseconds_to_seconds;
    state.torque_nm = std::clamp(torque_nm, -torque_limit_nm, torque_limit_nm);
    update_balance(now_us, torque_nm, torque_limit_nm);
}

bool Controller::enable()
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
    reset_balance_learning();
    return true;
}

void Controller::disable()
{
    state.enabled = false;
    state.torque_nm = 0.0F;
}

void Controller::trip(ControlFault fault)
{
    if (state.enabled || state.fault == ControlFault::NONE)
        state.fault = fault;
    disable();
}

uint32_t Controller::balance_sensor_signature() const
{
    uint32_t signature = 2166136261U;
    const auto add = [&signature](uint32_t value) {
        signature = (signature ^ value) * 16777619U;
    };
    add(static_cast<uint32_t>(settings.read_mode));
    add(settings.pendulum_zero_mdeg);
    add(settings.pendulum_reverse);
    if (settings.read_mode == ReadMode::ANALOG)
    {
        add(settings.adc_vref_mv);
        add(static_cast<uint32_t>(settings.pendulum_min_mv));
        add(static_cast<uint32_t>(settings.pendulum_max_mv));
        for (const auto correction : settings.pendulum_adc_correction_mv)
            add(static_cast<uint32_t>(correction));
    }
    return signature;
}

float Controller::absolute_wheel_speed() const
{
    // O sinal do ganho angular identifica a orientação da haste em relação
    // ao torque/encoder da roda no modelo identificado.
    const float direction = settings.lqr_angle_gain_micro < 0 ? 1.0F : -1.0F;
    return state.wheel_speed_rad_s + direction * state.pendulum_speed_rad_s;
}

bool Controller::restore_balance(const BalanceCalibration & calibration)
{
    const float limit_mdeg = std::min(static_cast<float>(settings.balance_max_offset_mdeg),
                                      settings.pendulum_limit_mdeg * .25F);
    if (calibration.version != 1 || calibration.sensor_signature != balance_sensor_signature() ||
        static_cast<double>(std::abs(static_cast<int64_t>(calibration.reference_mdeg))) > limit_mdeg)
        return false;
    balance_calibration = calibration;
    state.balance_reference_rad = state.balance_validated_reference_rad =
      static_cast<float>(calibration.reference_mdeg * M_PI / 180000.0);
    return true;
}

void Controller::reset_balance_learning()
{
    last_balance_us = 0;
    clear_balance_window();
    balance_body_rate_rad_s = balance_torque_nm = 0;
    state.balance_wheel_mean_rad_s = absolute_wheel_speed();
    balance_wheel_square = state.balance_wheel_mean_rad_s * state.balance_wheel_mean_rad_s;
    balance_previous_rms_rad_s = -1;
}

void Controller::clear_balance_window()
{
    balance_window_s = 0;
    balance_window_sum = 0;
    balance_window_square = 0;
    balance_reference_sum = 0;
    balance_reference_time_sum = 0;
}

void Controller::update_balance(int64_t now_us, float requested_nm, float limit_nm)
{
    // Caso comum (adaptação desligada): sai antes de calcular dt e sem tocar na
    // janela. last_balance_us continua registrado como antes.
    if (!settings.balance_adaptation_enabled || settings.lqr_angle_gain_micro == 0 ||
        settings.lqr_wheel_rate_gain_micro == 0)
    {
        state.balance_phase = 0;
        last_balance_us = now_us;
        return;
    }
    const float dt_s = last_balance_us == 0 ? settings.control_period_us * microseconds_to_seconds
                                            : static_cast<float>(now_us - last_balance_us) *
                                                microseconds_to_seconds;
    last_balance_us = now_us;
    if (dt_s <= 0 || dt_s > .1F)
    {
        state.balance_phase = 0;
        return;
    }
    const float wheel_absolute = absolute_wheel_speed();
    // Estes filtros atendem ao visor e à validação. A compensação usa a
    // velocidade já filtrada pelo estimador, sem acrescentar atraso à malha.
    const float weight = dt_s / (balance_filter_time_constant_s + dt_s);
    state.balance_wheel_mean_rad_s += weight * (wheel_absolute - state.balance_wheel_mean_rad_s);
    balance_wheel_square += weight * (wheel_absolute * wheel_absolute - balance_wheel_square);
    state.balance_wheel_rms_rad_s = std::sqrt(std::max(0.0F, balance_wheel_square));
    const float slow_weight = dt_s / (.5F + dt_s);
    balance_body_rate_rad_s += slow_weight * (state.pendulum_speed_rad_s - balance_body_rate_rad_s);
    balance_torque_nm += slow_weight * (std::abs(state.torque_nm) - balance_torque_nm);
    const bool recovering = std::abs(state.pendulum_angle_rad) < balance_recovering_angle_rad &&
                            std::abs(state.pendulum_speed_rad_s) < 1.0F &&
                            std::abs(requested_nm) < .9F * limit_nm;
    if (!recovering)
    {
        // Um pico isolado pausa a integração e a coleta. Descartar toda a
        // janela apenas quando também há afastamento ou movimento sustentado.
        if (std::abs(state.pendulum_angle_rad - state.balance_reference_rad) >= pi_over_120_f ||
            std::abs(balance_body_rate_rad_s) >= .12F || balance_torque_nm >= .5F * limit_nm)
            clear_balance_window();
        state.balance_phase = 5;
        return;
    }
    const float max_step_rad = balance_max_step_rate_rad_s * dt_s;
    if (std::abs(wheel_absolute) > .1F)
    {
        // Ação integral sobre o momento da roda. O LQR pode frear e inverter
        // o giro enquanto estabiliza a haste, sem aguardar a janela de RMS.
        const float step_rad = std::clamp(
          -balance_ratio * wheel_absolute * dt_s * balance_inverse_adaptation_s,
          -max_step_rad, max_step_rad);
        state.balance_reference_rad = std::clamp(state.balance_reference_rad + step_rad,
                                                 -balance_max_reference_rad,
                                                 balance_max_reference_rad);
    }
    if (std::abs(state.balance_reference_rad) >= balance_max_reference_rad - 1e-6F)
    {
        clear_balance_window();
        state.balance_phase = 4;
        return;
    }
    state.balance_phase = balance_calibration.version == 1 &&
                            std::abs(state.balance_wheel_mean_rad_s) < .5F &&
                            std::abs(state.balance_reference_rad -
                                     state.balance_validated_reference_rad) < pi_over_3600_f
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
    balance_reference_time_sum += state.balance_reference_rad * (balance_window_s + dt_s * .5) * dt_s;
    balance_window_s += dt_s;
    balance_window_sum += wheel_absolute * dt_s;
    balance_window_square += wheel_absolute * wheel_absolute * dt_s;
    balance_reference_sum += state.balance_reference_rad * dt_s;
    // A velocidade é corrigida desde o primeiro ciclo. A janela completa
    // apenas decide se a referência pode substituir a calibração persistida.
    if (balance_window_s < balance_validation_s)
        return;
    const float mean_rad_s = static_cast<float>(balance_window_sum / balance_window_s);
    const float rms_rad_s = static_cast<float>(std::sqrt(balance_window_square / balance_window_s));
    const float reference_rad = static_cast<float>(balance_reference_sum / balance_window_s);
    // Tendência linear da referência: não confundir oscilação rápida com
    // deslocamento sustentado do ponto de equilíbrio.
    const double reference_drift_rad = 12 * (balance_reference_time_sum -
      balance_window_s * balance_reference_sum * .5) / (balance_window_s * balance_window_s);
    const float tolerance_rad_s = std::max(.05F, balance_previous_rms_rad_s * .1F);
    if (std::abs(mean_rad_s) < .5F && std::abs(reference_drift_rad) < M_PI / 3600 &&
        (balance_previous_rms_rad_s < 0 || rms_rad_s <= balance_previous_rms_rad_s + tolerance_rad_s))
    {
        balance_calibration = {1, balance_sensor_signature(),
          static_cast<int32_t>(std::lround(reference_rad * 180000 / M_PI))};
        state.balance_validated_reference_rad = static_cast<float>(balance_calibration.reference_mdeg * M_PI / 180000);
        state.balance_phase = 3;
    }
    balance_previous_rms_rad_s = rms_rad_s;
    clear_balance_window();
}
