#include "Controller.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include "encoders/angle_math.h"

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
}

ControlFault Controller::check_samples(const EncoderSamples & samples, int64_t now_us) const
{
    for (const AngleSample * sample : {&samples.pendulum, &samples.motor})
    {
        if (!sample->valid || !std::isfinite(sample->angle_rad) || sample->angle_rad < 0.0F ||
            sample->angle_rad >= static_cast<float>(full_turn_rad))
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

bool Controller::estimate_speed(const AngleSample & sample,
                                AngleSample & previous,
                                bool & ready,
                                float & speed_rad_s,
                                uint32_t period_us,
                                uint32_t cutoff_hz)
{
    if (sample.time_us == previous.time_us)
        return true;  // FOC pode repetir a amostra; não derivar novamente.
    if (previous.time_us == 0)
    {
        previous = sample;
        return true;
    }
    const int64_t elapsed_us = sample.time_us - previous.time_us;
    if (elapsed_us <= 0 || elapsed_us > period_us * 3 / 2)
        return false;
    const float derivative_rad_s = static_cast<float>(
      angle_difference(sample.angle_rad, previous.angle_rad) * 1000000.0 /
      static_cast<double>(elapsed_us));
    if (!std::isfinite(derivative_rad_s) || std::abs(derivative_rad_s) > 2000)
        return false;
    // Um passo do AS5600 a cada 5 ms corresponde a 0,307 rad/s. Filtrar a
    // derivada reduz esse degrau sem atrasar o ângulo nem repetir a integração.
    // Passa-baixas de primeira ordem, com dt real e o corte do encoder.
    const float dt_s = static_cast<float>(elapsed_us) / 1000000.0F;
    const float time_constant_s = 1.0F / (2.0F * static_cast<float>(M_PI) *
                                       static_cast<float>(cutoff_hz));
    const float weight = dt_s / (time_constant_s + dt_s);
    speed_rad_s = ready ? speed_rad_s + weight * (derivative_rad_s - speed_rad_s)
                       : derivative_rad_s;
    previous = sample;
    ready = true;
    return true;
}

ControlFault Controller::check_limits() const
{
    if (std::abs(state.pendulum_angle_rad) > settings.pendulum_limit_mdeg * M_PI / 180000.0)
        return ControlFault::PENDULUM_LIMIT;
    if (std::abs(state.wheel_speed_rad_s) >
        static_cast<float>(settings.wheel_limit_mrad_s) / 1000.0F)
        return ControlFault::WHEEL_LIMIT;
    return ControlFault::NONE;
}

void Controller::update(const EncoderSamples & samples, int64_t now_us)
{
    ControlFault fault = check_samples(samples, now_us);
    if (fault == ControlFault::NONE && (!estimate_speed(samples.pendulum,
                                                        previous_pendulum,
                                                        pendulum_ready,
                                                        state.pendulum_speed_rad_s,
                                                        settings.pendulum_period_us,
                                                        settings.pendulum_rate_cutoff_hz) ||
                                        !estimate_speed(samples.motor,
                                                        previous_motor,
                                                        motor_ready,
                                                        state.wheel_speed_rad_s,
                                                        settings.motor_period_us,
                                                        settings.motor_rate_cutoff_hz)))
        fault = ControlFault::SAMPLE_TIMING;

    if (fault != ControlFault::NONE)
    {
        trip(fault);
        previous_pendulum = previous_motor = {};
        pendulum_ready = motor_ready = state.ready = false;
        return;
    }

    state.pendulum_angle_rad = static_cast<float>(angle_difference(samples.pendulum.angle_rad, 0));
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
    next_control_us = now_us + settings.control_period_us;
    const double torque_nm =
      -(settings.lqr_angle_gain_micro * static_cast<double>(state.pendulum_angle_rad - state.balance_reference_rad) +
        settings.lqr_pendulum_rate_gain_micro * static_cast<double>(state.pendulum_speed_rad_s) +
        settings.lqr_wheel_rate_gain_micro * static_cast<double>(state.wheel_speed_rad_s)) /
      1000000.0;
    const double limit_nm =
      std::min(settings.torque_limit_unm / 1000000.0,
               settings.torque_constant_unm_a / 1000000.0 * settings.current_limit_ma / 1000.0);
    state.torque_nm = static_cast<float>(std::clamp(torque_nm, -limit_nm, limit_nm));
    update_balance(now_us, torque_nm, limit_nm);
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

void Controller::update_balance(int64_t now_us, double requested_nm, double limit_nm)
{
    const float dt_s = last_balance_us == 0 ? settings.control_period_us / 1000000.0F
                                          : static_cast<float>(now_us - last_balance_us) / 1000000.0F;
    last_balance_us = now_us;
    if (!settings.balance_adaptation_enabled || settings.lqr_angle_gain_micro == 0 ||
        settings.lqr_wheel_rate_gain_micro == 0 || dt_s <= 0 || dt_s > .1F)
    {
        state.balance_phase = 0;
        return;
    }
    const float adaptation_s = settings.balance_adaptation_time_ms / 1000.0F;
    const float wheel_absolute = absolute_wheel_speed();
    // Estes filtros atendem ao visor e à validação. A compensação usa a
    // velocidade já filtrada pelo estimador, sem acrescentar atraso à malha.
    const float weight = dt_s / (adaptation_s / 5.0F + dt_s);
    state.balance_wheel_mean_rad_s += weight * (wheel_absolute - state.balance_wheel_mean_rad_s);
    balance_wheel_square += weight * (wheel_absolute * wheel_absolute - balance_wheel_square);
    state.balance_wheel_rms_rad_s = std::sqrt(std::max(0.0F, balance_wheel_square));
    const float slow_weight = dt_s / (.5F + dt_s);
    balance_body_rate_rad_s += slow_weight * (state.pendulum_speed_rad_s - balance_body_rate_rad_s);
    balance_torque_nm += slow_weight * (std::abs(state.torque_nm) - balance_torque_nm);
    const bool recovering = std::abs(state.pendulum_angle_rad) <
                              std::min(static_cast<double>(M_PI / 36), settings.pendulum_limit_mdeg * M_PI / 360000) &&
                            std::abs(state.pendulum_speed_rad_s) < 1 && std::abs(requested_nm) < .9 * limit_nm;
    if (!recovering)
    {
        // Um pico isolado pausa a integração e a coleta. Descartar toda a
        // janela apenas quando também há afastamento ou movimento sustentado.
        if (std::abs(state.pendulum_angle_rad - state.balance_reference_rad) >= M_PI / 120 ||
            std::abs(balance_body_rate_rad_s) >= .12F || balance_torque_nm >= .5 * limit_nm)
            clear_balance_window();
        state.balance_phase = 5;
        return;
    }
    const float max_reference_rad = static_cast<float>(
      std::min(static_cast<double>(settings.balance_max_offset_mdeg), settings.pendulum_limit_mdeg * .25) * M_PI / 180000);
    const float max_step_rad = static_cast<float>(settings.balance_max_rate_mdeg_s * M_PI / 180000) * dt_s;
    const float ratio = static_cast<float>(settings.lqr_wheel_rate_gain_micro) /
                        static_cast<float>(settings.lqr_angle_gain_micro);
    if (std::abs(wheel_absolute) > .1F)
    {
        // Ação integral sobre o momento da roda. O LQR pode frear e inverter
        // o giro enquanto estabiliza a haste, sem aguardar a janela de RMS.
        const float step_rad = std::clamp(-ratio * wheel_absolute * dt_s / adaptation_s,
                                          -max_step_rad, max_step_rad);
        state.balance_reference_rad = std::clamp(state.balance_reference_rad + step_rad,
                                                 -max_reference_rad, max_reference_rad);
    }
    if (std::abs(state.balance_reference_rad) >= max_reference_rad - 1e-6F)
    {
        clear_balance_window();
        state.balance_phase = 4;
        return;
    }
    state.balance_phase = balance_calibration.version == 1 &&
                            std::abs(state.balance_wheel_mean_rad_s) < .5F &&
                            std::abs(state.balance_reference_rad - state.balance_validated_reference_rad) < M_PI / 3600 ? 3 : 2;
    const bool steady = std::abs(state.pendulum_angle_rad - state.balance_reference_rad) < M_PI / 120 &&
                        std::abs(balance_body_rate_rad_s) < .12F && balance_torque_nm < .5 * limit_nm;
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
    const float validation_s = std::max(60.0F, 3.0F * adaptation_s);
    if (balance_window_s < validation_s)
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
