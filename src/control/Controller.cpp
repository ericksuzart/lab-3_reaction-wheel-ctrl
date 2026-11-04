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
      -(settings.lqr_angle_gain_micro * static_cast<double>(state.pendulum_angle_rad) +
        settings.lqr_pendulum_rate_gain_micro * static_cast<double>(state.pendulum_speed_rad_s) +
        settings.lqr_wheel_rate_gain_micro * static_cast<double>(state.wheel_speed_rad_s)) /
      1000000.0;
    const double limit_nm =
      std::min(settings.torque_limit_unm / 1000000.0,
               settings.torque_constant_unm_a / 1000000.0 * settings.current_limit_ma / 1000.0);
    state.torque_nm = static_cast<float>(std::clamp(torque_nm, -limit_nm, limit_nm));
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
    state.enabled = true;
    state.torque_nm = 0.0F;
    next_control_us = 0;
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
