#include <cassert>
#include <cmath>
#include <limits>

#include "control/Controller.h"
#include "encoders/angle_math.h"

static EncoderSamples samples_at(int64_t time_us, double pendulum, double motor)
{
    EncoderSamples samples;
    samples.pendulum = {wrap_angle(pendulum), wrap_angle(pendulum), time_us, true};
    samples.motor = {wrap_angle(motor), wrap_angle(motor), time_us, true};
    return samples;
}

static BenchSettings configured()
{
    BenchSettings settings;
    settings.pendulum_period_us = settings.motor_period_us = 5000;
    settings.lqr_angle_gain_micro = -200000;
    settings.lqr_pendulum_rate_gain_micro = -10000;
    settings.lqr_wheel_rate_gain_micro = -1000;
    settings.torque_constant_unm_a = 100000;
    return settings;
}

static void warm(Controller & controller, const BenchSettings & settings)
{
    controller.apply_settings(settings);
    controller.update(samples_at(100000, -0.01, 6.27), 100000);
    assert(!controller.get_state().ready && !controller.enable());
    controller.update(samples_at(105000, 0.0, 0.01), 105000);
    assert(controller.get_state().ready);
}

int main()
{
    BenchSettings settings = configured();
    Controller controller;
    warm(controller, settings);
    assert(std::abs(controller.get_state().pendulum_speed_rad_s - 2) < 0.001);
    assert(std::abs(controller.get_state().wheel_speed_rad_s -
                    (full_turn_rad - 6.27 + 0.01) / 0.005) < 0.001);
    assert(controller.enable());
    auto samples = samples_at(105000, 0.0, 0.01);
    controller.update(samples, 106000);
    assert(std::abs(controller.get_state().torque_nm - 0.01F) < 1e-6);
    const float speed = controller.get_state().wheel_speed_rad_s;
    controller.update(samples, 107000);  // Amostra repetida mantém a derivada.
    assert(controller.get_state().wheel_speed_rad_s == speed);
    controller.update(samples, 140001);
    assert(!controller.get_state().enabled && controller.get_state().torque_nm == 0);
    assert(controller.get_state().fault == ControlFault::STALE_SAMPLE);
    controller.update(samples_at(145000, 0, 0), 145000);
    controller.update(samples_at(150000, 0, 0), 150000);
    assert(!controller.get_state().enabled);  // Nunca rearma automaticamente.
    assert(controller.enable());
    samples = samples_at(155000, 0.3, 0);
    controller.update(samples, 155000);
    assert(controller.get_state().fault == ControlFault::PENDULUM_LIMIT);
    assert(!controller.get_state().enabled);

    warm(controller, settings);
    assert(controller.enable());
    samples = samples_at(110000, 0, 0);
    samples.motor.time_us = 90000;
    controller.update(samples, 110000);
    assert(controller.get_state().fault == ControlFault::SAMPLE_SKEW);
    warm(controller, settings);
    assert(controller.enable());
    samples = samples_at(110000, 0, 0);
    samples.motor.valid = false;
    controller.update(samples, 110000);
    assert(controller.get_state().fault == ControlFault::INVALID_SAMPLE);
    warm(controller, settings);
    assert(controller.enable());
    samples = samples_at(104999, 0, 0);
    controller.update(samples, 110000);
    assert(controller.get_state().fault == ControlFault::SAMPLE_TIMING);
    warm(controller, settings);
    assert(controller.enable());
    controller.update(samples_at(115000, 0, 0), 115000);
    assert(controller.get_state().fault == ControlFault::SAMPLE_TIMING);
    warm(controller, settings);
    assert(controller.enable());
    samples = samples_at(110000, 0, 0);
    samples.pendulum.angle_rad = std::numeric_limits<float>::quiet_NaN();
    controller.update(samples, 110000);
    assert(controller.get_state().fault == ControlFault::INVALID_SAMPLE);

    settings.wheel_limit_mrad_s = 1000;
    warm(controller, configured());
    controller.apply_settings(settings);
    controller.update(samples_at(100000, 0, 0), 100000);
    controller.update(samples_at(105000, 0, 0), 105000);
    assert(controller.enable());
    controller.update(samples_at(110000, 0, 0.02), 110000);
    assert(controller.get_state().fault == ControlFault::WHEEL_LIMIT);
    settings = configured();
    settings.torque_limit_unm = 100000;
    settings.current_limit_ma = 50;
    warm(controller, settings);
    assert(controller.enable());
    controller.update(samples_at(105000, 0, 0.01), 106000);
    assert(std::abs(controller.get_state().torque_nm - 0.005F) < 1e-6);
    controller.apply_settings(configured());
    assert(!controller.get_state().enabled && !controller.get_state().ready);
    settings = configured();
    settings.torque_constant_unm_a = 0;
    warm(controller, settings);
    assert(!controller.enable());
    settings = configured();
    settings.lqr_angle_gain_micro = settings.lqr_pendulum_rate_gain_micro =
      settings.lqr_wheel_rate_gain_micro = 0;
    warm(controller, settings);
    assert(!controller.enable());
}
