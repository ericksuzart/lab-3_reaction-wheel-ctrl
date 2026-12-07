// Modelo de bancada aproximado; verifica o LqrController real, não o hardware.
#include <cassert>
#include <cmath>

#include "control/LqrController.h"
#include "encoders/angle_math.h"
#include "filters/low_pass_filter.h"

static float quantized_angle(double angle_rad)
{
    constexpr double step_rad = full_turn_rad / 4096;
    return wrap_angle(std::round(angle_rad / step_rad) * step_rad);
}

static void recover(double initial_deg, ReadMode read_mode, bool tuned = false)
{
    BenchSettings settings;
    settings.read_mode = read_mode;
    settings.motor_period_us = read_mode == ReadMode::ANALOG ? 5000 : 2000;
    settings.pendulum_period_us = read_mode == ReadMode::ANALOG ? 10000 : 5000;
    settings.motor_filter_cutoff_hz = 40;
    settings.pendulum_filter_cutoff_hz = 20;
    settings.motor_rate_cutoff_hz = 40;
    settings.pendulum_rate_cutoff_hz = 20;
    settings.filter_order = 3;
    settings.torque_constant_unm_a = 125737;
    settings.current_limit_ma = 2000;
    settings.torque_limit_unm = 75000;
    settings.lqr_angle_gain_micro = -1355708;
    settings.lqr_pendulum_rate_gain_micro = -156108;
    settings.lqr_wheel_rate_gain_micro = -2126;
    if (tuned)
    {
        settings.motor_period_us = settings.pendulum_period_us = 5000;
        settings.filter_order = 1;
        settings.pendulum_filter_cutoff_hz = 30;
        settings.motor_rate_cutoff_hz = 20;
        settings.pendulum_rate_cutoff_hz = 15;
        settings.lqr_angle_gain_micro = -960298;
        settings.lqr_pendulum_rate_gain_micro = -113227;
        settings.lqr_wheel_rate_gain_micro = -1292;
    }
    LqrController controller;
    controller.apply_settings(settings);
    EncoderSamples samples;
    samples.read_mode = settings.read_mode;
    double angle_rad = initial_deg * M_PI / 180;
    double speed_rad_s = 0;
    double wheel_speed_rad_s = 0;
    double wheel_angle_rad = 0;
    bool started = false;
    LowPassFilter pendulum_filter, motor_filter;
    assert(pendulum_filter.configure(FilterType::IIR, settings.filter_order,
                                     settings.pendulum_filter_cutoff_hz, settings.pendulum_period_us));
    assert(motor_filter.configure(FilterType::IIR, settings.filter_order,
                                  settings.motor_filter_cutoff_hz, settings.motor_period_us));
    for (int step = 0; step < 24000; ++step)
    {
        const int64_t now_us = 1000000 + step * 500;
        if (step % (settings.pendulum_period_us / 500) == 0)
        {
            const double raw_rad = std::remainder(quantized_angle(angle_rad), full_turn_rad);
            const float filtered_rad = read_mode == ReadMode::ANALOG ?
              wrap_angle(pendulum_filter.process(raw_rad)) : wrap_angle(raw_rad);
            samples.pendulum = {filtered_rad, wrap_angle(raw_rad), now_us, true};
        }
        if (step % (settings.motor_period_us / 500) == 0)
        {
            // Filtrar a posição contínua, antes de aplicar o módulo de uma volta.
            const double raw_rad = std::round(wheel_angle_rad * 4096 / full_turn_rad) * full_turn_rad / 4096;
            const float filtered_rad = read_mode == ReadMode::ANALOG ?
              wrap_angle(motor_filter.process(raw_rad)) : wrap_angle(raw_rad);
            samples.motor = {filtered_rad, wrap_angle(raw_rad), now_us, true};
        }
        controller.update(samples, now_us);
        if (!started && controller.get_state().ready)
        {
            assert(controller.enable());
            started = true;
        }
        if (started)
            assert(controller.get_state().enabled);
        const double commanded_nm = controller.get_state().torque_nm;
        // Limites aproximados de corrente disponível, incluindo a força contraeletromotriz.
        constexpr double kt_nm_a = 0.125737;
        constexpr double resistance_ohm = 11.278;
        constexpr double voltage_v = 6.928;
        const double emf_v = kt_nm_a / 1.5 * wheel_speed_rad_s;
        const double lower_nm = (-voltage_v - emf_v) / resistance_ohm * kt_nm_a;
        const double upper_nm = (voltage_v - emf_v) / resistance_ohm * kt_nm_a;
        const double torque_nm = std::fmax(lower_nm, std::fmin(upper_nm, commanded_nm));
        constexpr double inverse_inertia = 1 / .00544381515817938;
        constexpr double wheel_inertia = .000695865505483849;
        constexpr double wheel_damping = .00034113622372497715;
        const double acceleration_rad_s2 = 63.05314326392447 * std::sin(angle_rad) +
          inverse_inertia * (wheel_damping * wheel_speed_rad_s - torque_nm);
        const double wheel_acceleration_rad_s2 = -acceleration_rad_s2 +
          (torque_nm - wheel_damping * wheel_speed_rad_s) / wheel_inertia;
        speed_rad_s += acceleration_rad_s2 * 0.0005;
        wheel_speed_rad_s += wheel_acceleration_rad_s2 * 0.0005;
        angle_rad += speed_rad_s * 0.0005;
        wheel_angle_rad += wheel_speed_rad_s * 0.0005;
        assert(std::abs(angle_rad) < 15 * M_PI / 180);
    }
    assert(std::abs(angle_rad) < 0.2 * M_PI / 180);
    assert(std::abs(speed_rad_s) < 0.05);
    assert(std::abs(wheel_speed_rad_s) < 2);
    controller.update(samples, samples.pendulum.time_us + 30001);
    assert(!controller.get_state().enabled);
    assert(controller.get_state().fault == ControlFault::STALE_SAMPLE);
    assert(controller.get_state().torque_nm == 0);
}

int main()
{
    for (double initial_deg : {-5.0, -2.0, 2.0, 5.0})
        recover(initial_deg, ReadMode::ANALOG, true);
    for (double initial_deg : {-8.0, -5.0, -2.0, 2.0, 5.0, 8.0})
        for (ReadMode mode : {ReadMode::ANALOG, ReadMode::I2C})
            recover(initial_deg, mode);
    BenchSettings settings;
    settings.torque_constant_unm_a = 125737;
    settings.lqr_angle_gain_micro = -1315209;
    LqrController controller;
    controller.apply_settings(settings);
    EncoderSamples samples;
    samples.pendulum = {quantized_angle(0.4), quantized_angle(0.4), 1000000, true};
    samples.motor = {0, 0, 1000000, true};
    controller.update(samples, 1000000);
    samples.pendulum.time_us = samples.motor.time_us = 1005000;
    controller.update(samples, 1005000);
    assert(controller.get_state().ready);
    assert(!controller.enable());
    assert(controller.get_state().fault == ControlFault::PENDULUM_LIMIT);
    assert(!controller.get_state().enabled && controller.get_state().torque_nm == 0);
}
