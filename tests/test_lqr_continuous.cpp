#include <cassert>

#include "control/LqrController.h"

int main()
{
    BenchSettings settings;
    settings.motor_period_us = settings.pendulum_period_us = 5000;
    settings.torque_constant_unm_a = 125737;
    settings.lqr_angle_gain_micro = -960298;
    settings.lqr_pendulum_rate_gain_micro = -113227;
    settings.lqr_wheel_rate_gain_micro = -1292;
    LqrController controller;
    controller.apply_settings(settings);
    EncoderSamples samples;
    auto update = [&](int64_t time_us) {
        samples.motor.time_us = samples.pendulum.time_us = time_us;
        controller.update(samples, time_us);
    };
    samples.motor = samples.pendulum = {0, 0, 1000000, true};
    update(1000000);
    update(1005000);
    assert(controller.enable());
    // Cinco minutos de relógio da placa, sem prazo máximo de execução do LQR.
    for (int64_t time_us = 1010000; time_us < 301000000; time_us += 5000)
    {
        update(time_us);
        assert(controller.get_state().enabled);
        assert(controller.get_state().fault == ControlFault::NONE);
    }
    controller.trip(ControlFault::WHEEL_LIMIT);
    samples.motor.valid = false;
    update(301000000);
    assert(!controller.get_state().enabled);
    assert(controller.get_state().fault == ControlFault::WHEEL_LIMIT);
    controller.trip(ControlFault::INVALID_SAMPLE);
    assert(controller.get_state().fault == ControlFault::WHEEL_LIMIT);
    samples.motor.valid = true;
    update(301005000);
    update(301010000);
    assert(controller.enable());
    assert(controller.get_state().fault == ControlFault::NONE);
    samples.motor.valid = false;
    update(301015000);
    assert(controller.get_state().enabled);  // Leitura perdida transitória.
    update(301020000);
    assert(controller.get_state().enabled);
    update(301025000);
    assert(!controller.get_state().enabled);
    assert(controller.get_state().fault == ControlFault::INVALID_SAMPLE);
}
