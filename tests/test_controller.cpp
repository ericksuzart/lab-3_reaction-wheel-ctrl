#include <cassert>
#include <cmath>
#include <limits>

#include "control/LqrController.h"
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

static void warm(LqrController & controller, const BenchSettings & settings)
{
    controller.apply_settings(settings);
    controller.update(samples_at(100000, -0.01, 6.27), 100000);
    assert(!controller.get_state().ready && !controller.enable());
    controller.update(samples_at(105000, 0.0, 0.01), 105000);
    assert(controller.get_state().ready);
}

static void warm_fast(LqrController & controller, const BenchSettings & settings)
{
    controller.apply_settings(settings);
    controller.update(samples_at(100000, 0.0, 0.0), 100000);
    controller.update(samples_at(101000, 0.0, 0.0), 101000);
    assert(controller.get_state().ready);
}

// Ângulo de 12 bits como o AS5600 entrega: degrau de 2π/4096.
static float quantized_angle(double angle_rad)
{
    const double step = full_turn_rad / 4096.0;
    return static_cast<float>(std::round(angle_rad / step) * step);
}

int main()
{
    BenchSettings settings = configured();
    LqrController controller;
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
    // Uma leitura perdida é transitória, como no MotorController: o LQR mantém
    // o último torque e só encerra na terceira amostra inválida consecutiva.
    warm(controller, settings);
    assert(controller.enable());
    samples = samples_at(110000, 0, 0);
    samples.motor.valid = false;
    controller.update(samples, 110000);
    assert(controller.get_state().enabled);
    assert(controller.get_state().fault == ControlFault::NONE);
    controller.update(samples, 110100);  // Mesmo carimbo não consome a tolerância.
    controller.update(samples, 110200);
    assert(controller.get_state().enabled);
    samples = samples_at(111000, 0, 0);
    samples.motor.valid = false;
    controller.update(samples, 111000);
    assert(controller.get_state().enabled);
    samples = samples_at(112000, 0, 0);
    samples.motor.valid = false;
    controller.update(samples, 112000);
    assert(!controller.get_state().enabled);
    assert(controller.get_state().fault == ControlFault::INVALID_SAMPLE);

    // Uma leitura perdida isolada não impede a retomada da estimação.
    warm(controller, settings);
    assert(controller.enable());
    samples = samples_at(110000, 0, 0);
    samples.pendulum.valid = false;
    controller.update(samples, 110000);
    assert(controller.get_state().enabled && !controller.get_state().ready);
    controller.update(samples_at(111000, 0, 0), 111000);
    assert(controller.get_state().enabled);
    controller.update(samples_at(112000, 0, 0), 112000);
    assert(controller.get_state().enabled && controller.get_state().ready);
    assert(controller.get_state().fault == ControlFault::NONE);

    // Amostra inválida e velha encerra como amostra antiga, sem tolerância.
    warm(controller, settings);
    assert(controller.enable());
    samples = samples_at(110000, 0, 0);
    samples.motor.valid = false;
    samples.motor.time_us = 50000;
    controller.update(samples, 110000);
    assert(!controller.get_state().enabled);
    assert(controller.get_state().fault == ControlFault::STALE_SAMPLE);

    // Troca de modo com o controle ligado continua sendo falha imediata.
    warm(controller, settings);
    assert(controller.enable());
    samples = samples_at(110000, 0, 0);
    samples.read_mode = ReadMode::I2C;
    controller.update(samples, 110000);
    assert(!controller.get_state().enabled);
    assert(controller.get_state().fault == ControlFault::INVALID_SAMPLE);

    warm(controller, settings);
    assert(controller.enable());
    samples = samples_at(104999, 0, 0);
    controller.update(samples, 110000);
    assert(controller.get_state().fault == ControlFault::SAMPLE_TIMING);
    warm(controller, settings);
    assert(controller.enable());
    controller.update(samples_at(115000, 0, 0), 115000);
    assert(controller.get_state().fault == ControlFault::NONE);
    warm(controller, settings);
    assert(controller.enable());
    controller.update(samples_at(115001, 0, 0), 115001);
    assert(controller.get_state().fault == ControlFault::SAMPLE_TIMING);
    warm(controller, settings);
    assert(controller.enable());
    samples = samples_at(110000, 0, 0);
    samples.pendulum.angle_rad = std::numeric_limits<float>::quiet_NaN();
    controller.update(samples, 110000);
    assert(controller.get_state().enabled);  // Transitória, como uma leitura perdida.
    samples = samples_at(111000, 0, 0);
    samples.pendulum.angle_rad = std::numeric_limits<float>::quiet_NaN();
    controller.update(samples, 111000);
    samples = samples_at(112000, 0, 0);
    samples.pendulum.angle_rad = std::numeric_limits<float>::quiet_NaN();
    controller.update(samples, 112000);
    assert(controller.get_state().fault == ControlFault::INVALID_SAMPLE);

    // Lacunas e amostras inválidas com o controle desligado (settle de
    // ADC/CONF, gravação na NVS, troca de ajustes) só reiniciam a estimação;
    // não podem latchear falha nem impedir o próximo ENABLE.
    warm(controller, settings);
    assert(!controller.get_state().enabled);
    controller.update(samples_at(115001, 0, 0), 115001);  // 10,001 ms > 2 * 5 ms
    assert(controller.get_state().fault == ControlFault::NONE);
    assert(!controller.get_state().ready);
    controller.update(samples_at(120000, 0, 0), 120000);
    controller.update(samples_at(125000, 0, 0), 125000);
    assert(controller.get_state().ready);
    assert(controller.enable());
    controller.disable();
    samples = samples_at(130000, 0, 0);
    samples.pendulum.valid = false;
    controller.update(samples, 130000);
    assert(controller.get_state().fault == ControlFault::NONE);  // desligado
    assert(!controller.get_state().ready);
    controller.update(samples_at(135000, 0, 0), 135000);
    controller.update(samples_at(140000, 0, 0), 140000);
    assert(controller.get_state().ready);
    assert(controller.enable());

    settings.wheel_limit_mrad_s = 1000;
    warm(controller, configured());
    controller.apply_settings(settings);
    controller.update(samples_at(100000, 0, 0), 100000);
    controller.update(samples_at(105000, 0, 0), 105000);
    assert(controller.enable());
    // A regressão suaviza a derivada; um degrau maior produz o mesmo limite.
    controller.update(samples_at(110000, 0, 0.05), 110000);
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

    // Estimador de velocidade por regressão: rampa de 1 rad/s a 1 ms com
    // quantização de 12 bits deve convergir para perto de 1 rad/s.
    BenchSettings fast = configured();
    fast.pendulum_period_us = fast.motor_period_us = 1000;
    fast.pendulum_rate_cutoff_hz = fast.motor_rate_cutoff_hz = 50.0F;
    warm_fast(controller, fast);
    double position = 0.0;
    int64_t time_us = 101000;
    for (int i = 0; i < 80; ++i)
    {
        time_us += 1000;
        controller.update(samples_at(time_us, quantized_angle(position), 0.0), time_us);
        position += 0.001;  // 1 rad/s
    }
    assert(std::abs(controller.get_state().pendulum_speed_rad_s - 1.0F) < 0.2F);

    // Um único degrau de quantização saindo do repouso não pode virar um pico
    // de velocidade: a regressão distribui o degrau na janela de ~6-8 ms.
    warm_fast(controller, fast);
    time_us = 101000;
    for (int i = 0; i < 20; ++i)
    {
        time_us += 1000;
        controller.update(samples_at(time_us, 0.0, 0.0), time_us);
    }
    time_us += 1000;
    controller.update(samples_at(time_us, full_turn_rad / 4096.0F, 0.0), time_us);
    time_us += 1000;
    controller.update(samples_at(time_us, full_turn_rad / 4096.0F, 0.0), time_us);
    assert(std::abs(controller.get_state().pendulum_speed_rad_s) < 0.1F);
}
