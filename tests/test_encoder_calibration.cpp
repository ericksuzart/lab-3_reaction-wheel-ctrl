#include <cassert>
#include <cmath>
#include <cstdio>

#include "encoders/encoder_calibration.h"

namespace
{
constexpr double turn = 2.0 * M_PI;

BenchSettings default_settings()
{
    BenchSettings settings;
    settings.motor_period_us = 5000;
    settings.pendulum_period_us = 5000;
    settings.telemetry_period_ms = 5;
    return settings;
}

/**
 * @brief Monta uma amostra coerente entre a leitura analógica e a referência I2C.
 * @param settings Conjunto usado para zero e sentido.
 * @param motor Verdadeiro para o encoder do motor.
 * @param sensor_rad Ângulo bruto do sensor em radianos.
 * @param time_us Instante da conversão analógica.
 * @param speed_rad_s Velocidade física usada para atrasar a referência.
 * @param voltage_mv Tensão analógica medida.
 * @param raw_offset_rad Desvio adicional aplicado só ao caminho analógico.
 * @return Amostra pronta para a coleta.
 */
AngleSample make_sample(const BenchSettings & settings,
                        bool motor,
                        double sensor_rad,
                        int64_t time_us,
                        double speed_rad_s,
                        double voltage_mv,
                        double raw_offset_rad = 0.0,
                        int magnet_status = 0x20)
{
    const double zero_mdeg = motor ? settings.motor_zero_mdeg : settings.pendulum_zero_mdeg;
    const bool reverse = (motor ? settings.motor_reverse : settings.pendulum_reverse) != 0;
    const double direction = reverse ? -1.0 : 1.0;
    const double zero_rad = zero_mdeg * turn / 360000.0;
    const double later_rad = sensor_rad + speed_rad_s * 0.001;
    AngleSample sample;
    sample.time_us = time_us;
    sample.i2c_time_us = time_us + 1000;
    sample.i2c_angle_rad =
      static_cast<float>(std::fmod(direction * (later_rad - zero_rad) + 2.0 * turn, turn));
    sample.i2c_valid = true;
    sample.i2c_error = ESP_OK;
    sample.raw_angle_rad = static_cast<float>(
      std::fmod(direction * (sensor_rad + raw_offset_rad - zero_rad) + 2.0 * turn, turn));
    sample.angle_rad = sample.raw_angle_rad;
    sample.valid = true;
    sample.error = ESP_OK;
    sample.voltage_mv = static_cast<int>(std::lround(voltage_mv));
    sample.magnet_status = magnet_status;
    return sample;
}

double curve_voltage(double fraction, double minimum_mv, double maximum_mv)
{
    return minimum_mv + (maximum_mv - minimum_mv) * fraction + 40.0 * std::sin(M_PI * fraction);
}

/**
 * @brief Percorre uma volta completa a partir de um ângulo inicial.
 * @param calibration Coleta a alimentar.
 * @param settings Conjunto ativo.
 * @param motor Verdadeiro para o encoder do motor.
 * @param start_deg Ângulo bruto inicial em graus.
 * @param sweep_deg Curso total em graus.
 * @param minimum_mv Extremo inferior da curva simulada.
 * @param maximum_mv Extremo superior da curva simulada.
 * @param speed_rad_s Velocidade física da simulação.
 */
void feed_curve(EncoderCalibration & calibration,
                const BenchSettings & settings,
                bool motor,
                double start_deg,
                double sweep_deg,
                double minimum_mv,
                double maximum_mv,
                double speed_rad_s = 0.6)
{
    const uint32_t period_us = motor ? settings.motor_period_us : settings.pendulum_period_us;
    const double start_rad = start_deg * M_PI / 180.0;
    const double sweep_rad = sweep_deg * M_PI / 180.0;
    const int steps = static_cast<int>(std::ceil(sweep_rad / speed_rad_s * 1e6 / period_us));
    for (int index = 0; index <= steps; ++index)
    {
        const double sensor_rad =
          std::fmod(start_rad + speed_rad_s * index * period_us / 1e6, turn);
        const double fraction = sensor_rad / turn;
        calibration.add_curve(make_sample(settings,
                                          motor,
                                          start_rad + speed_rad_s * index * period_us / 1e6,
                                          1000000 + static_cast<int64_t>(index) * period_us,
                                          speed_rad_s,
                                          curve_voltage(fraction, minimum_mv, maximum_mv)));
    }
}

EncoderSamples as_samples(const AngleSample & sample, bool motor)
{
    EncoderSamples samples;
    if (motor)
        samples.motor = sample;
    else
        samples.pendulum = sample;
    samples.read_mode = ReadMode::ANALOG;
    return samples;
}

/**
 * @brief Executa uma coleta completa da curva do motor pela calibração.
 * @return Calibração já no estado READY.
 */
void feed_calibration_curve(EncoderCalibration & calibration,
                            const BenchSettings & settings,
                            EncoderCalibrationRequest request)
{
    assert(calibration.start(request, settings, 0));
    const uint32_t period_us = request.encoder == CalibrationEncoder::MOTOR
                                 ? settings.motor_period_us
                                 : settings.pendulum_period_us;
    const int steps = 2600;
    bool ready = false;
    for (int index = 0; index <= steps; ++index)
    {
        const double sensor_rad = (20.0 * M_PI / 180.0) + 0.5 * index * period_us / 1e6;
        const double fraction = std::fmod(sensor_rad, turn) / turn;
        const AngleSample sample = make_sample(settings,
                                               request.encoder == CalibrationEncoder::MOTOR,
                                               sensor_rad,
                                               1000000 + static_cast<int64_t>(index) * period_us,
                                               0.5,
                                               curve_voltage(fraction, -35, 3350));
        const auto event =
          calibration.update(as_samples(sample, request.encoder == CalibrationEncoder::MOTOR),
                             1000000 + static_cast<int64_t>(index) * period_us);
        if (event == EncoderCalibration::Event::READY)
        {
            ready = true;
            break;
        }
        assert(event != EncoderCalibration::Event::FAILED);
    }
    assert(ready);
}

void test_curve_full_turn()
{
    for (bool motor : {false, true})
    {
        for (int reverse = 0; reverse <= 1; ++reverse)
        {
            BenchSettings settings = default_settings();
            if (motor)
                settings.motor_zero_mdeg = 123000;
            else
                settings.pendulum_zero_mdeg = 123000;
            if (motor)
                settings.motor_reverse = static_cast<uint32_t>(reverse);
            else
                settings.pendulum_reverse = static_cast<uint32_t>(reverse);
            settings.motor_adc_correction_mv = {};
            settings.pendulum_adc_correction_mv = {};

            EncoderCalibration calibration;
            calibration.begin_curve(settings, motor, false);
            feed_curve(
              calibration, settings, motor, 20.0, 350.0, motor ? -35 : 330, motor ? 3350 : 2970);
            assert(calibration.ready_curve());
            BenchSettings proposed = settings;
            const esp_err_t error = calibration.calculate_curve(proposed);
            assert(error == ESP_OK);
            const int minimum_mv = motor ? proposed.motor_min_mv : proposed.pendulum_min_mv;
            const int maximum_mv = motor ? proposed.motor_max_mv : proposed.pendulum_max_mv;
            assert(std::abs(minimum_mv - (motor ? -35 : 330)) <= 4);
            assert(std::abs(maximum_mv - (motor ? 3350 : 2970)) <= 4);
            const auto & corrections =
              motor ? proposed.motor_adc_correction_mv : proposed.pendulum_adc_correction_mv;
            int peak = 0;
            for (int correction : corrections) peak = std::max(peak, std::abs(correction));
            assert(peak > 20);
            assert(proposed.motor_period_us == settings.motor_period_us);
            assert(proposed.pendulum_zero_mdeg == settings.pendulum_zero_mdeg);
        }
    }
}

void test_curve_coverage()
{
    BenchSettings settings = default_settings();
    EncoderCalibration motor;
    motor.begin_curve(settings, true, false);
    feed_curve(motor, settings, true, 20.0, 190.0, -35, 3350);
    assert(!motor.ready_curve());
    BenchSettings proposed = settings;
    assert(motor.calculate_curve(proposed) == ESP_ERR_INVALID_STATE);

    // A haste fica pronta com 0,44 de cobertura (158,4°) e o mesmo percurso,
    // não com 180°: o anteparo limita o curso real.
    for (const auto & [sweep_deg, ready] :
         {std::pair{120.0, false}, std::pair{170.0, true}, std::pair{180.0, true}})
    {
        EncoderCalibration pendulum;
        pendulum.begin_curve(settings, false, false);
        feed_curve(pendulum, settings, false, 20.0, sweep_deg, 330, 2970);
        assert(pendulum.ready_curve() == ready);
    }
}

void test_curve_invalid_samples()
{
    BenchSettings settings = default_settings();
    EncoderCalibration calibration;
    calibration.begin_curve(settings, true, false);
    const AngleSample first = make_sample(settings, true, 0.4, 1000000, 0.5, 1200);
    assert(!calibration.add_curve(first));
    const uint32_t count = calibration.samples_curve();
    assert(!calibration.add_curve(first));
    assert(calibration.samples_curve() == count);

    AngleSample invalid = first;
    invalid.i2c_valid = false;
    invalid.i2c_error = ESP_ERR_TIMEOUT;
    invalid.i2c_time_us = 1001000;
    invalid.time_us = 1000000;
    assert(!calibration.add_curve(invalid));
    assert(calibration.samples_curve() == count);
    invalid = first;
    invalid.voltage_mv = -1;
    invalid.i2c_time_us = 1002000;
    invalid.time_us = 1001000;
    assert(!calibration.add_curve(invalid));

    for (int index = 0; index < 20; ++index)
    {
        invalid = first;
        invalid.time_us = 1000000 + index * 1000;
        invalid.i2c_time_us = invalid.time_us + 1000;
        invalid.i2c_angle_rad = static_cast<float>(0.4 + 3.0 * index * 0.001);
        assert(!calibration.add_curve(invalid));
    }
    assert(calibration.samples_curve() == count);
}

void test_curve_residual_and_constant_output()
{
    BenchSettings settings = default_settings();
    for (int scenario = 0; scenario < 2; ++scenario)
    {
        EncoderCalibration calibration;
        calibration.begin_curve(settings, true, false);
        const uint32_t period_us = settings.motor_period_us;
        for (int index = 0; index <= 2200; ++index)
        {
            const double sensor_rad = (20.0 * M_PI / 180.0) + 0.6 * index * period_us / 1e6;
            const double fraction = std::fmod(sensor_rad, turn) / turn;
            double voltage = 1500.0;
            if (scenario == 1)
                voltage = curve_voltage(fraction, -35, 3350) + 600.0 * std::sin(index * 1.7);
            calibration.add_curve(
              make_sample(settings, true, sensor_rad, 1000000 + index * period_us, 0.6, voltage));
        }
        assert(calibration.ready_curve());
        BenchSettings proposed = settings;
        assert(calibration.calculate_curve(proposed) != ESP_OK);
    }
}

void test_center_refinement()
{
    BenchSettings settings = default_settings();
    settings.pendulum_zero_mdeg = 90000;
    settings.pendulum_min_mv = 330;
    settings.pendulum_max_mv = 2970;
    EncoderCalibration calibration;
    calibration.begin_curve(settings, false, true);

    const uint32_t period_us = settings.pendulum_period_us;
    const int64_t start_us = 1000000;
    int64_t time_us = start_us;
    for (int sweep = 0; sweep < 4; ++sweep)
    {
        const bool forward = sweep % 2 == 0;
        for (int step = 0; step <= 220; ++step)
        {
            const double offset_deg =
              forward ? -16.0 + step * 32.0 / 220.0 : 16.0 - step * 32.0 / 220.0;
            const double sensor_rad = 90.0 * M_PI / 180.0 + offset_deg * M_PI / 180.0;
            const double fraction = sensor_rad / turn;
            const double local = 10.0 * std::sin(M_PI * (offset_deg + 16.0) / 32.0);
            calibration.add_curve(make_sample(settings,
                                              false,
                                              sensor_rad,
                                              time_us,
                                              forward ? 0.35 : -0.35,
                                              330.0 + 2640.0 * fraction + local));
            time_us += period_us;
        }
    }
    assert(calibration.ready_curve());
    BenchSettings proposed = settings;
    assert(calibration.calculate_curve(proposed) == ESP_OK);
    assert(proposed.pendulum_min_mv == settings.pendulum_min_mv);
    assert(proposed.pendulum_max_mv == settings.pendulum_max_mv);
    assert(proposed.pendulum_zero_mdeg == settings.pendulum_zero_mdeg);
    int changed = 0;
    for (unsigned index = 0; index < proposed.pendulum_adc_correction_mv.size(); ++index)
        changed +=
          proposed.pendulum_adc_correction_mv[index] != settings.pendulum_adc_correction_mv[index];
    assert(changed >= 2);
}

void test_center_coverage()
{
    BenchSettings settings = default_settings();
    settings.pendulum_zero_mdeg = 90000;
    EncoderCalibration calibration;
    calibration.begin_curve(settings, false, true);
    const int64_t start_us = 1000000;
    for (int index = 0; index <= 200; ++index)
    {
        const double offset_deg = 2.0 + index * 4.0 / 200.0;
        const double sensor_rad = 90.0 * M_PI / 180.0 + offset_deg * M_PI / 180.0;
        calibration.add_curve(make_sample(settings,
                                          false,
                                          sensor_rad,
                                          start_us + index * 5000,
                                          0.2,
                                          curve_voltage(sensor_rad / turn, 330, 2970)));
    }
    assert(!calibration.ready_curve());
}

void test_calibration_lifecycle()
{
    BenchSettings settings = default_settings();
    settings.motor_rate_cutoff_hz = 17;
    EncoderCalibration calibration;
    EncoderCalibrationRequest request;
    request.encoder = CalibrationEncoder::MOTOR;
    request.mode = CalibrationMode::CURVE;
    request.action = CalibrationAction::START;
    assert(calibration.start(request, settings, 0));
    assert(calibration.is_collecting());
    feed_calibration_curve(calibration, settings, request);
    assert(calibration.get_status().state == CalibrationState::READY);
    assert(calibration.get_status().progress == 100);
    assert(calibration.get_status().coverage_deg >= 280);
    assert(calibration.proposed_settings().motor_rate_cutoff_hz == 17);
    assert(calibration.confirm_applied(ESP_OK) == EncoderCalibration::Event::APPLIED);
    assert(calibration.get_status().state == CalibrationState::APPLIED);
    assert(!calibration.is_active());

    EncoderCalibration canceled;
    assert(canceled.start(request, settings, 0));
    assert(canceled.cancel() == EncoderCalibration::Event::CANCELED);
    assert(canceled.get_status().state == CalibrationState::IDLE);
    assert(!canceled.is_active());

    // Sem amostras, a coleta da volta completa expira no prazo do motor.
    EncoderCalibration timeout;
    assert(timeout.start(request, settings, 0));
    assert(timeout.update(as_samples(make_sample(settings, false, 0.4, 31000000, 0.0, 1500), false),
                          31000001) == EncoderCalibration::Event::FAILED);
    assert(timeout.get_status().state == CalibrationState::ERROR);
    assert(timeout.get_status().error == ESP_ERR_TIMEOUT);

    EncoderCalibrationRequest invalid = request;
    invalid.mode = CalibrationMode::CENTER;
    EncoderCalibration rejected;
    assert(!rejected.start(invalid, settings, 0));
    assert(rejected.get_status().state == CalibrationState::ERROR);
    BenchSettings i2c = settings;
    i2c.read_mode = ReadMode::I2C;
    assert(!rejected.start(request, i2c, 0));
}

void test_manual_finish_uses_the_reachable_stroke()
{
    // O anteparo limita a haste a ~172°; a coleta precisa ficar pronta sem 180°.
    BenchSettings settings = default_settings();
    settings.pendulum_zero_mdeg = 269173;
    EncoderCalibrationRequest request;
    request.encoder = CalibrationEncoder::PENDULUM;
    request.mode = CalibrationMode::CURVE;
    request.action = CalibrationAction::START;
    EncoderCalibration calibration;
    assert(calibration.start(request, settings, 0));
    feed_curve(calibration, settings, false, 170.0, 179.0, 358.0, 2993.0);
    assert(calibration.ready_curve());
    calibration.request_finish();
    const double sensor_rad = 355.0 * M_PI / 180.0;
    const AngleSample extra =
      make_sample(settings, false, sensor_rad, 3000000, 0.0, 2985.0);
    assert(calibration.update(as_samples(extra, false), 3000001) ==
           EncoderCalibration::Event::READY);
    assert(calibration.get_status().state == CalibrationState::READY);
}

void test_fast_sweep_is_accepted_with_the_fresh_reference()
{
    // Com a referência I2C fresca (idade ~0,5 ms), a coleta aceita varredura
    // manual acima de 1 rad/s dentro do limite de 2,5 rad/s.
    BenchSettings settings = default_settings();
    settings.pendulum_zero_mdeg = 269173;
    EncoderCalibrationRequest request;
    request.encoder = CalibrationEncoder::PENDULUM;
    request.mode = CalibrationMode::CURVE;
    request.action = CalibrationAction::START;
    EncoderCalibration calibration;
    assert(calibration.start(request, settings, 0));
    feed_curve(calibration, settings, false, 170.0, 179.0, 358.0, 2993.0, 2.0);
    assert(calibration.ready_curve());
    BenchSettings proposed = settings;
    assert(calibration.calculate_curve(proposed) == ESP_OK);

    // Acima do limite (2,5 rad/s) a amostra fica fora da curva para proteger
    // o ajuste de movimento rápido demais.
    EncoderCalibration too_fast;
    assert(too_fast.start(request, settings, 0));
    feed_curve(too_fast, settings, false, 170.0, 179.0, 358.0, 2993.0, 3.0);
    assert(!too_fast.ready_curve());
}

void test_manual_finish_recusa_cobertura_insuficiente()
{
    BenchSettings settings = default_settings();
    EncoderCalibrationRequest request;
    request.encoder = CalibrationEncoder::PENDULUM;
    request.mode = CalibrationMode::CURVE;
    request.action = CalibrationAction::START;
    EncoderCalibration calibration;
    assert(calibration.start(request, settings, 0));
    feed_curve(calibration, settings, false, 185.0, 40.0, 358.0, 2993.0);
    assert(!calibration.ready_curve());
    calibration.request_finish();
    const AngleSample extra =
      make_sample(settings, false, 230.0 * M_PI / 180.0, 3000000, 0.0, 1500.0);
    assert(calibration.update(as_samples(extra, false), 3000001) ==
           EncoderCalibration::Event::FAILED);
    assert(calibration.get_status().state == CalibrationState::ERROR);
    assert(calibration.get_status().error == ESP_ERR_INVALID_RESPONSE);
}

}  // namespace

int main()
{
    test_curve_full_turn();
    test_curve_coverage();
    test_curve_invalid_samples();
    test_curve_residual_and_constant_output();
    test_center_refinement();
    test_center_coverage();
    test_calibration_lifecycle();
    test_manual_finish_uses_the_reachable_stroke();
    test_manual_finish_recusa_cobertura_insuficiente();
    test_fast_sweep_is_accepted_with_the_fresh_reference();
    std::puts("encoder calibration ok");
    return 0;
}
