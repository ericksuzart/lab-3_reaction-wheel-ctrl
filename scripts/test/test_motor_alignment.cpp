// Reutilizar o HAL e a planta dos ensaios existentes, sem duplicar os simuladores.
#define main legacy_motor_main
// O main renomeado deixa de ter o retorno zero implícito de C++; não é executado aqui.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type"
#include "../../tests/test_motor_driver.cpp"
#pragma GCC diagnostic pop
#undef main

int main()
{
    BenchSettings settings;
    settings.torque_constant_unm_a = 100000;
    settings.current_limit_ma = 1000;
    settings.alignment_voltage_mv = 2000;
    settings.motor_voltage_limit_mv = 4000;
    settings.motor_pole_pairs = 7;
    MotorAlignment saved;
    {
        MotorDriver driver;
        assert(driver.init(settings) == ESP_OK);
        offsets(driver);
        tracking = true;
        assert(driver.calibrate(sample(), clock_us));
        for (int index = 0; index < 10010 && driver.is_calibrating(); ++index)
        {
            clock_us += 500;
            assert(driver.update(sample(), clock_us) == ESP_OK);
        }
        tracking = false;
        assert(driver.is_calibrated() && enable_level == 0);
        // Representa o blob enviado pelo SAVE e carregado na inicialização.
        const auto alignment = driver.get_alignment();
        std::memcpy(&saved, &alignment, sizeof(saved));
        assert(saved.pole_pairs == 7 && saved.version == 1);
    }
    {
        MotorDriver rebooted;
        assert(rebooted.init(settings) == ESP_OK);
        assert(!rebooted.is_calibrated());
        assert(rebooted.restore_alignment(saved));
        assert(rebooted.is_calibrated() && enable_level == 0);
        assert(!rebooted.arm());  // Os offsets não são persistidos.
        offsets(rebooted);
        assert(rebooted.get_identification().stage == 5);
        assert(rebooted.get_identification().pole_pairs == 7);
        assert(rebooted.arm());
        clock_us += 500;
        assert(rebooted.update(sample(), clock_us) == ESP_OK);
        assert(!rebooted.restore_alignment(saved));  // Não alterar com a ponte ligada.
        rebooted.disable();

        auto changed = settings;
        changed.lqr_angle_gain_micro = -1000000;
        changed.pendulum_zero_mdeg = 179812;
        changed.motor_filter_cutoff_hz = 30;
        rebooted.apply_settings(changed);
        assert(rebooted.is_calibrated() && enable_level == 0);
        assert(!rebooted.arm());
        offsets(rebooted);
        assert(rebooted.arm());
        rebooted.disable();

        // Uma falha operacional continua travada até a parada explícita,
        // mas não perde uma referência elétrica válida.
        adc_error = ESP_FAIL;
        clock_us += 500;
        assert(rebooted.update(sample(), clock_us) == ESP_FAIL);
        assert(!rebooted.is_calibrated() && enable_level == 0);
        adc_error = ESP_OK;
        rebooted.apply_settings(changed);
        assert(rebooted.is_calibrated());
        offsets(rebooted);
        assert(rebooted.arm());
        rebooted.disable();

        changed.motor_zero_mdeg = 1000;
        rebooted.apply_settings(changed);
        assert(!rebooted.is_calibrated() && !rebooted.restore_alignment(saved));
        rebooted.apply_settings(settings);
        assert(rebooted.restore_alignment(saved));
        offsets(rebooted);
        assert(rebooted.test_drive(sample(), clock_us));
        assert(rebooted.get_alignment().pole_pairs == 0);
        rebooted.disable();
    }
    for (int defect = 0; defect < 7; ++defect)
    {
        MotorDriver driver;
        assert(driver.init(settings) == ESP_OK);
        auto invalid = saved;
        if (defect == 0) invalid.version = 0;
        if (defect == 1) invalid.pole_pairs = 8;
        if (defect == 2) invalid.electrical_zero_rad = NAN;
        if (defect == 3) invalid.sensor_direction = 0;
        if (defect == 4) invalid.hardware_signature ^= 1;
        if (defect == 5) invalid.encoder_signature ^= 1;
        if (defect == 6) invalid.electrical_zero_rad = -1;
        assert(!driver.restore_alignment(invalid));
        assert(!driver.is_calibrated() && enable_level == 0);
    }
    for (int change = 0; change < 5; ++change)
    {
        MotorDriver driver;
        auto changed = settings;
        if (change == 0) changed.read_mode = ReadMode::I2C;
        if (change == 1) changed.motor_reverse = 1;
        if (change == 2) changed.motor_min_mv += 1;
        if (change == 3) changed.adc_vref_mv += 1;
        if (change == 4) changed.motor_adc_correction_mv[0] += 1;
        assert(driver.init(changed) == ESP_OK);
        assert(!driver.restore_alignment(saved));
        assert(!driver.is_calibrated() && enable_level == 0);
    }
}
