// Reutilizar o HAL e a planta dos ensaios existentes, sem duplicar os simuladores.
#define main legacy_motor_main
// O main renomeado deixa de ter o retorno zero implícito de C++; não é executado aqui.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type"
#include "test_motor_driver.cpp"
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
        MotorController motor;
        assert(motor.init(settings) == ESP_OK);
        offsets(motor);
        tracking = true;
        assert(motor.calibrate(sample(), clock_us));
        for (int index = 0; index < 10010 && motor.is_calibrating(); ++index)
        {
            clock_us += 500;
            assert(motor.update(sample(), clock_us) == ESP_OK);
        }
        tracking = false;
        assert(motor.is_calibrated() && enable_level == 0);
        // Representa o blob enviado pelo SAVE e carregado na inicialização.
        const auto alignment = motor.get_alignment();
        std::memcpy(&saved, &alignment, sizeof(saved));
        assert(saved.pole_pairs == 7 && saved.valid == 1);
    }
    {
        MotorController rebooted;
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
        MotorController motor;
        assert(motor.init(settings) == ESP_OK);
        auto invalid = saved;
        if (defect == 0)
            invalid.valid = 0;
        if (defect == 1)
            invalid.pole_pairs = 8;
        if (defect == 2)
            invalid.electrical_zero_rad = NAN;
        if (defect == 3)
            invalid.sensor_direction = 0;
        if (defect == 4)
            invalid.hardware_signature ^= 1;
        if (defect == 5)
            invalid.encoder_signature ^= 1;
        if (defect == 6)
            invalid.electrical_zero_rad = -1;
        assert(!motor.restore_alignment(invalid));
        assert(!motor.is_calibrated() && enable_level == 0);
    }
    for (int change = 0; change < 5; ++change)
    {
        MotorController motor;
        auto changed = settings;
        if (change == 0)
            changed.read_mode = ReadMode::I2C;
        if (change == 1)
            changed.motor_reverse = 1;
        if (change == 2)
            changed.motor_min_mv += 1;
        if (change == 3)
            changed.adc_vref_mv += 1;
        if (change == 4)
            changed.motor_adc_correction_mv[0] += 1;
        assert(motor.init(changed) == ESP_OK);
        if (change == 0)
        {
            // Trocar apenas a fonte de aquisição não muda o zero elétrico.
            assert(motor.restore_alignment(saved));
            assert(motor.is_calibrated() && enable_level == 0);
            continue;
        }
        assert(!motor.restore_alignment(saved));
        assert(!motor.is_calibrated() && enable_level == 0);
    }
    {
        // Um registro com a assinatura legada (dependente do modo) é aceito na
        // restauração e mantém a ponte desligada.
        MotorController legacy;
        assert(legacy.init(settings) == ESP_OK);
        auto old = saved;
        old.encoder_signature =
          MotorCalibration::legacy_encoder_signature(settings, ReadMode::ANALOG);
        assert(legacy.restore_alignment(old));
        assert(legacy.is_calibrated() && enable_level == 0);
    }
}
