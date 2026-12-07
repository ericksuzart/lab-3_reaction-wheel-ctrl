#define main legacy_motor_main
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type"
#include "test_motor_driver.cpp"
#pragma GCC diagnostic pop
#undef main

int main()
{
    for (const auto mode : {ReadMode::ANALOG, ReadMode::I2C})
    {
        AS5600_driver encoder;
        BenchSettings settings;
        settings.read_mode = mode;
        settings.motor_min_mv = 400;
        settings.motor_max_mv = 2800;
        settings.oversampling = 1;
        encoder_device = {};
        encoder_device.config = 0xe3;  // PWM, LPM3 e bits não controlados.
        encoder_config_high = 0x3f;   // Watchdog ligado, SF/FTH não triviais.
        encoder_adc_failed = false;
        assert(encoder.init({13, 0, 23, 5}, &rotor_angle, motor_encoder_settings(settings)) ==
               ESP_OK);
        assert(encoder.read_angle().error == ESP_ERR_NOT_FINISHED);
        assert((encoder_device.config & 3) == 0);
        assert(encoder_config_high == 0x1f);  // Só WD foi removido.
        assert((encoder_device.config & 0xc0) == 0xc0);
        assert((encoder_device.config & 0x30) == (mode == ReadMode::ANALOG ? 0x10 : 0x20));
        assert(encoder.read_angle().valid);
        const auto writes = encoder_device.writes;
        for (int index = 0; index < 5; ++index)
        {
            clock_us += 1000;
            assert(encoder.read_angle().valid);
        }
        assert(encoder_device.writes == writes);

        // Um reset isolado/registro alterado também precisa sair de LPM3.
        encoder_device.config |= 3;
        encoder_config_high |= 0x20;
        clock_us += 100001;
        assert(encoder.read_angle().error == ESP_ERR_NOT_FINISHED);
        assert((encoder_device.config & 3) == 0 && (encoder_config_high & 0x20) == 0);
        assert(encoder.read_angle().valid);

        // Trocar somente OUT não deve reconfigurar o caminho digital.
        if (mode == ReadMode::I2C)
        {
            encoder_device.config ^= 0x10;
            const auto before = encoder_device.writes;
            clock_us += 100001;
            assert(encoder.read_angle().valid);
            assert(encoder_device.writes == before);
        }
    }
}
