#include <deque>
#define main legacy_motor_main
#define adc_oneshot_read baseline_adc_oneshot_read
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type"
#include "test_motor_driver.cpp"
#pragma GCC diagnostic pop
#undef adc_oneshot_read
#undef main

static std::deque<int> readings;
static unsigned conversion_count = 0;
esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t handle, adc_channel_t channel, int * raw)
{
    if (channel == 13 && !readings.empty())
    {
        ++conversion_count;
        *raw = readings.front();
        readings.pop_front();
        return ESP_OK;
    }
    return baseline_adc_oneshot_read(handle, channel, raw);
}

int main()
{
    AS5600_driver encoder;
    BenchSettings settings;
    settings.oversampling = 4;
    settings.motor_min_mv = 355;
    settings.motor_max_mv = 2994;
    encoder_device = {};
    encoder_device.config = 0x10;
    encoder_config_high = 0;
    assert(encoder.init({13, 0, 23, 5}, &rotor_angle, motor_encoder_settings(settings)) == ESP_OK);
    for (const int transient : {3063, 4095})
    {
        readings = {2989, transient, 2984, 2983, 2982};
        conversion_count = 0;
        const auto sample = encoder.read_angle();
        assert(sample.valid && conversion_count == 5);
        assert(sample.voltage_mv == 2985);
        assert(sample.raw_angle_rad > 6.2F);
    }
    // Duas conversões extras no total; falha persistente nunca vira leitura válida.
    for (const int persistent : {3063, 4095})
    {
        readings = {persistent, persistent, persistent, 2980};
        conversion_count = 0;
        const auto sample = encoder.read_angle();
        assert(!sample.valid && sample.error == ESP_ERR_INVALID_RESPONSE);
        assert(conversion_count == 3 && readings.size() == 1);
    }
    readings = {2989, 3063, 2984, 3063, 2983, 3063, 2982};
    conversion_count = 0;
    assert(!encoder.read_angle().valid);
    assert(conversion_count == 6);  // O orçamento não reinicia em cada conversão.
}
