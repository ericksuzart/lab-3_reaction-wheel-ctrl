#pragma once

#if defined(ESP_PLATFORM)
#include <esp_attr.h>
#else
#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif
#endif

#include <driver/i2c_master.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_oneshot.h>

#include <array>

#include "config/encoder_settings.h"
#include "encoders/angle_sample.h"

struct AS5600_config
{
    int adc_gpio;             // Leitura analógica.
    i2c_port_num_t i2c_port;  // Barramento I2C do encoder.
    gpio_num_t sda_gpio;
    gpio_num_t scl_gpio;
};

class AS5600_driver
{
   public:
    AS5600_driver() = default;
    ~AS5600_driver();
    AS5600_driver(const AS5600_driver &) = delete;
    AS5600_driver & operator=(const AS5600_driver &) = delete;

    esp_err_t init(const AS5600_config & hardware_config,
                   adc_oneshot_unit_handle_t shared_adc,
                   const EncoderSettings & initial_settings);

    // Salvar configs. Recebem o canal já validado por valid_settings().
    esp_err_t prepare_settings(const EncoderSettings & requested);
    void commit_settings(const EncoderSettings & requested);
    void cancel_settings();

    // Aquisição e manutenção periódica.
    IRAM_ATTR AngleSample read_angle();
    void service_config();
    // Lê a referência mesmo fora do prazo: a calibração do encoder precisa dela
    // antes de cada amostra.
    bool service_reference(int64_t now_us, int64_t next_deadline_us, bool force = false);

   private:
    static constexpr std::size_t adc_segment_count = 32;

    // Configuração do sensor.
    void rebuild_adc_voltage_lut();
    void rebuild_analog_segments();
    esp_err_t ensure_configuration(AngleSample & sample);
    int64_t next_config_check_deadline(int64_t now_us) const;

    // Leitura analógica, I2C e referência de comparação.
    IRAM_ATTR esp_err_t read_analog(float & angle_rad, AngleSample & sample);
    esp_err_t read_i2c(float & angle_rad, AngleSample & sample);
    esp_err_t read_reference();
    IRAM_ATTR void use_reference(AngleSample & sample) const;
    int64_t reference_budget_us() const;
    int64_t next_reference_deadline(int64_t now_us) const;

    // Ajuste de zero/sentido e filtro.
    IRAM_ATTR float adjust_angle(float angle_rad) const;
    IRAM_ATTR float filter_angle(float angle_rad, int64_t time_us);

    // Hardware e configuração.
    AS5600_config config{};
    adc_oneshot_unit_handle_t adc_handle = nullptr;
    adc_channel_t adc_channel = ADC_CHANNEL_0;
    adc_cali_handle_t calibration_handle = nullptr;
    i2c_master_bus_handle_t i2c_bus = nullptr;
    i2c_master_dev_handle_t i2c_device = nullptr;

    // Ajustes do canal e recursos pendentes de aplicação.
    EncoderSettings settings;
    adc_cali_handle_t pending_calibration = nullptr;
    i2c_master_dev_handle_t pending_device = nullptr;
    LowPassFilter filter;
    LowPassFilter pending_filter;

    // Filtro e detecção de lacunas na aquisição.
    AngleSample last_sample;
    double continuous_angle_rad = 0.0;
    float previous_angle_rad = 0.0F;
    bool filter_initialized = false;

    // Conferência periódica do registrador CONF.
    void note_config_failure();
    void note_config_success();
    int64_t next_config_check_us = 0;
    uint32_t config_error_streak = 0;
    bool config_checked_this_sample = false;
    bool deferred_config = false;
    bool settle_pending = false;

    // Referência I2C de comparação.
    uint32_t i2c_reference_counter = 0;
    bool reference_offpass = false;
    AngleSample reference_sample;
    int64_t next_reference_us = 0;

    // Zero, sentido e tabelas analógicas derivados dos ajustes.
    float direction = 1.0F;
    float zero_rad = 0.0F;
    int analog_min_mv = 0;
    float inverse_range_mv = 0.0F;
    float inverse_oversampling = 1.0F;
    std::array<float, adc_segment_count> segment_lower_mv{};
    std::array<float, adc_segment_count> segment_upper_mv{};
    std::array<float, adc_segment_count> segment_inv_span{};
    std::array<int16_t, 4096> adc_voltage_lut_mv{};
    bool adc_voltage_lut_valid = false;
};
