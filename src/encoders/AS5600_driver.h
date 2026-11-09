#pragma once

#include <driver/i2c_master.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_oneshot.h>

#include "angle_sample.h"

struct AS5600_config
{
    int adc_gpio;
    i2c_port_num_t i2c_port;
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
                   const BenchSettings & initial_settings,
                   bool motor);

    // Preparar os dois antes de aplicar evita alterar só um encoder em caso de falha.
    esp_err_t prepare_settings(const BenchSettings & requested);
    void commit_settings(const BenchSettings & requested);
    void cancel_settings();
    AngleSample read_angle();

   private:
    esp_err_t ensure_configuration(AngleSample & sample);
    esp_err_t read_analog(float & angle_rad, AngleSample & sample);
    esp_err_t read_i2c(float & angle_rad, AngleSample & sample);
    float adjust_angle(float angle_rad) const;
    // Desembrulha o ângulo antes de filtrar.
    float filter_angle(float angle_rad, int64_t time_us);

    AS5600_config config{};

    adc_oneshot_unit_handle_t adc_handle = nullptr;
    adc_channel_t adc_channel = ADC_CHANNEL_0;
    adc_cali_handle_t calibration_handle = nullptr;

    i2c_master_bus_handle_t i2c_bus = nullptr;
    i2c_master_dev_handle_t i2c_device = nullptr;

    BenchSettings settings;
    bool is_motor = false;
    adc_cali_handle_t pending_calibration = nullptr;
    i2c_master_dev_handle_t pending_device = nullptr;
    LowPassFilter filter;
    LowPassFilter pending_filter;

    AngleSample last_sample;

    // Ângulo desembrulhado do filtro. Fica em double: o acumulador cresce sem
    // limite com a roda girando e float perde resolução na soma dos incrementos.
    // São poucas operações double por amostra, fora do laço crítico do filtro.
    double continuous_angle_rad = 0.0;
    float previous_angle_rad = 0.0F;
    bool filter_initialized = false;
    // A conferência de CONF_H/L vale por 100 ms nos dois modos; commit_settings
    // zera o prazo para conferir logo após aplicar ajustes.
    int64_t next_config_check_us = 0;
    // No modo analógico, a referência I2C de comparação é lida a cada quatro
    // amostras; a posição no ciclo indica se esta amostra atualiza ou reaproveita.
    uint32_t i2c_reference_counter = 0;
    // Zero e sentido derivados dos ajustes. Antes eram recalculados a cada
    // amostra em adjust_angle, pagando uma divisão double por leitura.
    float direction = 1.0F;
    float zero_rad = 0.0F;
};
