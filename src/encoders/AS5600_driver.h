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
    // Em aquisições abaixo de 2 ms a conferência de CONF_H/L sai deste passe:
    // a task de aquisição chama service_config() depois das duas leituras, para
    // o custo (~330 us) não deslocar o timestamp das amostras.
    void service_config();
    // Abaixo de 2 ms a referência I2C de comparação (~390 us) também sai do
    // passe. A task de aquisição chama service_reference() entre as leituras e
    // a espera, só quando a folga até o próximo prazo comporta a transação.
    // Devolve true quando leu a referência nesta chamada.
    bool service_reference(int64_t now_us, int64_t next_deadline_us);

   private:
    esp_err_t ensure_configuration(AngleSample & sample);
    esp_err_t read_analog(float & angle_rad, AngleSample & sample);
    esp_err_t read_i2c(float & angle_rad, AngleSample & sample);
    esp_err_t read_reference();
    void use_reference(AngleSample & sample) const;
    int64_t reference_budget_us() const;
    int64_t next_reference_deadline(int64_t now_us) const;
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
    // zera o prazo para conferir logo após aplicar ajustes. As conferências dos
    // dois encoders ficam defasadas (motor na grade de 100 ms, haste em 100 ms
    // + 50 ms) para não caírem no mesmo passe em taxas altas.
    int64_t next_config_check_us = 0;
    // Falhas consecutivas de I2C na conferência de CONF. Depois de três, o
    // barramento é resetado para recuperar de um lock-up sem exigir reboot.
    uint32_t config_error_streak = 0;
    int64_t next_config_check_deadline(int64_t now_us) const;
    // No passe em que a conferência de CONF rodou, a referência I2C de
    // comparação (~390 us) é pulada: somar as duas transações estouraria a
    // guarda de 1,5 período do estimador na aquisição de 2 ms.
    bool config_checked_this_sample = false;
    // No modo analógico acima de 2 ms a referência I2C de comparação é lida a
    // cada quatro amostras; a posição no ciclo indica se esta amostra atualiza
    // ou reaproveita. Abaixo de 2 ms ela é lida por service_reference().
    uint32_t i2c_reference_counter = 0;
    // A referência é diagnóstico, mas precisa continuar disponível para a curva
    // verde. Em aquisição abaixo de 2 ms (mais de 500 Hz) a transação de ~390 us
    // sairia caro do passe; ela passa a ser lida fora dele, a 10 Hz, e o
    // resultado fica em cache para as amostras seguintes.
    bool reference_offpass = false;
    AngleSample reference_sample;
    int64_t next_reference_us = 0;
    bool deferred_config = false;
    bool settle_pending = false;
    // Zero e sentido derivados dos ajustes. Antes eram recalculados a cada
    // amostra em adjust_angle, pagando uma divisão double por leitura.
    float direction = 1.0F;
    float zero_rad = 0.0F;
};
