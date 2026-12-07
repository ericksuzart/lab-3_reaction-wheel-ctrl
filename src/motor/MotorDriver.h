#pragma once

#if defined(ESP_PLATFORM)
#include <esp_attr.h>
#else
#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif
#endif

#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_continuous.h>

#include <array>
#include <cstdint>

#include "config/bench_settings.h"
#include "control/control_sample.h"

// Acesso direto ao hardware: GPIO, LEDC, ADC contínuo e conversão das correntes.
// Não executa FOC, movimento, identificação nem calibração de ensaios.
class MotorDriver
{
   public:
    // Ciclo de vida e ajustes de hardware.
    esp_err_t init(const BenchSettings & initial_settings);
    esp_err_t prepare_settings(const BenchSettings & requested);
    void cancel_settings();
    void apply_settings(const BenchSettings & requested);

    // Ponte, PWM e diagnóstico do acionamento.
    esp_err_t enable_bridge();
    void lower_enable();
    void disable_pwm() const;
    void clear_applied_voltage();
    IRAM_ATTR void record_bridge(MotorDriveDiagnostic & drive_diagnostic) const;
    bool is_initialized() const { return initialized; }
    bool is_bridge_enabled() const { return bridge_enabled; }
    IRAM_ATTR int get_enable_level() const;
    IRAM_ATTR uint16_t get_duty(unsigned index) const;
    bool voltage_loaded() const;
    float get_applied_voltage_d_v() const { return applied_voltage_d_v; }
    float get_applied_voltage_q_v() const { return applied_voltage_q_v; }

    // Offsets e correntes de fase.
    bool offsets_ready() const { return offset_count >= 128; }
    bool take_offset_sample();
    IRAM_ATTR esp_err_t read_currents(MotorDiagnostic & diagnostic,
                                      float & phase_a,
                                      float & phase_b,
                                      bool offsets_only = false,
                                      int64_t * sample_times_us = nullptr);
    IRAM_ATTR void record_currents(MotorDiagnostic & diagnostic, float phase_a, float phase_b);

    // Tensão aplicada ao motor.
    IRAM_ATTR esp_err_t set_voltage(float voltage_d, float voltage_q, float electrical_angle_rad);
    IRAM_ATTR esp_err_t set_voltage_rotation(float voltage_d,
                                             float voltage_q,
                                             float cosine,
                                             float sine);

    // Identidade dos pinos usados nos registros de alinhamento.
    static uint32_t hardware_signature();
    static constexpr uint32_t pwm_period_us = 1000000 / 25000;

   private:
    // Acumulador de conversões drenadas do ADC contínuo.
    struct CurrentReadings
    {
        int raw[2] = {-1, -1};
        uint32_t total_results = 0;
        uint32_t last_result_index[2] = {0, 0};
        uint32_t newest_index = 0;

        // Verdadeiro quando o lote inclui uma conversão de cada fase.
        bool has_both_phases() const { return total_results > 0 && raw[0] >= 0 && raw[1] >= 0; }
    };

    // Aquisição contínua das correntes.
    void rebuild_adc_voltage_lut();
    IRAM_ATTR esp_err_t drain_current_frames(CurrentReadings & readings);
    esp_err_t wait_for_current_frames(CurrentReadings & readings,
                                      bool & fresh_sample,
                                      int64_t deadline_us);
    IRAM_ATTR esp_err_t collect_current_frames(CurrentReadings & readings,
                                               bool & fresh_sample,
                                               const int64_t * sample_times_us);
    IRAM_ATTR esp_err_t stamp_conversion_times(CurrentReadings & readings,
                                               bool fresh_sample,
                                               int64_t * conversion_us);

    // Ajustes de hardware
    uint32_t adc_vref_mv = 0;
    uint32_t motor_supply_mv = 12000;
    float inverse_supply_v = 1000.0F / 12000.0F;

    // ADC contínuo, offsets e última amostra válida.
    adc_continuous_handle_t adc_handle = nullptr;
    uint8_t adc_drain_buffer[32]{};
    adc_cali_handle_t adc_calibration = nullptr;
    adc_cali_handle_t pending_adc_calibration = nullptr;
    std::array<int16_t, 4096> adc_voltage_lut_mv{};
    bool adc_voltage_lut_valid = false;
    adc_channel_t current_channels[2]{};
    int current_raw[2] = {-1, -1};
    int64_t current_time_us[2] = {0, 0};
    int64_t adc_last_read_us = 0;
    int64_t adc_last_sample_us = 0;
    bool current_sample_valid = false;
    float offsets_mv[2]{};
    float offset_sums_mv[2]{};
    unsigned offset_count = 0;
    int16_t offset_a_mv = -1;
    int16_t offset_b_mv = -1;

    // Ponte e tensão aplicada.
    bool initialized = false;
    bool bridge_enabled = false;
    float voltage_limit_v = 0.0F;
    uint32_t voltage_duties[3]{};
    float applied_voltage_d_v = 0;
    float applied_voltage_q_v = 0;
};
