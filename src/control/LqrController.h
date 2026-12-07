#pragma once

#if defined(ESP_PLATFORM)
#include <esp_attr.h>
#else
#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif
#endif

#include <cstdint>

#include "control/balance_calibration.h"
#include "control/control_sample.h"
#include "encoders/angle_sample.h"

class LqrController
{
   public:
    // Ajustes e calibração adaptativa.
    void apply_settings(const BenchSettings & requested);
    bool restore_balance(const BalanceCalibration & calibration);
    BalanceCalibration get_balance_calibration() const { return balance_calibration; }

    // Operação e estado publicado.
    IRAM_ATTR void update(const EncoderSamples & samples, int64_t now_us);
    bool enable();
    IRAM_ATTR void disable();
    IRAM_ATTR void trip(ControlFault fault);
    void refresh_telemetry_state();
    const ControlState & get_state() const { return state; }

   private:
    // Janela curta de amostras para a regressão da velocidade.
    struct RateWindow
    {
        static constexpr int capacity = 16;
        static constexpr int index_mask = capacity - 1;
        int64_t time_us[capacity] = {};
        float step_rad[capacity] = {};
        int count = 0;
        int head = 0;
    };

    // Amostras, estimação e limites.
    IRAM_ATTR ControlFault check_samples(const EncoderSamples & samples, int64_t now_us) const;
    IRAM_ATTR bool estimate_speed(const AngleSample & sample,
                                  AngleSample & previous,
                                  RateWindow & window,
                                  bool & ready,
                                  float & speed_rad_s,
                                  uint32_t period_us,
                                  float time_constant_s,
                                  float nominal_weight);
    IRAM_ATTR void start_rate_window(const AngleSample & sample,
                                     AngleSample & previous,
                                     RateWindow & window);
    IRAM_ATTR void append_rate_sample(const AngleSample & sample,
                                      const AngleSample & previous,
                                      RateWindow & window);
    IRAM_ATTR void trim_rate_window(RateWindow & window, int64_t newest_us, uint32_t period_us);
    IRAM_ATTR bool fit_rate_window(const RateWindow & window,
                                   int64_t newest_us,
                                   float & slope_rad_s) const;
    IRAM_ATTR void reset_rate_window(RateWindow & window);
    IRAM_ATTR void reset_estimation();
    IRAM_ATTR ControlFault check_limits() const;

    // Até duas leituras perdidas por encoder são descartadas; a terceira consecutiva encerra.
    static constexpr unsigned max_skipped_samples = 3;

    // Equilíbrio adaptativo.
    IRAM_ATTR void update_balance(int64_t now_us, float requested_nm, float limit_nm);
    IRAM_ATTR void update_balance_filters(float dt_s, bool nominal_dt, float wheel_absolute);
    IRAM_ATTR bool apply_balance_step(float dt_s, float wheel_absolute, float max_step_rad);
    IRAM_ATTR void validate_balance_window(int64_t elapsed_us,
                                           float dt_s,
                                           float wheel_absolute,
                                           float limit_nm);
    IRAM_ATTR void flush_balance_batch();
    uint32_t balance_sensor_signature() const;
    float absolute_wheel_speed() const;
    IRAM_ATTR void clear_balance_window();
    void reset_balance_learning();

    // Ajustes ativos e estado publicado.
    BenchSettings settings;
    ControlState state;

    // Estimação de velocidade e prazos do LQR.
    AngleSample previous_pendulum;
    AngleSample previous_motor;
    RateWindow pendulum_rate_window;
    RateWindow motor_rate_window;
    bool pendulum_ready = false;
    bool motor_ready = false;
    int64_t next_control_us = 0;
    unsigned pendulum_skipped_samples = 0;
    unsigned motor_skipped_samples = 0;
    int64_t last_pendulum_sample_us = 0;
    int64_t last_motor_sample_us = 0;

    // Calibração e adaptação do equilíbrio.
    BalanceCalibration balance_calibration;
    int64_t last_balance_us = 0;
    float balance_wheel_square = 0;
    float balance_body_rate_rad_s = 0;
    float balance_torque_nm = 0;
    int64_t balance_window_us = 0;
    int64_t balance_batch_us = 0;
    double balance_window_s = 0;
    double balance_window_sum = 0;
    double balance_window_square = 0;
    double balance_reference_sum = 0;
    double balance_reference_time_sum = 0;
    float balance_batch_s = 0.0F;
    float balance_batch_sum = 0.0F;
    float balance_batch_square = 0.0F;
    float balance_batch_ref_sum = 0.0F;
    float balance_batch_ref_time_sum = 0.0F;
    uint32_t balance_batch_count = 0;
    float balance_previous_rms_rad_s = -1;

    // Limites e coeficientes derivados em apply_settings.
    float pendulum_limit_rad = 0.0F;
    float wheel_limit_rad_s = 0.0F;
    float torque_limit_nm = 0.0F;
    float balance_stall_torque_nm = 0.0F;
    float balance_emf_torque_per_rad_s = 0.0F;
    float pendulum_rate_time_constant_s = 0.0F;
    float motor_rate_time_constant_s = 0.0F;
    float pendulum_rate_nominal_weight = 0.0F;
    float motor_rate_nominal_weight = 0.0F;
    float balance_max_reference_rad = 0.0F;
    float balance_max_step_rate_rad_s = 0.0F;
    float balance_ratio = 0.0F;
    float balance_inverse_adaptation_s = 0.0F;
    float balance_filter_time_constant_s = 0.0F;
    float balance_nominal_weight = 0.0F;
    float balance_nominal_slow_weight = 0.0F;
    int64_t balance_validation_us = 60000000;
};
