#pragma once

#if defined(ESP_PLATFORM)
#include <esp_attr.h>
#else
#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif
#endif

#include "encoders/angle_sample.h"
#include "balance_calibration.h"

enum class ControlFault : uint8_t
{
    NONE,
    INVALID_SAMPLE,
    STALE_SAMPLE,
    SAMPLE_SKEW,
    SAMPLE_TIMING,
    PENDULUM_LIMIT,
    WHEEL_LIMIT,
    DRIVER,
    CONNECTION_TIMEOUT,
    CONTROL_TIMING
};

struct ControlState
{
    float pendulum_angle_rad = 0.0F;
    float pendulum_speed_rad_s = 0.0F;
    float wheel_speed_rad_s = 0.0F;  // Relativa à haste, como medido no encoder do motor.
    float torque_nm = 0.0F;
    bool ready = false;
    bool enabled = false;
    ControlFault fault = ControlFault::NONE;
    float balance_reference_rad = 0.0F;
    float balance_validated_reference_rad = 0.0F;
    float balance_wheel_mean_rad_s = 0.0F;
    float balance_wheel_rms_rad_s = 0.0F;
    // 0: desligado; 1: medindo base; 2: ajustando; 3: validado; 4: limite; 5: pausado.
    uint8_t balance_phase = 0;
};

class Controller
{
   public:
    void apply_settings(const BenchSettings & requested);
    IRAM_ATTR void update(const EncoderSamples & samples, int64_t now_us);
    bool enable();
    void disable();
    IRAM_ATTR void trip(ControlFault fault);
    bool restore_balance(const BalanceCalibration & calibration);
    BalanceCalibration get_balance_calibration() const { return balance_calibration; }
    const ControlState & get_state() const { return state; }


   private:
    // Janela curta de amostras para estimar a velocidade por regressão linear.
    // A diferença de uma única amostra a 1 ms tem ruído de quantização alto
    // (um passo do AS5600 = 1,53 rad/s); a regressão sobre ~6 ms reduz esse
    // ruído sem o atraso de fase de um filtro passa-baixas mais lento.
    struct RateWindow
    {
        static constexpr int capacity = 16;
        int64_t time_us[capacity] = {};
        double angle_rad[capacity] = {};
        int count = 0;
        int head = 0;
        double last_unwrapped_rad = 0.0;
        bool initialized = false;
    };

    IRAM_ATTR ControlFault check_samples(const EncoderSamples & samples,
                                        int64_t now_us) const;
    IRAM_ATTR bool estimate_speed(const AngleSample & sample,
                        AngleSample & previous,
                        RateWindow & window,
                        bool & ready,
                        float & speed_rad_s,
                        uint32_t period_us,
                        float time_constant_s);
    IRAM_ATTR void reset_rate_window(RateWindow & window);
    IRAM_ATTR ControlFault check_limits() const;
    IRAM_ATTR void update_balance(int64_t now_us, float requested_nm, float limit_nm);
    uint32_t balance_sensor_signature() const;
    float absolute_wheel_speed() const;
    void clear_balance_window();
    void reset_balance_learning();

    BenchSettings settings;
    ControlState state;
    AngleSample previous_pendulum;
    AngleSample previous_motor;
    RateWindow pendulum_rate_window;
    RateWindow motor_rate_window;
    bool pendulum_ready = false;
    bool motor_ready = false;
    int64_t next_control_us = 0;
    BalanceCalibration balance_calibration;
    int64_t last_balance_us = 0;
    float balance_wheel_square = 0;
    float balance_body_rate_rad_s = 0;
    float balance_torque_nm = 0;
    double balance_window_s = 0;
    double balance_window_sum = 0;
    double balance_window_square = 0;
    double balance_reference_sum = 0;
    double balance_reference_time_sum = 0;
    float balance_previous_rms_rad_s = -1;
    // Valores derivados de settings em apply_settings. O caminho quente do
    // controlador (update/estimate_speed/update_balance) usa estes campos para
    // não refazer divisões nem conversões double a cada tick (P4).
    float pendulum_limit_rad = 0.0F;
    float wheel_limit_rad_s = 0.0F;
    float torque_limit_nm = 0.0F;
    float pendulum_rate_time_constant_s = 0.0F;
    float motor_rate_time_constant_s = 0.0F;
    float balance_recovering_angle_rad = 0.0F;
    float balance_max_reference_rad = 0.0F;
    float balance_max_step_rate_rad_s = 0.0F;
    float balance_ratio = 0.0F;
    float balance_inverse_adaptation_s = 0.0F;
    float balance_filter_time_constant_s = 0.0F;
    float balance_validation_s = 0.0F;
};
