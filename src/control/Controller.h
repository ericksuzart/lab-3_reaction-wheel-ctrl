#pragma once

#include "encoders/angle_sample.h"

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
};

class Controller
{
   public:
    void apply_settings(const BenchSettings & requested);
    void update(const EncoderSamples & samples, int64_t now_us);
    bool enable();
    void disable();
    void trip(ControlFault fault);
    const ControlState & get_state() const { return state; }

   private:
    ControlFault check_samples(const EncoderSamples & samples, int64_t now_us) const;
    bool estimate_speed(const AngleSample & sample,
                        AngleSample & previous,
                        bool & ready,
                        float & speed_rad_s,
                        uint32_t period_us,
                        uint32_t cutoff_hz);
    ControlFault check_limits() const;

    BenchSettings settings;
    ControlState state;
    AngleSample previous_pendulum;
    AngleSample previous_motor;
    bool pendulum_ready = false;
    bool motor_ready = false;
    int64_t next_control_us = 0;
};
