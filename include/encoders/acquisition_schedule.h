#pragma once

#include <algorithm>
#include <cstdint>

inline void advance_acquisition_deadline(int64_t now_us,
                                         uint32_t period_us,
                                         int64_t & deadline_us,
                                         uint32_t & missed_periods)
{
    const int64_t late_us = now_us - deadline_us;
    if (late_us < static_cast<int64_t>(period_us))
    {
        deadline_us += period_us;
        return;
    }
    const int64_t elapsed_periods = late_us / period_us + 1;
    missed_periods += static_cast<uint32_t>(elapsed_periods - 1);
    deadline_us += elapsed_periods * period_us;
}

inline int64_t acquisition_wait_us(int64_t now_us,
                                   int64_t next_motor_us,
                                   int64_t next_pendulum_us,
                                   int64_t next_telemetry_us,
                                   bool telemetry_enabled)
{
    int64_t next_us = std::min(next_motor_us, next_pendulum_us);
    if (telemetry_enabled)
        next_us = std::min(next_us, next_telemetry_us);
    // Um prazo já vencido deve acordar a task logo, sem converter atraso
    // negativo em uma espera enorme no argumento unsigned do esp_timer.
    return std::max<int64_t>(1, next_us - now_us);
}
