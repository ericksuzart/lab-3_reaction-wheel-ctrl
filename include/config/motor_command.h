#pragma once

#include <cstdlib>

#include "config/bench_settings.h"

enum class MotorMode : uint8_t
{
    DISABLED,
    TORQUE,
    VELOCITY,
    POSITION
};

// Modos que aceitam uma referência de movimento.
inline bool is_active_motor_mode(MotorMode mode)
{
    return mode == MotorMode::TORQUE || mode == MotorMode::VELOCITY || mode == MotorMode::POSITION;
}

// Referências temporárias da bancada: não são gravadas na NVS.
struct MotorCommand
{
    MotorMode mode = MotorMode::DISABLED;
    int32_t torque_unm = 0;
    int32_t speed_mrad_s = 0;
    int32_t position_mrad = 0;
    int32_t torque_limit_unm = 1000;
    int32_t speed_limit_mrad_s = 10000;
    int32_t velocity_kp_micro = 20000;  // N·m/(rad/s), multiplicado por 10^6.
    int32_t velocity_ki_micro = 2000;   // N·m/rad, multiplicado por 10^6.
    int32_t position_kp_milli = 8000;   // (rad/s)/rad, multiplicado por 10^3.
};

inline bool valid_motor_command(const MotorCommand & command, const BenchSettings & settings)
{
    return is_active_motor_mode(command.mode) && command.torque_limit_unm > 0 &&
           command.torque_limit_unm <= settings.torque_limit_unm &&
           command.speed_limit_mrad_s > 0 &&
           command.speed_limit_mrad_s < settings.wheel_limit_mrad_s &&
           std::llabs(static_cast<int64_t>(command.torque_unm)) <= command.torque_limit_unm &&
           std::llabs(static_cast<int64_t>(command.speed_mrad_s)) <= command.speed_limit_mrad_s &&
           std::llabs(static_cast<int64_t>(command.position_mrad)) <= 1000000 &&
           command.velocity_kp_micro > 0 && command.velocity_kp_micro <= 1000000 &&
           command.velocity_ki_micro >= 0 && command.velocity_ki_micro <= 10000000 &&
           command.position_kp_milli > 0 && command.position_kp_milli <= 100000;
}
