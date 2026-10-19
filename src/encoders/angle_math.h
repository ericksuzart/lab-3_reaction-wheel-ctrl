#pragma once

#include <cmath>

constexpr double full_turn_rad = 2.0 * M_PI;

inline float wrap_angle(double angle_rad)
{
    double wrapped_rad = std::fmod(angle_rad, full_turn_rad);

    if (wrapped_rad < 0.0)
        wrapped_rad += full_turn_rad;

    const float result = static_cast<float>(wrapped_rad);
    return result >= static_cast<float>(full_turn_rad) ? 0.0F : result;
}

inline double angle_difference(double angle_rad, double previous_angle_rad)
{
    return std::remainder(angle_rad - previous_angle_rad, full_turn_rad);
}
