#pragma once

#include <cmath>
#include <cstdint>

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

// Versões em float para o caminho de aquisição: não chamam fmod/remainder, que
// no ESP32 caem em rotinas de precisão dupla e custam centenas de instruções por
// amostra. As conversões e a aritmética usadas aqui são instruções do FPU.
inline float wrap_angle(float angle_rad)
{
    constexpr float turn = static_cast<float>(full_turn_rad);
    constexpr float inverse_turn = static_cast<float>(1.0 / full_turn_rad);

    // A saída do filtro é um ângulo desembrulhado e pode acumular mais de uma
    // volta: desconta as voltas inteiras antes do ajuste final de uma volta.
    if (angle_rad < 0.0F || angle_rad >= turn)
    {
        angle_rad -= static_cast<float>(static_cast<int32_t>(angle_rad * inverse_turn)) * turn;
        if (angle_rad < 0.0F)
            angle_rad += turn;
        // A soma pode arredondar para float(2π) quando a entrada é um negativo
        // minúsculo (ex.: -1e-9F); nesse caso o valor exato é 0, não uma volta.
        if (angle_rad >= turn)
            angle_rad -= turn;
    }
    return angle_rad;
}

inline float angle_difference(float angle_rad, float previous_angle_rad)
{
    constexpr float turn = static_cast<float>(full_turn_rad);
    constexpr float half_turn = static_cast<float>(full_turn_rad / 2.0);

    // As entradas vêm em [0, 2π), então a diferença cabe em (-2π, 2π) e um
    // passo de uma volta resolve o cruzamento de 0/2π.
    float difference = angle_rad - previous_angle_rad;
    if (difference > half_turn)
        difference -= turn;
    else if (difference < -half_turn)
        difference += turn;
    return difference;
}

// Chamadas com tipos mistos (por exemplo float com double) continuam na versão
// double, preservando as contas existentes fora do caminho de aquisição.
template <typename T>
inline float wrap_angle(T angle_rad)
{
    return wrap_angle(static_cast<double>(angle_rad));
}

template <typename T, typename U>
inline double angle_difference(T angle_rad, U previous_angle_rad)
{
    return angle_difference(static_cast<double>(angle_rad),
                            static_cast<double>(previous_angle_rad));
}
