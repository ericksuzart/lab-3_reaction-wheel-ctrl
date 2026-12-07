#pragma once

// Seno e cosseno rápidos para o laço do FOC.
//
// Uma tabela com 256 segmentos por volta e interpolação linear evita as
// chamadas de sinf/cosf do libm: no ESP32 os kernels de precisão simples ainda
// fazem redução de argumento cara quando o ângulo elétrico cresce (o dobro do
// custo do laço). O erro máximo da interpolação é ~7,5e-5, bem abaixo da
// quantização do encoder (~1,5e-3 rad) e do ruído de corrente.
//
// A redução de volta usa só comparação e aritmética float (sem fmod/remainder).

#if defined(ESP_PLATFORM)
#include <esp_attr.h>
#else
#ifndef DRAM_ATTR
#define DRAM_ATTR
#endif
#endif

#include <cmath>
#include <cstdint>
#include <limits>

namespace fast_sincos
{
constexpr std::uint32_t segments = 256;
constexpr std::uint32_t quarter_segments = segments / 4;
constexpr float two_pi = 6.28318530717958647692F;
constexpr float inverse_two_pi = 0.15915494309189533577F;

// sin(2π * i / 256), i = 0..256, mantida em DRAM para leitura sem cache miss no FOC.
DRAM_ATTR inline constexpr float table[segments + 1] = {
  0.0,          0.024541229,  0.049067674,  0.073564564,  0.09801714,   0.122410675,  0.146730474,
  0.170961889,  0.195090322,  0.21910124,   0.24298018,   0.266712757,  0.290284677,  0.31368174,
  0.336889853,  0.359895037,  0.382683432,  0.405241314,  0.427555093,  0.44961133,   0.471396737,
  0.492898192,  0.514102744,  0.53499762,   0.555570233,  0.575808191,  0.595699304,  0.615231591,
  0.634393284,  0.653172843,  0.671558955,  0.689540545,  0.707106781,  0.724247083,  0.740951125,
  0.757208847,  0.773010453,  0.788346428,  0.803207531,  0.817584813,  0.831469612,  0.844853565,
  0.85772861,   0.870086991,  0.881921264,  0.893224301,  0.903989293,  0.914209756,  0.923879533,
  0.932992799,  0.941544065,  0.949528181,  0.956940336,  0.963776066,  0.970031253,  0.97570213,
  0.98078528,   0.985277642,  0.98917651,   0.992479535,  0.995184727,  0.997290457,  0.998795456,
  0.999698819,  1.0,          0.999698819,  0.998795456,  0.997290457,  0.995184727,  0.992479535,
  0.98917651,   0.985277642,  0.98078528,   0.97570213,   0.970031253,  0.963776066,  0.956940336,
  0.949528181,  0.941544065,  0.932992799,  0.923879533,  0.914209756,  0.903989293,  0.893224301,
  0.881921264,  0.870086991,  0.85772861,   0.844853565,  0.831469612,  0.817584813,  0.803207531,
  0.788346428,  0.773010453,  0.757208847,  0.740951125,  0.724247083,  0.707106781,  0.689540545,
  0.671558955,  0.653172843,  0.634393284,  0.615231591,  0.595699304,  0.575808191,  0.555570233,
  0.53499762,   0.514102744,  0.492898192,  0.471396737,  0.44961133,   0.427555093,  0.405241314,
  0.382683432,  0.359895037,  0.336889853,  0.31368174,   0.290284677,  0.266712757,  0.24298018,
  0.21910124,   0.195090322,  0.170961889,  0.146730474,  0.122410675,  0.09801714,   0.073564564,
  0.049067674,  0.024541229,  0.0,          -0.024541229, -0.049067674, -0.073564564, -0.09801714,
  -0.122410675, -0.146730474, -0.170961889, -0.195090322, -0.21910124,  -0.24298018,  -0.266712757,
  -0.290284677, -0.31368174,  -0.336889853, -0.359895037, -0.382683432, -0.405241314, -0.427555093,
  -0.44961133,  -0.471396737, -0.492898192, -0.514102744, -0.53499762,  -0.555570233, -0.575808191,
  -0.595699304, -0.615231591, -0.634393284, -0.653172843, -0.671558955, -0.689540545, -0.707106781,
  -0.724247083, -0.740951125, -0.757208847, -0.773010453, -0.788346428, -0.803207531, -0.817584813,
  -0.831469612, -0.844853565, -0.85772861,  -0.870086991, -0.881921264, -0.893224301, -0.903989293,
  -0.914209756, -0.923879533, -0.932992799, -0.941544065, -0.949528181, -0.956940336, -0.963776066,
  -0.970031253, -0.97570213,  -0.98078528,  -0.985277642, -0.98917651,  -0.992479535, -0.995184727,
  -0.997290457, -0.998795456, -0.999698819, -1.0,         -0.999698819, -0.998795456, -0.997290457,
  -0.995184727, -0.992479535, -0.98917651,  -0.985277642, -0.98078528,  -0.97570213,  -0.970031253,
  -0.963776066, -0.956940336, -0.949528181, -0.941544065, -0.932992799, -0.923879533, -0.914209756,
  -0.903989293, -0.893224301, -0.881921264, -0.870086991, -0.85772861,  -0.844853565, -0.831469612,
  -0.817584813, -0.803207531, -0.788346428, -0.773010453, -0.757208847, -0.740951125, -0.724247083,
  -0.707106781, -0.689540545, -0.671558955, -0.653172843, -0.634393284, -0.615231591, -0.595699304,
  -0.575808191, -0.555570233, -0.53499762,  -0.514102744, -0.492898192, -0.471396737, -0.44961133,
  -0.427555093, -0.405241314, -0.382683432, -0.359895037, -0.336889853, -0.31368174,  -0.290284677,
  -0.266712757, -0.24298018,  -0.21910124,  -0.195090322, -0.170961889, -0.146730474, -0.122410675,
  -0.09801714,  -0.073564564, -0.049067674, -0.024541229, -0.0,
};

// Devolve sin e cos de um ângulo qualquer (radianos), com interpolação linear.
inline void evaluate(float angle_rad, float & sine, float & cosine)
{
    if (!std::isfinite(angle_rad))
    {
        const float nan = std::numeric_limits<float>::quiet_NaN();
        sine = cosine = nan;
        return;
    }
    // Reduz para [0, 2π) com truncamento e um ajuste para valores negativos.
    const float turns = angle_rad * inverse_two_pi;
    float whole = static_cast<float>(static_cast<int32_t>(turns));
    if (turns < whole)
        whole -= 1.0F;
    float position = (turns - whole) * static_cast<float>(segments);
    // O arredondamento float pode devolver exatamente 2π aqui; nesse caso a
    // posição volta para o início da tabela em vez de saturar no último ponto.
    if (position >= static_cast<float>(segments))
        position -= static_cast<float>(segments);
    if (position < 0.0F)
        position = 0.0F;
    const std::uint32_t index = static_cast<std::uint32_t>(position);
    const float fraction = position - static_cast<float>(index);
    const float sin_low = table[index];
    sine = sin_low + fraction * (table[index + 1] - sin_low);
    // cos(x) = sin(x + π/2): avança um quarto de volta na mesma tabela.
    std::uint32_t cos_index = index + quarter_segments;
    if (cos_index >= segments)
        cos_index -= segments;
    const float cos_low = table[cos_index];
    cosine = cos_low + fraction * (table[cos_index + 1] - cos_low);
}
}  // namespace fast_sincos
