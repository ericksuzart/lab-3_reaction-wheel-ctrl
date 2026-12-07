#pragma once

#include <cstdint>

// Registro separado evita que mudanças nos ajustes invalidem o alinhamento.
// Os offsets de corrente são medidos novamente, sempre com a ponte desligada.
struct MotorAlignment
{
    uint32_t valid = 0;  // 1 quando o alinhamento foi gravado.
    uint32_t hardware_signature = 0;
    uint32_t encoder_signature = 0;
    int32_t pole_pairs = 0;
    float electrical_zero_rad = 0;
    float sensor_direction = 1;
};

static_assert(sizeof(MotorAlignment) == 24);

// FNV-1a por valor de 32 bits, sem incluir padding nem depender do blob.
inline void signature_value(uint32_t & signature, uint32_t value)
{
    for (unsigned index = 0; index < 4; ++index)
    {
        signature = (signature ^ (value & 0xffU)) * 16777619U;
        value >>= 8;
    }
}
