#pragma once

#include <cstdint>

// Registro separado mantém os ajustes v8 e o protocolo existentes compatíveis.
// Os offsets de corrente são medidos novamente, sempre com a ponte desligada.
struct MotorAlignment
{
    uint32_t version = 1;
    uint32_t hardware_signature = 0;
    uint32_t encoder_signature = 0;
    int32_t pole_pairs = 0;
    float electrical_zero_rad = 0;
    float sensor_direction = 1;
};

static_assert(sizeof(MotorAlignment) == 24);
