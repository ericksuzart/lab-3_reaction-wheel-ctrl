#pragma once

#include <cstddef>
#include <cstdint>

#include "config/encoder_settings.h"

// A referência aprendida não altera o zero geométrico nem os ganhos do LQR.
// A assinatura identifica a fonte e a calibração angular usadas na medição.
struct BalanceCalibration
{
    uint32_t valid = 0;  // 1 quando a referência foi validada.
    uint32_t sensor_signature = 0;
    int32_t reference_mdeg = 0;
};

// Chave NVS da referência de equilíbrio da fonte de leitura ativa.
constexpr const char * balance_key(ReadMode mode)
{
    return mode == ReadMode::ANALOG ? "balance_adc" : "balance_i2c";
}

// Índice do registro de equilíbrio para a fonte de leitura ativa.
constexpr std::size_t balance_calibration_slot(ReadMode mode)
{
    static_assert(sizeof(BalanceCalibration) == 12, "BalanceCalibration deve ter 12 bytes");
    static_assert(
      static_cast<unsigned>(ReadMode::ANALOG) == 0 && static_cast<unsigned>(ReadMode::I2C) == 1,
      "BalanceCalibration exige ANALOG=0 e I2C=1");
    switch (mode)
    {
        case ReadMode::ANALOG:
            return 0;
        case ReadMode::I2C:
            return 1;
    }
    return 0;
}
