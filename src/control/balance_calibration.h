#pragma once

#include <cstdint>

// A referência aprendida não altera o zero geométrico nem os ganhos do LQR.
// A assinatura identifica a fonte e a calibração angular usadas na medição.
struct BalanceCalibration
{
    uint32_t version = 0;
    uint32_t sensor_signature = 0;
    int32_t reference_mdeg = 0;
};

static_assert(sizeof(BalanceCalibration) == 12);
