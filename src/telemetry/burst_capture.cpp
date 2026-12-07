#include "burst_capture.h"

#ifdef ESP_PLATFORM
#include <esp_attr.h>
#else
#define IRAM_ATTR
#endif

#include <algorithm>
#include <cmath>
#include <limits>

#include "encoders/acquisition_schedule.h"
#include "telemetry/generated/telemetry_bp.h"

static constexpr uint32_t burst_period_us = 500;
static constexpr int64_t burst_duration_us = 2000000;

/**
 * @brief Converte uma grandeza para o campo assinado de 16 bits da rajada.
 * @param value Valor de entrada da operação.
 * @param scale Fator de conversão para a unidade transmitida.
 * @return Valor arredondado e saturado, ou zero se a entrada não for finita.
 */
static IRAM_ATTR int16_t wire_milli(float value, float scale)
{
    if (!std::isfinite(value))
        return 0;
    const float scaled = std::clamp(value * scale, -32768.0F, 32767.0F);
    return static_cast<int16_t>(scaled >= 0.0F ? scaled + 0.5F : scaled - 0.5F);
}

/**
 * @brief Converte uma grandeza para o campo assinado de 32 bits da rajada.
 * @details Os campos de 32 bits da rajada não cabem em int16.
 * @param value Valor de entrada da operação.
 * @param scale Fator de conversão para a unidade transmitida.
 * @return Valor arredondado e saturado, ou zero se a entrada não for finita.
 */
static IRAM_ATTR int32_t wire_wide(float value, float scale)
{
    if (!std::isfinite(value))
        return 0;
    const float scaled = value * scale;
    if (scaled >= 2147483520.0F)
        return std::numeric_limits<int32_t>::max();
    if (scaled <= -2147483648.0F)
        return std::numeric_limits<int32_t>::min();
    return static_cast<int32_t>(scaled >= 0.0F ? scaled + 0.5F : scaled - 0.5F);
}
/**
 * @brief Inicia uma rajada de telemetria de alta taxa.
 * @details O primeiro prazo é o instante do comando; a grade de 500 us segue o
 * relógio absoluto de esp_timer, não o período do tick do FOC.
 * @param frames Fila de quadros da rajada.
 * @param now_us Instante atual em microssegundos.
 */
void BurstCapture::start(QueueHandle_t frames, int64_t now_us)
{
    end_us = now_us + burst_duration_us;
    next_us = now_us;
    sequence = 0;
    missed_periods = 0;
    xQueueReset(frames);
}

/**
 * @brief Publica a rajada de alta taxa enquanto a janela está aberta.
 * @details O prazo é absoluto na grade de 500 us. Uma passagem atrasada publica
 * no máximo uma amostra real; o prazo avança para o próximo item da grade e os
 * períodos vencidos entram na sequência, então a lacuna aparece na sequência e
 * no timestamp do quadro seguinte. O envio para a fila nunca espera.
 * @param frames Fila de quadros da rajada.
 * @param dropped Contador de descartes por fila cheia.
 * @param now_us Instante atual em microssegundos.
 * @param current_q_a Corrente de quadratura medida em ampères.
 * @param speed_rad_s Velocidade bruta do encoder em radianos por segundo.
 * @param torque_nm Torque alvo em newton-metros.
 */
void IRAM_ATTR BurstCapture::publish(QueueHandle_t frames,
                                     std::atomic<uint32_t> & dropped,
                                     int64_t now_us,
                                     float current_q_a,
                                     float speed_rad_s,
                                     float torque_nm)
{
    advance_acquisition_deadline(now_us, burst_period_us, next_us, missed_periods);
    sequence += missed_periods + 1;
    missed_periods = 0;

    // Corrente de quadratura medida, velocidade bruta do encoder e torque alvo.
    const BurstTelemetry burst{sequence,
                               static_cast<uint32_t>(now_us),
                               wire_milli(current_q_a, 1000.0F),
                               wire_wide(speed_rad_s, 1000.0F),
                               wire_wide(torque_nm, 1000000.0F)};
    if (xQueueSend(frames, &burst, 0) != pdTRUE)
        dropped.fetch_add(1, std::memory_order_relaxed);
}
