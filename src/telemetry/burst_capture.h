#pragma once

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include <atomic>
#include <cstdint>

// A rajada avança em uma grade absoluta, independente do período do FOC.
class BurstCapture
{
   public:
    static constexpr UBaseType_t queue_depth = 16;

    void start(QueueHandle_t frames, int64_t now_us);
    bool capture_due(int64_t now_us) const { return now_us < end_us && now_us >= next_us; }
    // Chamado somente nos ticks em que capture_due() indica um quadro.
    void publish(QueueHandle_t frames,
                 std::atomic<uint32_t> & dropped,
                 int64_t now_us,
                 float current_q_a,
                 float speed_rad_s,
                 float torque_nm);

   private:
    int64_t end_us = 0;
    int64_t next_us = 0;
    uint32_t sequence = 0;
    uint32_t missed_periods = 0;
};
