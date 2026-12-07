#pragma once

#include "telemetry/bench_link.h"

// Recursos compartilhados entre as três tasks. As filas são criadas no boot.
struct FirmwareChannels
{
    BenchLinkQueues queues;
    QueueHandle_t settings_commands = nullptr;
    QueueHandle_t acquisition_replies = nullptr;
    QueueHandle_t calibration_commands = nullptr;
    TaskHandle_t bench_task_handle = nullptr;
    TaskHandle_t control_task_handle = nullptr;
    TaskHandle_t acquisition_task_handle = nullptr;
    std::atomic<int64_t> last_heartbeat_us{0};
    std::atomic<bool> stop_requested{false};
    std::atomic<bool> bench_tx_pending{false};
    std::atomic<uint32_t> balance_save_completed{0};
    std::atomic<esp_err_t> balance_save_error{ESP_OK};
    std::atomic<uint32_t> burst_dropped{0};

    // Os máximos de duração do controle são zerados a cada relatório.
    std::atomic<uint32_t> control_work_us{0};
    std::atomic<uint32_t> control_work_max_us{0};
    std::atomic<uint32_t> foc_work_us{0};
    std::atomic<uint32_t> foc_work_max_us{0};
};
