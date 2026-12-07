#pragma once

#include <driver/uart.h>
#include <esp_err.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "config/bench_settings.h"
#include "control/balance_calibration.h"
#include "control/control_sample.h"
#include "motor/motor_alignment.h"
#include "telemetry/serial_commands.h"

// Resposta compartilhada entre aquisição, controle e serial; a task de controle
// preenche e a serial consome (e grava, quando o comando autorizou).
struct SettingsReply
{
    uint32_t request_id;
    BenchSettings settings;
    bool applied;
    SettingsAction action = SettingsAction::SET;
    MotorAlignment alignment{};
    BalanceCalibration balance{};
    uint32_t balance_generation = 0;
    bool calibration = false;
};

// Gravação de registros usada pelo enlace. O firmware adapta o NVSManager e o
// teste nativo usa um armazenamento em memória, sem NVS real.
class BenchLinkStore
{
   public:
    virtual ~BenchLinkStore() = default;

    virtual esp_err_t save_blob(const char * key, const void * data, std::size_t length) = 0;
};

// Filas consumidas e produzidas por uma passagem do enlace serial.
struct BenchLinkQueues
{
    QueueHandle_t latest_samples = nullptr;
    QueueHandle_t telemetry_frames = nullptr;
    QueueHandle_t settings_replies = nullptr;
    QueueHandle_t control_commands = nullptr;
    QueueHandle_t control_frames = nullptr;
    QueueHandle_t burst_frames = nullptr;
    QueueHandle_t calibration_frames = nullptr;
    QueueHandle_t calibration_results = nullptr;
};

// Atômicos compartilhados com as tasks de aquisição e controle.
struct BenchLinkAtomics
{
    std::atomic<int64_t> * last_heartbeat_us = nullptr;
    std::atomic<bool> * stop_requested = nullptr;
    std::atomic<bool> * bench_tx_pending = nullptr;
    std::atomic<uint32_t> * balance_save_completed = nullptr;
    std::atomic<esp_err_t> * balance_save_error = nullptr;
    std::atomic<uint32_t> * control_work_us = nullptr;
    std::atomic<uint32_t> * control_work_max_us = nullptr;
    std::atomic<uint32_t> * foc_work_us = nullptr;
    std::atomic<uint32_t> * foc_work_max_us = nullptr;
};

inline constexpr const char * firmware_settings_key = "settings";
inline constexpr const char * firmware_alignment_key = "motor_align";

// Dependências montadas no boot e no harness dos testes nativos.
struct BenchLinkConfig
{
    BenchLinkQueues queues{};
    BenchLinkAtomics atomics{};
    BenchLinkStore * store = nullptr;
    BenchSettings settings{};
    const char * settings_key = firmware_settings_key;
    const char * alignment_key = firmware_alignment_key;
    // Ponteiros para os handles: os diagnósticos leem o valor atual, que só é
    // atribuído quando as outras duas tasks são criadas no boot.
    TaskHandle_t * control_task_handle = nullptr;
    TaskHandle_t * acquisition_task_handle = nullptr;
};

// Uma passagem do laço serial: UART, confirmações, telemetria e gravação em NVS.
class BenchLink
{
   public:
    explicit BenchLink(const BenchLinkConfig & configuration);

    // Atende no máximo uma pendência por chamada: transmissão, resposta,
    // comando, quadro de calibração/rajada ou relatório.
    void process_pending(uart_port_t uart);

   private:
    enum class ReplyStatus : uint8_t
    {
        OK = 0,
        BUSY = 1,
        INVALID_SETTINGS = 2,
        REJECTED = 3
    };

    enum class PeriodicReport
    {
        IDLE,
        PENDULUM,
        MOTOR,
        SYSTEM
    };

    enum class ControlReport
    {
        IDLE,
        IDENTIFICATION,
        DRIVER,
        BRIDGE,
        CURRENT,
        INDUCTANCE,
        MOTION,
        BALANCE
    };

    bool read_serial_command(uart_port_t uart, SettingsCommand & command);

    bool transmit_pending(uart_port_t uart);

    void publish_balance_save(uint32_t generation, esp_err_t error);

    void persist_balance_reference(const SettingsReply & reply);

    void publish_calibration_reply(const SettingsReply & reply);

    void persist_session_settings(SettingsReply & reply, const BenchSettings & settings);

    bool handle_settings_reply();

    bool handle_serial_command(uart_port_t uart);

    bool publish_calibration_frame();

    bool publish_burst_frame();

    bool publish_periodic_status();

    void publish_control_report();

    const BenchLinkConfig * config;
    SerialCommandParser parser;
    BenchSettings settings;
    bool awaiting_settings = false;
    uint32_t pending_request_id = 0;
    int64_t next_status_us = 0;
    PeriodicReport periodic_report = PeriodicReport::IDLE;
    ControlFrame control_frame;
    ControlReport control_report = ControlReport::IDLE;
    bool angles_first = true;
    std::size_t received = 0;
    std::size_t consumed = 0;
    EncoderSamples diagnostic_samples;
    SerialPacket outgoing;
    std::size_t sent = 0;
};
