"""Executa o módulo real do enlace serial com UART, filas e NVS simulados.

O harness compila src/telemetry/bench_link.cpp junto do firmware de testes.
As filas, a UART, o relógio e o armazenamento são fakes compartilhados em
tests/fakes/bench_link_hal.h.
"""

from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
SDK_HEADERS = (
    "esp_err.h",
    "esp_rom_sys.h",
    "esp_system.h",
    "esp_timer.h",
    "driver/uart.h",
    "freertos/FreeRTOS.h",
    "freertos/queue.h",
    "freertos/task.h",
)
MODULE_SOURCES = (
    "src/telemetry/bench_link.cpp",
    "src/telemetry/serial_protocol.cpp",
    "src/telemetry/serial_commands.cpp",
    "src/config/bench_settings.cpp",
    "src/config/encoder_settings.cpp",
    "src/telemetry/generated/telemetry_bp.c",
    "src/filters/low_pass_filter.cpp",
)
INCLUDE_PATHS = ("tests/fakes", "src", "include")
HARNESS = r'''
#include <algorithm>
#include <atomic>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <string>
#include <vector>

#include "telemetry/bench_link.h"
#include "telemetry/serial_commands.h"
#include "telemetry/serial_protocol.h"

// Exceção usada para encerrar o laço quando o relógio simulado chega ao fim.
struct Stop
{
};

// Relógio e ritmo da UART simulada.
static int64_t now_us = 1000;
static int64_t stop_us = 3000000;
static int64_t tx_advance_us = 15000;

// Fila genérica com a capacidade e o tamanho de item de cada fila do firmware.
struct FakeQueue
{
    std::size_t capacity = 1;
    std::size_t item_size = 1;
    std::deque<std::vector<uint8_t>> items;
};

static FakeQueue queue_latest_samples{1, sizeof(EncoderSamples), {}};
static FakeQueue queue_telemetry_frames{1, sizeof(TelemetryFrame), {}};
static FakeQueue queue_settings_replies{4, sizeof(SettingsReply), {}};
static FakeQueue queue_control_commands{4, sizeof(SettingsCommand), {}};
static FakeQueue queue_control_frames{1, sizeof(ControlFrame), {}};
static FakeQueue queue_burst_frames{16, sizeof(BurstTelemetry), {}};
static FakeQueue queue_calibration_frames{1, sizeof(EncoderCalibrationStatus), {}};
static FakeQueue queue_calibration_results{1, sizeof(EncoderCalibrationResult), {}};

static QueueHandle_t latest_samples = &queue_latest_samples;
static QueueHandle_t telemetry_frames = &queue_telemetry_frames;
static QueueHandle_t settings_replies = &queue_settings_replies;
static QueueHandle_t control_commands = &queue_control_commands;
static QueueHandle_t control_frames = &queue_control_frames;
static QueueHandle_t burst_frames = &queue_burst_frames;
static QueueHandle_t calibration_frames = &queue_calibration_frames;
static QueueHandle_t calibration_results = &queue_calibration_results;

// Atômicos compartilhados com o controle e a aquisição no firmware.
static std::atomic<int64_t> last_heartbeat_us{0};
static std::atomic<bool> stop_requested{false};
static std::atomic<bool> bench_tx_pending{false};
static std::atomic<uint32_t> balance_save_completed{0};
static std::atomic<esp_err_t> balance_save_error{ESP_OK};
static std::atomic<uint32_t> control_work_us{0};
static std::atomic<uint32_t> control_work_max_us{0};
static std::atomic<uint32_t> foc_work_us{0};
static std::atomic<uint32_t> foc_work_max_us{0};
static TaskHandle_t control_task_handle = nullptr;
static TaskHandle_t acquisition_task_handle = nullptr;

// Armazenamento de registros: registra chaves e dados e simula erro de commit.
static std::vector<std::string> saved_keys;
static std::vector<uint8_t> saved_data;
static int save_result = ESP_OK;
static int save_calls = 0;
static int fail_on_call = 0;

struct Storage : BenchLinkStore
{
    esp_err_t save_blob(const char * key, const void * data, std::size_t size) override
    {
        ++save_calls;
        saved_keys.emplace_back(key);
        const auto * bytes = static_cast<const uint8_t *>(data);
        saved_data.assign(bytes, bytes + size);
        if (fail_on_call != 0)
            return save_calls == fail_on_call ? ESP_ERR_NVS_INVALID_LENGTH : ESP_OK;
        return save_result;
    }
};

static Storage store;

// UART simulada e contadores dos quadros recebidos.
static std::deque<uint8_t> rx;
static std::vector<uint8_t> tx;
static std::size_t tx_fifo_capacity = 0;
static int tx_calls = 0;
static int partial_tx_calls = 0;
static int notify_takes = 0;
static int rx_reads = 0;
static std::size_t completed_packets = 0;
static std::vector<SettingsSnapshot> settings_frames;
static int angle_frames = 0;
static int control_packets = 0;
static int get_replies = 0;
static int status_frames = 0;
static int set_replies = 0;
static int save_replies = 0;
static int disable_replies = 0;
static int burst_frames_tx = 0;
static int64_t last_angle_tx_us = 0;
static int64_t maximum_angle_gap_us = 0;

// Injeção automática de heartbeat e GET para o cenário de privação.
static int64_t auto_heartbeat_us = 0;
static bool auto_get = false;
static int64_t last_rx_us = -100000;

// Fontes de quadros que, no firmware, são as tasks de controle e aquisição.
static bool auto_sources = false;
static int64_t last_control_frame_us = -100000;
static int64_t last_telemetry_frame_us = -100000;

static FakeQueue & fake_queue(QueueHandle_t handle)
{
    assert(handle != nullptr);
    return *static_cast<FakeQueue *>(handle);
}

int xQueueSend(QueueHandle_t handle, const void * item, int wait_ticks)
{
    (void)wait_ticks;
    FakeQueue & queue = fake_queue(handle);
    if (queue.items.size() >= queue.capacity)
        return pdFALSE;
    const auto * bytes = static_cast<const uint8_t *>(item);
    queue.items.emplace_back(bytes, bytes + queue.item_size);
    return pdTRUE;
}

int xQueueReceive(QueueHandle_t handle, void * item, int wait_ticks)
{
    FakeQueue & queue = fake_queue(handle);
    if (queue.items.empty())
    {
        if (wait_ticks > 0)
            now_us += wait_ticks * 1000;
        return pdFALSE;
    }
    std::memcpy(item, queue.items.front().data(), queue.item_size);
    queue.items.pop_front();
    return pdTRUE;
}

int xQueuePeek(QueueHandle_t handle, void * item, int wait_ticks)
{
    (void)wait_ticks;
    FakeQueue & queue = fake_queue(handle);
    if (queue.items.empty())
        return pdFALSE;
    std::memcpy(item, queue.items.front().data(), queue.item_size);
    return pdTRUE;
}

int xQueueOverwrite(QueueHandle_t handle, const void * item)
{
    FakeQueue & queue = fake_queue(handle);
    const auto * bytes = static_cast<const uint8_t *>(item);
    queue.items.clear();
    queue.items.emplace_back(bytes, bytes + queue.item_size);
    return pdTRUE;
}

int xQueueReset(QueueHandle_t handle)
{
    fake_queue(handle).items.clear();
    return pdTRUE;
}

int ulTaskNotifyTake(int clear_on_exit, int ticks_to_wait)
{
    (void)clear_on_exit;
    (void)ticks_to_wait;
    ++notify_takes;
    now_us += 1000;
    return 1;
}

UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t task)
{
    (void)task;
    return 1000;
}

int esp_reset_reason()
{
    return 0;
}

int esp_rom_get_reset_reason(int cpu)
{
    (void)cpu;
    return 0;
}

uint32_t esp_get_free_heap_size()
{
    return 10000;
}

uint32_t esp_get_minimum_free_heap_size()
{
    return 9000;
}

int64_t esp_timer_get_time()
{
    return now_us;
}

static void append_frame(uint8_t type, const uint8_t * bytes, std::size_t length)
{
    const auto packet = frame_message(type, bytes, length);
    rx.insert(rx.end(), packet.data, packet.data + packet.length);
}

static void append_command(SettingsAction action, uint32_t request_id)
{
    BenchCommand message{};
    message.action = static_cast<uint8_t>(action);
    message.request_id = request_id;
    uint8_t bytes[BYTES_LENGTH_BENCH_COMMAND]{};
    EncodeBenchCommand(&message, bytes);
    append_frame(MSG_COMMAND, bytes, sizeof(bytes));
}

[[maybe_unused]] static void append_settings_command(uint32_t request_id, const BenchSettings & settings)
{
    BenchSettingsCommand message{};
    message.command.action = static_cast<uint8_t>(SettingsAction::SET);
    message.command.request_id = request_id;
    message.settings.read_mode = static_cast<uint8_t>(settings.read_mode);
    const auto values = settings_values(settings);
    std::copy(values.begin(), values.end(), message.settings.values);
    std::copy(settings.motor_adc_correction_mv.begin(),
              settings.motor_adc_correction_mv.end(),
              message.settings.motor_adc_correction_mv);
    std::copy(settings.pendulum_adc_correction_mv.begin(),
              settings.pendulum_adc_correction_mv.end(),
              message.settings.pendulum_adc_correction_mv);
    uint8_t bytes[BYTES_LENGTH_BENCH_SETTINGS_COMMAND]{};
    EncodeBenchSettingsCommand(&message, bytes);
    append_frame(MSG_COMMAND, bytes, sizeof(bytes));
}

static void record_packet(const uint8_t * data, std::size_t length)
{
    uint8_t payload[serial_packet_capacity]{};
    const std::size_t payload_length = unframe_message(data, length, payload);
    assert(payload_length != 0);
    ++completed_packets;
    if (payload[2] == MSG_SETTINGS)
    {
        SettingsSnapshot snapshot{};
        DecodeSettingsSnapshot(&snapshot, payload + 3);
        settings_frames.push_back(snapshot);
        if (snapshot.action == static_cast<uint8_t>(SettingsAction::GET))
            ++get_replies;
        if (snapshot.action == static_cast<uint8_t>(SettingsAction::STATUS))
            ++status_frames;
        if (snapshot.action == static_cast<uint8_t>(SettingsAction::SET))
            ++set_replies;
        if (snapshot.action == static_cast<uint8_t>(SettingsAction::SAVE))
            ++save_replies;
        if (snapshot.action == static_cast<uint8_t>(SettingsAction::DISABLE))
            ++disable_replies;
    }
    else if (payload[2] == MSG_TELEMETRY)
    {
        ++angle_frames;
        if (last_angle_tx_us != 0)
            maximum_angle_gap_us = std::max(maximum_angle_gap_us, now_us - last_angle_tx_us);
        last_angle_tx_us = now_us;
    }
    else if (payload[2] == MSG_CONTROL)
    {
        ++control_packets;
    }
    else if (payload[2] == MSG_BURST)
    {
        ++burst_frames_tx;
    }
}

static void service_auto_commands()
{
    if (auto_heartbeat_us == 0 || now_us - last_rx_us < auto_heartbeat_us)
        return;
    append_command(SettingsAction::HEARTBEAT, 0);
    if (!auto_get)
    {
        append_command(SettingsAction::GET, 42);
        auto_get = true;
    }
    last_rx_us = now_us;
}

int uart_read_bytes(uart_port_t uart, void * buffer, std::size_t length, int wait_ticks)
{
    (void)uart;
    (void)wait_ticks;
    ++rx_reads;
    service_auto_commands();
    const auto size = std::min(length, rx.size());
    auto * out = static_cast<uint8_t *>(buffer);
    for (std::size_t index = 0; index < size; ++index)
    {
        out[index] = rx.front();
        rx.pop_front();
    }
    return static_cast<int>(size);
}

int uart_tx_chars(uart_port_t uart, const char * data, std::size_t length)
{
    (void)uart;
    ++tx_calls;
    const std::size_t accepted =
      tx_fifo_capacity == 0 ? length : std::min(length, tx_fifo_capacity);
    if (accepted < length)
        ++partial_tx_calls;
    for (std::size_t index = 0; index < accepted; ++index)
    {
        const auto byte = static_cast<uint8_t>(data[index]);
        if (byte != 0)
        {
            tx.push_back(byte);
            continue;
        }
        if (tx.empty())
            continue;  // Zero inicial do quadro recupera o enlace após o boot.
        record_packet(tx.data(), tx.size());
        tx.clear();
    }
    now_us += tx_advance_us;
    if (now_us >= stop_us)
        throw Stop{};
    return static_cast<int>(accepted);
}

static void service_event_sources()
{
    if (!auto_sources)
        return;
    if (now_us - last_control_frame_us >= 50000)
    {
        ControlFrame frame{};
        xQueueOverwrite(control_frames, &frame);
        last_control_frame_us = now_us;
    }
    if (now_us - last_telemetry_frame_us >= 40000)
    {
        TelemetryFrame frame{};
        frame.time_us = now_us;
        xQueueOverwrite(telemetry_frames, &frame);
        last_telemetry_frame_us = now_us;
    }
}

template <typename Item>
static void push(QueueHandle_t handle, const Item & item)
{
    assert(xQueueSend(handle, &item, 0) == pdTRUE);
}

template <typename Item>
static bool pop(QueueHandle_t handle, Item & item)
{
    return xQueueReceive(handle, &item, 0) == pdTRUE;
}

static BenchLinkConfig make_config()
{
    BenchLinkConfig configuration;
    configuration.queues.latest_samples = latest_samples;
    configuration.queues.telemetry_frames = telemetry_frames;
    configuration.queues.settings_replies = settings_replies;
    configuration.queues.control_commands = control_commands;
    configuration.queues.control_frames = control_frames;
    configuration.queues.burst_frames = burst_frames;
    configuration.queues.calibration_frames = calibration_frames;
    configuration.queues.calibration_results = calibration_results;
    configuration.atomics.last_heartbeat_us = &last_heartbeat_us;
    configuration.atomics.stop_requested = &stop_requested;
    configuration.atomics.bench_tx_pending = &bench_tx_pending;
    configuration.atomics.balance_save_completed = &balance_save_completed;
    configuration.atomics.balance_save_error = &balance_save_error;
    configuration.atomics.control_work_us = &control_work_us;
    configuration.atomics.control_work_max_us = &control_work_max_us;
    configuration.atomics.foc_work_us = &foc_work_us;
    configuration.atomics.foc_work_max_us = &foc_work_max_us;
    configuration.store = &store;
    configuration.settings = BenchSettings{};
    configuration.settings_key = "settings";
    configuration.alignment_key = "motor_align";
    configuration.control_task_handle = &control_task_handle;
    configuration.acquisition_task_handle = &acquisition_task_handle;
    return configuration;
}

static int run_link(BenchLink & link, int max_steps)
{
    int steps = 0;
    try
    {
        while (steps < max_steps)
        {
            service_event_sources();
            link.process_pending(0);
            ++steps;
        }
    }
    catch (const Stop &)
    {
    }
    return steps;
}

[[maybe_unused]] static bool wait_control_command(BenchLink & link, SettingsCommand & command, int max_steps)
{
    for (int index = 0; index < max_steps; ++index)
    {
        run_link(link, 1);
        if (pop(control_commands, command))
            return true;
    }
    return false;
}

[[maybe_unused]] static bool find_settings_frame(SettingsAction action, uint32_t request_id, SettingsSnapshot & out)
{
    for (const auto & frame : settings_frames)
    {
        if (frame.action == static_cast<uint8_t>(action) && frame.request_id == request_id)
        {
            out = frame;
            return true;
        }
    }
    return false;
}

static void clear_fake_queue(FakeQueue & queue)
{
    queue.items.clear();
}

static void reset_simulation()
{
    now_us = 1000;
    stop_us = 3000000;
    tx_advance_us = 15000;
    tx_fifo_capacity = 0;
    rx.clear();
    tx.clear();
    clear_fake_queue(queue_latest_samples);
    clear_fake_queue(queue_telemetry_frames);
    clear_fake_queue(queue_settings_replies);
    clear_fake_queue(queue_control_commands);
    clear_fake_queue(queue_control_frames);
    clear_fake_queue(queue_burst_frames);
    clear_fake_queue(queue_calibration_frames);
    clear_fake_queue(queue_calibration_results);
    last_heartbeat_us.store(0);
    stop_requested.store(false);
    bench_tx_pending.store(false);
    balance_save_completed.store(0);
    balance_save_error.store(ESP_OK);
    control_work_us.store(0);
    control_work_max_us.store(0);
    foc_work_us.store(0);
    foc_work_max_us.store(0);
    saved_keys.clear();
    saved_data.clear();
    save_result = ESP_OK;
    save_calls = 0;
    fail_on_call = 0;
    tx_calls = 0;
    partial_tx_calls = 0;
    notify_takes = 0;
    rx_reads = 0;
    completed_packets = 0;
    settings_frames.clear();
    angle_frames = 0;
    control_packets = 0;
    get_replies = 0;
    status_frames = 0;
    set_replies = 0;
    save_replies = 0;
    disable_replies = 0;
    burst_frames_tx = 0;
    last_angle_tx_us = 0;
    maximum_angle_gap_us = 0;
    auto_heartbeat_us = 0;
    auto_get = false;
    last_rx_us = -100000;
    auto_sources = false;
    last_control_frame_us = -100000;
    last_telemetry_frame_us = -100000;
}
'''


def write_sdk_headers(folder):
    """Cria os includes do SDK apontando para o fake compartilhado do enlace."""
    for name in SDK_HEADERS:
        header = folder / name
        header.parent.mkdir(parents=True, exist_ok=True)
        header.write_text('#include "bench_link_hal.h"\n', encoding="utf-8")


def compile_program(folder, source):
    """Escreve o harness no diretório temporário e compila com o módulo real."""
    (folder / "harness.cpp").write_text(source, encoding="utf-8")
    write_sdk_headers(folder)
    program = folder / "harness"
    command = [
        "g++",
        "-std=c++17",
        "-O2",
        "-Wall",
        "-Wextra",
        "-Werror",
        f"-I{folder}",
        *[f"-I{ROOT / path}" for path in INCLUDE_PATHS],
        str(folder / "harness.cpp"),
        *[str(ROOT / path) for path in MODULE_SOURCES],
        "-o",
        str(program),
    ]
    result = subprocess.run(command, capture_output=True, text=True)
    return program, result


SCENARIO_STARVATION = r'''
int main()
{
    reset_simulation();
    stop_us = 3000000;
    auto_heartbeat_us = 50000;
    auto_sources = true;
    BenchLinkConfig configuration = make_config();
    BenchLink link(configuration);
    run_link(link, 100000);
    assert(angle_frames >= 10);
    assert(control_packets >= 10);
    assert(get_replies == 1);
    assert(maximum_angle_gap_us <= 250000);
    assert(last_heartbeat_us.load() > now_us - 200000);
    assert(rx_reads < 500);
    assert(completed_packets >= 10);
    assert(status_frames >= 1);
}
'''

SCENARIO_PARTIAL = r'''
int main()
{
    reset_simulation();
    stop_us = 60000000;
    tx_fifo_capacity = 7;
    auto_heartbeat_us = 50000;
    BenchLinkConfig configuration = make_config();
    BenchLink link(configuration);
    push(burst_frames, BurstTelemetry{});
    append_command(SettingsAction::GET, 5);
    run_link(link, 400);
    for (int index = 0; index < 20 && bench_tx_pending.load(); ++index)
        run_link(link, 1);
    assert(tx_calls > static_cast<int>(completed_packets));
    assert(partial_tx_calls > 0);
    assert(notify_takes > 0);
    assert(get_replies >= 1);
    assert(burst_frames_tx == 1);
    assert(completed_packets >= 2);
    assert(last_heartbeat_us.load() > 0);
    assert(!bench_tx_pending.load());
}
'''

SCENARIO_DISABLE = r'''
int main()
{
    reset_simulation();
    stop_us = 60000000;
    BenchLinkConfig configuration = make_config();
    BenchLink link(configuration);
    BenchSettings changed = configuration.settings;
    changed.telemetry_period_ms = 7;
    append_settings_command(1, changed);
    append_command(SettingsAction::DISABLE, 2);
    append_settings_command(3, changed);
    run_link(link, 60);

    SettingsCommand command;
    assert(pop(control_commands, command));
    assert(command.action == SettingsAction::SET && command.request_id == 1);
    assert(pop(control_commands, command));
    assert(command.action == SettingsAction::DISABLE && command.request_id == 2);
    assert(!pop(control_commands, command));
    // A parada é sinalizada assim que o comando é lido, mesmo com pedido pendente.
    assert(stop_requested.load());

    SettingsSnapshot snapshot{};
    assert(find_settings_frame(SettingsAction::SET, 3, snapshot));
    assert(snapshot.status == 1);  // BUSY: o pedido 1 ainda não foi confirmado.
    // O DISABLE não é recusado pelo pedido pendente; a confirmação vem do controle.
    assert(!find_settings_frame(SettingsAction::DISABLE, 2, snapshot));
}
'''

SCENARIO_CALIBRATION = r'''
int main()
{
    reset_simulation();
    stop_us = 60000000;
    BenchLinkConfig configuration = make_config();
    BenchLink link(configuration);
    SettingsSnapshot snapshot{};

    BenchSettings calibrated = configuration.settings;
    calibrated.pendulum_min_mv = 358;
    calibrated.pendulum_max_mv = 2993;
    SettingsReply reply{0, calibrated, true, SettingsAction::SET};
    reply.calibration = true;
    push(settings_replies, reply);
    run_link(link, 30);

    // Calibração aplica na RAM e não grava na NVS: so o comando SAVE grava.
    assert(saved_keys.empty());
    EncoderCalibrationResult result{};
    assert(pop(calibration_results, result));
    assert(result.error == ESP_OK);
    assert(find_settings_frame(SettingsAction::STATUS, 0, snapshot));
    assert(snapshot.status == 0);
    assert(snapshot.settings.values[11] == 358);
    assert(snapshot.settings.values[12] == 2993);
    return 0;
}
'''

SCENARIO_SAVE = r'''
int main()
{
    reset_simulation();
    stop_us = 60000000;
    BenchLinkConfig configuration = make_config();
    BenchLink link(configuration);
    SettingsSnapshot snapshot{};

    // GET informa o conjunto ativo e não grava nada.
    append_command(SettingsAction::GET, 40);
    run_link(link, 30);
    assert(find_settings_frame(SettingsAction::GET, 40, snapshot));
    assert(snapshot.status == 0);
    assert(saved_keys.empty());

    // SET aplica na aquisição e confirma o conjunto; não é persistência.
    BenchSettings changed = configuration.settings;
    changed.telemetry_period_ms = 7;
    append_settings_command(41, changed);
    SettingsCommand command;
    assert(wait_control_command(link, command, 40));
    assert(command.action == SettingsAction::SET && command.request_id == 41);
    push(settings_replies, SettingsReply{41, changed, true, SettingsAction::SET});
    run_link(link, 40);
    assert(find_settings_frame(SettingsAction::SET, 41, snapshot));
    assert(snapshot.status == 0);
    assert(snapshot.settings.values[16] == 7);
    assert(saved_keys.empty());

    // O GET seguinte informa o conjunto ativo já aplicado.
    append_command(SettingsAction::GET, 42);
    run_link(link, 40);
    assert(find_settings_frame(SettingsAction::GET, 42, snapshot));
    assert(snapshot.settings.values[16] == 7);
    assert(saved_keys.empty());

    // SAVE com commit válido grava alinhamento, referência e ajustes, nesta ordem.
    append_command(SettingsAction::SAVE, 43);
    assert(wait_control_command(link, command, 60));
    assert(command.action == SettingsAction::SAVE && command.request_id == 43);
    SettingsReply save{43, changed, true, SettingsAction::SAVE};
    save.alignment.valid = 1;
    save.alignment.pole_pairs = 7;
    save.balance = {1, 1234, 500};
    save.balance_generation = 9;
    push(settings_replies, save);
    run_link(link, 60);
    assert(find_settings_frame(SettingsAction::SAVE, 43, snapshot));
    assert(snapshot.status == 0);
    assert(saved_keys.size() == 3);
    assert(saved_keys[0] == "motor_align");
    assert(saved_keys[1] == "balance_adc");
    assert(saved_keys[2] == "settings");
    assert(balance_save_completed.load() == 9);
    assert(balance_save_error.load() == ESP_OK);

    // SAVE com erro no commit dos ajustes responde REJECTED e mantém a ordem.
    saved_keys.clear();
    save_calls = 0;
    fail_on_call = 3;
    append_command(SettingsAction::SAVE, 44);
    assert(wait_control_command(link, command, 60));
    SettingsReply failed{44, changed, true, SettingsAction::SAVE};
    failed.alignment.valid = 1;
    failed.balance = {1, 1234, 500};
    failed.balance_generation = 10;
    push(settings_replies, failed);
    run_link(link, 60);
    assert(find_settings_frame(SettingsAction::SAVE, 44, snapshot));
    assert(snapshot.status == 3);  // REJECTED: o commit dos ajustes falhou.
    assert(saved_keys.size() == 3);
    assert(saved_keys[0] == "motor_align");
    assert(saved_keys[1] == "balance_adc");
    assert(saved_keys[2] == "settings");
    assert(balance_save_completed.load() == 10);
    assert(balance_save_error.load() == ESP_ERR_NVS_INVALID_LENGTH);

    // ACK atrasado: o pedido pendente recusa o GET com BUSY e depois confirma.
    BenchSettings delayed = configuration.settings;
    delayed.telemetry_period_ms = 9;
    append_settings_command(50, delayed);
    assert(wait_control_command(link, command, 60));
    assert(command.request_id == 50);
    append_command(SettingsAction::GET, 51);
    run_link(link, 20);
    assert(find_settings_frame(SettingsAction::GET, 51, snapshot));
    assert(snapshot.status == 1);  // BUSY enquanto o SET não foi confirmado.
    push(settings_replies, SettingsReply{50, delayed, true, SettingsAction::SET});
    run_link(link, 20);
    assert(find_settings_frame(SettingsAction::SET, 50, snapshot));
    assert(snapshot.status == 0);
    append_command(SettingsAction::GET, 52);
    run_link(link, 20);
    assert(find_settings_frame(SettingsAction::GET, 52, snapshot));
    assert(snapshot.settings.values[16] == 9);
    // Só a confirmação de gravação informa persistência; SET/GET não gravam.
    assert(saved_keys.size() == 3);
}
'''


class BenchLinkTests(unittest.TestCase):
    def test_harness_compiles_the_production_module_without_slicing_main(self):
        self.assertIn("src/telemetry/bench_link.cpp", MODULE_SOURCES)
        self.assertNotIn("main.cpp", HARNESS)
        self.assertNotIn("bench_link" + "_source", HARNESS)

    def run_scenario(self, scenario):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            program, compiled = compile_program(folder, HARNESS + scenario)
            self.assertEqual(compiled.returncode, 0, compiled.stderr)
            result = subprocess.run([str(program)], capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stderr)

    def test_heartbeats_and_control_diagnostics_cannot_starve_angles(self):
        self.run_scenario(SCENARIO_STARVATION)

    def test_partial_transmission_resumes_without_blocking(self):
        self.run_scenario(SCENARIO_PARTIAL)

    def test_disable_is_queued_ahead_of_a_pending_request(self):
        self.run_scenario(SCENARIO_DISABLE)

    def test_save_set_get_ack_and_commit_errors(self):
        self.run_scenario(SCENARIO_SAVE)

    def test_calibration_applies_without_writing_the_nvs(self):
        self.run_scenario(SCENARIO_CALIBRATION)


if __name__ == "__main__":
    unittest.main()
