"""Executa a task serial real com heartbeat e diagnósticos concorrentes."""

from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
HARNESS = r'''
#include <algorithm>
#include <atomic>
#include <cassert>
#include <cstring>
#include <deque>
#include <vector>
#include "telemetry/serial_protocol.h"
#include "motor/motor_alignment.h"

using uart_port_t = int;
constexpr int CONFIG_ESP_CONSOLE_UART_NUM = 0;
constexpr int portMAX_DELAY = -1;
#define pdMS_TO_TICKS(ms) (ms)
#define ESP_ERROR_CHECK(error) assert((error) == ESP_OK)
struct Stop {};
static int64_t now_us = 1000, last_control_us = -100000, last_angle_us = -100000;
static int64_t last_rx_us = -100000, last_angle_tx_us = 0, maximum_angle_gap_us = 0;
static int angle_frames = 0, control_packets = 0, get_replies = 0, rx_reads = 0;
static bool sent_get = false;
static std::deque<uint8_t> rx;
static std::vector<uint8_t> tx;
static BenchSettings initial_settings;
static QueueHandle_t settings_replies = reinterpret_cast<void *>(1);
static QueueHandle_t control_frames = reinterpret_cast<void *>(2);
static QueueHandle_t telemetry_frames = reinterpret_cast<void *>(3);
static QueueHandle_t latest_samples = reinterpret_cast<void *>(4);
static QueueHandle_t burst_frames = reinterpret_cast<void *>(6);
static QueueHandle_t control_commands = reinterpret_cast<void *>(5);
static std::atomic<int64_t> last_heartbeat_us{0};
static std::atomic<bool> stop_requested{false}, bench_tx_pending{false};
static void *control_task_handle = nullptr, *acquisition_task_handle = nullptr;
static const char *settings_key = "test";
static const char *alignment_key = "motor_align_v1";
static std::atomic<uint32_t> balance_save_completed{0};
static std::atomic<esp_err_t> balance_save_error{ESP_OK};
// Durações publicadas no diagnóstico do sistema pela task de controle.
static std::atomic<uint32_t> control_work_us{0}, control_work_max_us{0};
static std::atomic<uint32_t> foc_work_us{0}, foc_work_max_us{0};
static const char * balance_key(ReadMode mode) {
    return mode == ReadMode::ANALOG ? "balance_adc_v1" : "balance_i2c_v1";
}

struct Storage { int save_blob(const char *, const void *, size_t) { return ESP_OK; } };
static Storage nvs_manager;
int64_t esp_timer_get_time() { return now_us; }
static int esp_reset_reason() { return 0; }
static int esp_rom_get_reset_reason(int) { return 0; }
static uint32_t esp_get_free_heap_size() { return 10000; }
static uint32_t esp_get_minimum_free_heap_size() { return 9000; }
static uint32_t uxTaskGetStackHighWaterMark(void *) { return 1000; }
static int ulTaskNotifyTake(int, int) { now_us += 1000; return 1; }
static int xQueueSend(QueueHandle_t, const void *, int) { return pdTRUE; }
int xQueuePeek(QueueHandle_t, void *out, int) { *static_cast<EncoderSamples *>(out) = {}; return pdTRUE; }
static int xQueueReceive(QueueHandle_t queue, void *out, int wait_ms) {
    if (queue == control_frames && now_us - last_control_us >= 50000) {
        *static_cast<ControlFrame *>(out) = {};
        last_control_us = now_us;
        return pdTRUE;
    }
    if (queue == telemetry_frames && now_us - last_angle_us >= 40000) {
        auto &frame = *static_cast<TelemetryFrame *>(out);
        frame = {};
        frame.time_us = now_us;
        last_angle_us = now_us;
        return pdTRUE;
    }
    if (wait_ms > 0) now_us += wait_ms * 1000;
    return 0;
}
static void append_command(uint8_t action, uint32_t request) {
    BenchCommand message{};
    message.action = action;
    message.request_id = request;
    uint8_t bytes[BYTES_LENGTH_BENCH_COMMAND]{};
    EncodeBenchCommand(&message, bytes);
    const auto packet = frame_message(MSG_COMMAND, bytes, sizeof(bytes));
    rx.insert(rx.end(), packet.data, packet.data + packet.length);
}
static int uart_read_bytes(int, void *out, size_t capacity, int) {
    ++rx_reads;
    if (rx.empty() && now_us - last_rx_us >= 50000) {
        append_command(7, 0);
        if (!sent_get) { append_command(0, 42); sent_get = true; }
        last_rx_us = now_us;
    }
    const auto size = std::min(capacity, rx.size());
    for (size_t i = 0; i < size; ++i) { static_cast<uint8_t *>(out)[i] = rx.front(); rx.pop_front(); }
    return static_cast<int>(size);
}
static int uart_tx_chars(int, const char *data, size_t size) {
    for (size_t i = 0; i < size; ++i) {
        const auto byte = static_cast<uint8_t>(data[i]);
        if (byte) tx.push_back(byte);
        else if (!tx.empty()) {
            uint8_t payload[serial_packet_capacity]{};
            const auto length = unframe_message(tx.data(), tx.size(), payload);
            assert(length);
            if (payload[3] == MSG_TELEMETRY) {
                ++angle_frames;
                if (last_angle_tx_us) maximum_angle_gap_us = std::max(maximum_angle_gap_us, now_us - last_angle_tx_us);
                last_angle_tx_us = now_us;
            }
            if (payload[3] == MSG_CONTROL) ++control_packets;
            if (payload[3] == MSG_SETTINGS) {
                SettingsSnapshot snapshot{};
                DecodeSettingsSnapshot(&snapshot, payload + 4);
                if (snapshot.action == 0 && snapshot.request_id == 42) ++get_replies;
            }
            tx.clear();
        }
    }
    // Lote de diagnósticos demora mais que os 50 ms entre publicações do controle.
    now_us += 15000;
    if (now_us >= 3000000) throw Stop{};
    return static_cast<int>(size);
}
'''


class BenchLinkTests(unittest.TestCase):
    def test_heartbeats_and_control_diagnostics_cannot_starve_angles(self):
        source = (ROOT / "src/main.cpp").read_text()
        reply = source[source.index("struct SettingsReply"):source.index("static BenchSettings load_settings()")]
        task = source[source.index("static void bench_link_task"):source.index('extern "C" void app_main')]
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / "esp_err.h").write_text('#include "esp_idf.h"\n')
            (folder / "task.cpp").write_text(HARNESS + reply + task + r'''
int main() {
    try { bench_link_task(nullptr); } catch (const Stop &) {}
    assert(angle_frames >= 10);
    assert(control_packets >= 10);
    assert(get_replies == 1);
    assert(maximum_angle_gap_us <= 250000);
    assert(last_heartbeat_us.load() > now_us - 200000);
    assert(rx_reads < 500);
}
''')
            program = folder / "task"
            compiled = subprocess.run([
                "g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                f"-I{folder}", f"-I{ROOT / 'tests/fakes'}", f"-I{ROOT / 'src'}",
                str(folder / "task.cpp"), str(ROOT / "src/telemetry/serial_protocol.cpp"),
                str(ROOT / "src/telemetry/generated/telemetry_bp.c"),
                str(ROOT / "src/filters/low_pass_filter.cpp"), "-o", str(program),
            ], check=False, capture_output=True, text=True)
            self.assertEqual(compiled.returncode, 0, compiled.stderr)
            result = subprocess.run([str(program)], capture_output=True, text=True, timeout=5)
            self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
