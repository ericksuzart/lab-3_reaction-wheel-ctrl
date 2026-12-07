"""Agendamento da rajada com relógio controlado: 2 kHz nos ticks de 500 e 100 us.

O harness compila BurstCapture com uma fila de 16 posições simulada.
Cada cenário avança o relógio pela própria passagem do teste.
"""

from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]

HARNESS = r'''
#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "telemetry/burst_capture.h"
#include "telemetry/serial_protocol.h"

// A fila real tem 16 posições; o fake usa o mesmo contrato.
constexpr std::size_t fake_queue_capacity = 16;
static QueueHandle_t burst_frames = reinterpret_cast<void *>(1);
static std::array<BurstTelemetry, fake_queue_capacity> queued_frames{};
static std::size_t queued_count = 0;
static std::vector<BurstTelemetry> delivered;
static std::vector<int> send_waits;

int xQueueSend(QueueHandle_t queue, const void * item, int wait_ticks)
{
    assert(queue == burst_frames);
    send_waits.push_back(wait_ticks);
    if (queued_count >= fake_queue_capacity)
        return 0;
    queued_frames[queued_count++] = *static_cast<const BurstTelemetry *>(item);
    return pdTRUE;
}

int xQueueReset(QueueHandle_t queue)
{
    assert(queue == burst_frames);
    queued_count = 0;
    return pdTRUE;
}

static std::atomic<uint32_t> burst_dropped{0};
constexpr int64_t burst_duration_us = 2000000;

static void capture_tick(BurstCapture & capture, int64_t now_us)
{
    if (capture.capture_due(now_us))
        capture.publish(burst_frames, burst_dropped, now_us, 0.002F, 0.0F, 0.0F);
}
'''

SIMULATION = r'''
static void flush_queue()
{
    for (std::size_t index = 0; index < queued_count; ++index)
        delivered.push_back(queued_frames[index]);
    queued_count = 0;
}

// Executa a janela de 2 s com um tick fixo, drenando a fila simulada a cada
// passagem. Devolve quantas amostras saíram.
static std::size_t run_window(int64_t tick_us)
{
    BurstCapture capture;
    delivered.clear();
    queued_count = 0;
    send_waits.clear();
    capture.start(burst_frames, 0);
    for (int64_t now_us = 0; now_us < burst_duration_us; now_us += tick_us)
    {
        capture_tick(capture, now_us);
        flush_queue();
    }
    capture_tick(capture, burst_duration_us);  // janela fechada: nada publica
    flush_queue();
    return delivered.size();
}
'''

MAIN = r'''
int main()
{
    static_assert(BYTES_LENGTH_BURST_TELEMETRY == 18, "payload BurstTelemetry");
    static_assert(fake_queue_capacity == BurstCapture::queue_depth);

    // Perfis de tick do FOC: 500 us (padrao) e 100 us. A rajada e independente.
    for (const int64_t tick_us : {500, 100})
    {
        const std::size_t count = run_window(tick_us);
        assert(count == 4000);
        assert(delivered.front().sequence == 1);
        assert(delivered.back().sequence == 4000);
        const int64_t span_us = static_cast<int64_t>(delivered.back().time_us) -
                                static_cast<int64_t>(delivered.front().time_us);
        assert(span_us == 1999500);  // 3999 intervalos de 500 us
        long long total_bytes = 0;
        for (const auto & frame : delivered)
        {
            const auto packet = encode_burst(frame);
            assert(packet.length == 26);
            total_bytes += static_cast<long long>(packet.length);
        }
        assert(total_bytes == 4000 * 26);
        assert(total_bytes / 2 == 52000);  // 52.000 B/s na janela de 2 s
        for (const int wait_ticks : send_waits)
            assert(wait_ticks == 0);  // enfileira sem esperar a UART
        std::printf("tick %lld us: %zu amostras, %lld B, %lld B/s, seq %u..%u, "
                    "span %lld us\n",
                    static_cast<long long>(tick_us), count, total_bytes, total_bytes / 2,
                    delivered.front().sequence, delivered.back().sequence,
                    static_cast<long long>(span_us));
    }

    // Atraso: uma passagem atrasada publica uma unica amostra real, avanca o
    // prazo para o proximo item da grade e expoe os perdidos na sequencia.
    {
        BurstCapture capture;
        delivered.clear();
        queued_count = 0;
        capture.start(burst_frames, 0);
        capture_tick(capture, 0);
        flush_queue();
        assert(delivered.size() == 1 && delivered.front().sequence == 1);
        capture_tick(capture, 2600);  // tick de 500 us chegou com 2100 us de atraso
        assert(delivered.size() == 1);
        assert(queued_count == 1);  // no maximo uma amostra por passagem
        flush_queue();
        assert(delivered.size() == 2);
        assert(delivered.back().sequence == 6);  // 1 amostra + 4 prazos perdidos
        assert(delivered.back().time_us == 2600u);
        capture_tick(capture, 2900);
        assert(queued_count == 0);
        capture_tick(capture, 3000);
        assert(queued_count == 1);
        flush_queue();
        assert(delivered.back().sequence == 7);
        assert(delivered.back().time_us == 3000u);
    }

    // Fila cheia: o envio nao espera, o descarte e contado e a sequencia segue
    // avancando, entao a lacuna aparece no que foi recebido.
    {
        BurstCapture capture;
        delivered.clear();
        queued_count = 0;
        burst_dropped.store(0);
        capture.start(burst_frames, 0);
        for (int64_t now_us = 0; now_us < 20000; now_us += 500)
            capture_tick(capture, now_us);
        assert(queued_count == 16);
        assert(burst_dropped.load() == 24);
        flush_queue();
        assert(delivered.size() == 16 && delivered.back().sequence == 16);
        capture_tick(capture, 20000);
        flush_queue();
        assert(delivered.size() == 17);
        assert(delivered.back().sequence == 41);  // lacuna 17..40
        assert(delivered.back().time_us == 20000u);
    }

    // Nova rajada apos uma anterior: zera sequencia e descarta a fila antiga,
    // mesmo que a janela anterior ainda estivesse aberta.
    {
        BurstCapture capture;
        delivered.clear();
        queued_count = 0;
        capture.start(burst_frames, 0);
        for (int64_t now_us = 0; now_us < 1500; now_us += 500)
            capture_tick(capture, now_us);
        assert(queued_count == 3);
        capture.start(burst_frames, 4000);
        assert(queued_count == 0);
        delivered.clear();
        for (int64_t now_us = 4000; now_us < 2004000; now_us += 100)
        {
            capture_tick(capture, now_us);
            flush_queue();
        }
        assert(delivered.size() == 4000);
        assert(delivered.front().sequence == 1);
        assert(delivered.back().sequence == 4000);
        assert(delivered.front().time_us == 4000u);
        assert(delivered.back().time_us == 2003500u);
        std::printf("nova rajada: %zu amostras, seq %u..%u, t %u..%u us\n",
                    delivered.size(), delivered.front().sequence, delivered.back().sequence,
                    delivered.front().time_us, delivered.back().time_us);
    }

    // Saturacao dos campos de 32 bits preserva INT32_MAX e INT32_MIN exatos.
    {
        BurstCapture capture;
        delivered.clear();
        queued_count = 0;
        capture.start(burst_frames, 0);
        capture.publish(burst_frames, burst_dropped, 0, 1e9F, 1e9F, -1e9F);
        capture.publish(burst_frames, burst_dropped, 500, -1e9F, -1e9F, 1e9F);
        flush_queue();
        assert(delivered.size() == 2);
        assert(delivered[0].current_q_ma == 32767);
        assert(delivered[0].speed_mrad_s == INT32_MAX);
        assert(delivered[0].torque_unm == INT32_MIN);
        assert(delivered[1].current_q_ma == -32768);
        assert(delivered[1].speed_mrad_s == INT32_MIN);
        assert(delivered[1].torque_unm == INT32_MAX);
    }

    return 0;
}
'''


class BurstScheduleTests(unittest.TestCase):
    def run_cpp(self, code):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            for name in ("esp_err.h", "freertos/FreeRTOS.h", "freertos/queue.h"):
                path = folder / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text('#include "bench_link_hal.h"\n')
            source = folder / "test.cpp"
            source.write_text(code)
            program = folder / "test"
            result = subprocess.run(
                [
                    "g++",
                    "-std=c++17",
                    "-O2",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    f"-I{folder}",
                    f"-I{ROOT / 'tests/fakes'}",
                    f"-I{ROOT / 'src'}",
                    f"-I{ROOT / 'include'}",
                    str(source),
                    str(ROOT / "src/telemetry/burst_capture.cpp"),
                    str(ROOT / "src/telemetry/serial_protocol.cpp"),
                    str(ROOT / "src/telemetry/serial_commands.cpp"),
                    str(ROOT / "src/config/bench_settings.cpp"),
                    str(ROOT / "src/config/encoder_settings.cpp"),
                    str(ROOT / "src/telemetry/generated/telemetry_bp.c"),
                    str(ROOT / "src/filters/low_pass_filter.cpp"),
                    "-o",
                    str(program),
                ],
                capture_output=True,
                text=True,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            result = subprocess.run([str(program)], capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stderr)

    def test_two_tick_profiles_delay_full_queue_and_restart(self):
        self.run_cpp(HARNESS + SIMULATION + MAIN)


if __name__ == "__main__":
    unittest.main()
