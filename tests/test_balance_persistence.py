"""Persistência real da referência: ponte desligada, registro isolado e erro NVS.

O módulo do enlace é compilado de verdade: a resposta SAVE_BALANCE entra pela
fila falsa e o armazenamento registra a chave e os bytes gravados.
"""

from pathlib import Path
import subprocess
import tempfile
import unittest

from test_bench_link import HARNESS, compile_program, write_sdk_headers


ROOT = Path(__file__).resolve().parents[1]
BALANCE_SCENARIO = r'''
int main()
{
    for (int mode = 0; mode < 2; ++mode)
    {
        for (int failure = 0; failure < 2; ++failure)
        {
            reset_simulation();
            stop_us = 60000000;
            save_result = failure == 0 ? ESP_OK : ESP_ERR_NVS_INVALID_LENGTH;
            SettingsReply reply{0, {}, true, SettingsAction::SAVE_BALANCE};
            reply.settings.read_mode = static_cast<ReadMode>(mode);
            reply.balance = {1, 123, 500};
            reply.balance_generation = 37;
            push(settings_replies, reply);
            BenchLinkConfig configuration = make_config();
            BenchLink link(configuration);
            run_link(link, 40);
            assert(saved_keys.size() == 1);
            assert(saved_keys[0] == balance_key(reply.settings.read_mode));
            assert(saved_data.size() == sizeof(BalanceCalibration));
            assert(std::memcmp(saved_data.data(), &reply.balance, sizeof(reply.balance)) == 0);
            assert(balance_save_completed.load() == 37);
            assert(balance_save_error.load() ==
                   (failure == 0 ? ESP_OK : ESP_ERR_NVS_INVALID_LENGTH));
        }
    }
}
'''


class BalancePersistenceTests(unittest.TestCase):
    def test_serial_writer_saves_only_balance_key_and_reports_nvs_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            program, compiled = compile_program(folder, HARNESS + BALANCE_SCENARIO)
            self.assertEqual(compiled.returncode, 0, compiled.stderr)
            result = subprocess.run([str(program)], capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stderr)

    def test_control_queues_reference_only_after_bridge_is_off(self):
        source = (ROOT / "src/control/control_loop.cpp").read_text(encoding="utf-8")
        start = source.index(
            "    const auto learned_balance = controller.get_balance_calibration();"
        )
        block = source[start : source.index("    if (now_us >= next_telemetry_us)", start)]
        header = (
            r"""
#include <cassert>
#include <vector>
#include "control/balance_calibration.h"
#include "control/control_sample.h"
#include "motor/motor_alignment.h"
#include "telemetry/bench_link.h"
#include "telemetry/serial_commands.h"
#include "telemetry/serial_protocol.h"

static std::vector<SettingsReply> queued;
static bool queue_available=true;
int xQueueSend(void *,const void *p,int) {
 if (!queue_available) return 0;
 queued.push_back(*static_cast<const SettingsReply *>(p)); return 1;
}
struct FakeController { BalanceCalibration get_balance_calibration() const { return {1,42,500}; } };
struct FakeMotor {
 bool enabled=true, calibrating=false;
 int level=1;
 bool is_enabled() const { return enabled; }
 bool is_calibrating() const { return calibrating; }
 MotorDriveDiagnostic get_drive_diagnostic() const { MotorDriveDiagnostic d; d.enable_level=level; return d; }
};
int main() {
 FakeController controller; FakeMotor motor;
 BenchSettings settings; BalanceCalibration saved_balance[2];
   BalanceCalibration submitted_balance;
   unsigned submitted_balance_mode=0;
   uint32_t balance_generation=0, balance_pending_generation=0;
   bool balance_save_requested=false;
 bool motor_was_active=true;
 struct { BenchLinkQueues queues; } channels;
 auto run=[&]() {
"""
            + block
            + r"""
 };
 run(); assert(queued.empty() && !balance_save_requested);
 motor.enabled=false;
 run(); assert(queued.empty() && balance_save_requested);
 motor_was_active=false; motor.level=0; queue_available=false;
 run(); assert(queued.empty() && balance_save_requested && balance_pending_generation==0);
 queue_available=true;
 run(); assert(queued.size()==1 && !balance_save_requested && balance_pending_generation==1);
 assert(queued[0].action==SettingsAction::SAVE_BALANCE && submitted_balance.reference_mdeg==500);
 assert(submitted_balance_mode==0 && balance_generation==1);
 run(); assert(queued.size()==1);
}
"""
        )
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            write_sdk_headers(folder)
            source_path = folder / "test.cpp"
            source_path.write_text(header, encoding="utf-8")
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
                    str(source_path),
                    "-o",
                    str(program),
                ],
                capture_output=True,
                text=True,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            result = subprocess.run([str(program)], capture_output=True, text=True, timeout=5)
            self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
