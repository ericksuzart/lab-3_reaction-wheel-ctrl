"""Persistência real da referência: ponte desligada, registro isolado e erro NVS."""

from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tests"))
from test_bench_link import HARNESS


class BalancePersistenceTests(unittest.TestCase):
    def run_cpp(self, code):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / "esp_err.h").write_text('#include "esp_idf.h"\n')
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
                    str(source),
                    str(ROOT / "src/telemetry/serial_protocol.cpp"),
                    str(ROOT / "src/telemetry/generated/telemetry_bp.c"),
                    str(ROOT / "src/filters/low_pass_filter.cpp"),
                    "-o",
                    str(program),
                ],
                capture_output=True,
                text=True,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            result = subprocess.run([str(program)], capture_output=True, text=True, timeout=5)
            self.assertEqual(result.returncode, 0, result.stderr)

    def test_serial_writer_saves_only_balance_key_and_reports_nvs_failure(self):
        source = (ROOT / "src/main.cpp").read_text()
        reply = source[
            source.index("struct SettingsReply") : source.index(
                "static BenchSettings load_settings()"
            )
        ]
        task = source[
            source.index("static void bench_link_task") : source.index('extern "C" void app_main')
        ]
        harness = HARNESS.replace(
            "struct Storage { int save_blob(const char *, const void *, size_t) { return ESP_OK; } };",
            r"""
static std::vector<std::string> saved_keys;
static std::vector<uint8_t> saved_data, queued_reply;
static int save_result = 0;
struct Storage {
 int save_blob(const char *key, const void *data, size_t size) {
   saved_keys.emplace_back(key);
   const auto *bytes=static_cast<const uint8_t *>(data);
   saved_data.assign(bytes,bytes+size);
   return save_result;
 }
};""",
        )
        harness = harness.replace(
            "static int xQueueReceive(QueueHandle_t queue, void *out, int wait_ms) {",
            r"""
static int xQueueReceive(QueueHandle_t queue, void *out, int wait_ms) {
 if (queue == settings_replies && !queued_reply.empty()) {
   std::memcpy(out,queued_reply.data(),queued_reply.size()); queued_reply.clear(); return pdTRUE;
 }
""",
        )
        for mode in (0, 1):
            for failure in (0, -1):
                with self.subTest(mode=mode, failure=failure):
                    main = r"""
int main() {
 SettingsReply r{0,{},true,SettingsAction::SAVE_BALANCE};
 r.settings.read_mode=static_cast<ReadMode>(MODE);
 r.balance={1,123,500}; r.balance_generation=37;
 queued_reply.resize(sizeof(r)); std::memcpy(queued_reply.data(),&r,sizeof(r));
 save_result=FAILURE;
 try { bench_link_task(nullptr); } catch (const Stop &) {}
 assert(saved_keys.size()==1);
 assert(saved_keys[0]==balance_key(r.settings.read_mode));
 assert(saved_data.size()==sizeof(BalanceCalibration));
 assert(std::memcmp(saved_data.data(),&r.balance,sizeof(r.balance))==0);
 assert(balance_save_completed.load()==37 && balance_save_error.load()==FAILURE);
}
""".replace("MODE", str(mode)).replace("FAILURE", str(failure))
                    self.run_cpp(
                        "#include <cstring>\n#include <string>\n" + harness + reply + task + main
                    )

    def test_control_queues_reference_only_after_bridge_is_off(self):
        source = (ROOT / "src/main.cpp").read_text()
        start = source.index(
            "        const auto learned_balance = controller.get_balance_calibration();"
        )
        block = source[start : source.index("        if (now_us >= next_telemetry_us)", start)]
        reply = source[
            source.index("struct SettingsReply") : source.index(
                "static BenchSettings load_settings()"
            )
        ]
        header = (
            r"""
#include <cassert>
#include <vector>
#include "control/control_sample.h"
#include "motor/motor_alignment.h"
#include "telemetry/serial_protocol.h"
"""
            + reply
            + r"""
static std::vector<SettingsReply> queued;
static bool queue_available=true;
static int xQueueSend(void *,const void *p,int) {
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
 FakeController controller; FakeMotor motor_driver;
 BenchSettings settings; BalanceCalibration saved_balance[2], submitted_balance;
 unsigned submitted_balance_mode=0;
 bool motor_was_active=true, balance_save_requested=false;
 uint32_t balance_pending_generation=0,balance_generation=0;
 void *settings_replies=nullptr;
 auto run=[&]() {
"""
            + block
            + r"""
 };
 run(); assert(queued.empty() && !balance_save_requested);
 motor_driver.enabled=false;
 run(); assert(queued.empty() && balance_save_requested);
 motor_was_active=false; motor_driver.level=0; queue_available=false;
 run(); assert(queued.empty() && balance_save_requested && balance_pending_generation==0);
 queue_available=true;
 run(); assert(queued.size()==1 && !balance_save_requested && balance_pending_generation==1);
 assert(queued[0].action==SettingsAction::SAVE_BALANCE && submitted_balance.reference_mdeg==500);
 assert(submitted_balance_mode==0 && balance_generation==1);
 run(); assert(queued.size()==1);
}
"""
        )
        self.run_cpp(header)


if __name__ == "__main__":
    unittest.main()
