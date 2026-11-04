"""Reproduz interrupções de erro ao reconectar um periférico I2C ainda travado."""

import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
PACKAGES = Path.home() / ".platformio/packages"
SDK = Path(os.environ.get("IDF_PATH", PACKAGES / "framework-espidf"))
CMAKE = shutil.which("cmake") or str(PACKAGES / "tool-cmake/bin/cmake")

HAL = r'''
#include <cstdint>
#include <initializer_list>
#include <stdexcept>
#define SOC_I2C_SUPPORT_HW_FSM_RST 0
#define I2C_RCC_ATOMIC() if (true)
#define I2C_CLOCK_SRC_ATOMIC() if (true)
using esp_err_t = int;
using i2c_hal_timing_config_t = int;
constexpr int ESP_OK = 0;
constexpr int I2C_LL_INTR_MASK = 0xffff;
struct Device { bool stuck = true; bool interrupts = true; int timing = 11; uint8_t filter = 7; int clock = 3; };
static Device device;
struct i2c_hal_context_t { Device *dev; };
struct Base { i2c_hal_context_t hal{&device}; int port_num = 0; int clk_src = 3; };
struct Master { Base *base; };
using i2c_master_bus_handle_t = Master *;
static int clear_error = ESP_OK;
static bool cleared = false;
static void i2c_hal_get_timing_config(i2c_hal_context_t *hal, int *out) { *out = hal->dev->timing; }
static void i2c_ll_master_get_filter(Device *dev, uint8_t *out) { *out = dev->filter; }
static void i2c_ll_reset_register(int) { device.stuck = false; device.timing = device.filter = 0; }
static void i2c_hal_master_init(i2c_hal_context_t *) {}
static void i2c_ll_set_source_clk(Device *dev, int clock) { dev->clock = clock; }
static void i2c_ll_enable_fifo_mode(Device *, bool) {}
static void i2c_ll_disable_intr_mask(Device *dev, int) { dev->interrupts = false; }
static void i2c_ll_clear_intr_mask(Device *, int) {}
static void i2c_hal_set_timing_config(i2c_hal_context_t *hal, int *timing) { hal->dev->timing = *timing; }
static void i2c_ll_master_set_filter(Device *dev, uint8_t filter) { dev->filter = filter; }
static int s_i2c_master_clear_bus(Base *base) {
    if (base->hal.dev->stuck || base->hal.dev->interrupts)
        throw std::runtime_error("Reconexão dispara interrupções e impede a task de continuar");
    cleared = true;
    return clear_error;
}
'''

MAIN = r'''
int main() {
    Base base;
    Master master{&base};
    try {
        for (const bool clear : {false, true}) {
            for (const int error : {0, -1}) {
                device = {};
                cleared = false;
                clear_error = error;
                const int result = s_i2c_hw_fsm_reset(&master, clear);
                if (device.interrupts || device.stuck || device.timing != 11 || device.filter != 7 ||
                    device.clock != 3 || cleared != clear || result != (clear ? error : 0))
                    return 3;
            }
        }
    } catch (const std::runtime_error &) {
        return 2;
    }
}
'''

ISR_HAL = r'''
#include <cassert>
#include <cstdint>
using BaseType_t = int;
using portBASE_TYPE = int;
constexpr int pdFALSE = 0, pdTRUE = 1;
constexpr uint32_t I2C_LL_INTR_NACK = 1, I2C_LL_INTR_TIMEOUT = 2, I2C_LL_INTR_ARBITRATION = 4;
constexpr uint32_t I2C_LL_INTR_MST_COMPLETE = 8, I2C_LL_INTR_END_DETECT = 16;
constexpr uint32_t I2C_LL_MASTER_EVENT_INTR = 31;
enum { I2C_STATUS_IDLE, I2C_STATUS_ACK_ERROR, I2C_STATUS_TIMEOUT, I2C_STATUS_READ };
enum { I2C_EVENT_ALIVE, I2C_EVENT_NACK, I2C_EVENT_TIMEOUT, I2C_EVENT_DONE };
struct Device { uint32_t enabled = 31, raw = 0, persistent = 0; };
struct i2c_hal_context_t { Device *dev; };
struct Base { i2c_hal_context_t hal; };
struct Master {
    Base *base;
    bool async_trans = false, trans_done = false, contains_read = false;
    int status = I2C_STATUS_IDLE, event = I2C_EVENT_ALIVE;
    void *event_queue = nullptr, *cmd_semphr = nullptr;
};
using i2c_master_bus_handle_t = Master *;
using i2c_master_bus_t = Master;
static unsigned events = 0, commands = 0, received = 0;
static void i2c_ll_get_intr_mask(Device *dev, uint32_t *out) { *out = dev->raw & dev->enabled; }
static void i2c_ll_clear_intr_mask(Device *dev, uint32_t bits) {
    dev->raw = (dev->raw & ~bits) | dev->persistent;
}
[[maybe_unused]] static void i2c_ll_disable_intr_mask(Device *dev, uint32_t bits) { dev->enabled &= ~bits; }
static void xQueueSendFromISR(void *, void *, int *) { ++events; }
static void xSemaphoreGiveFromISR(void *, int *) { ++commands; }
static void i2c_isr_receive_handler(Master *) { ++received; }
#define atomic_store(ptr, value) (*(ptr) = (value))
#define portYIELD_FROM_ISR() ((void)0)
'''

ISR_MAIN = r'''
int main() {
    for (const uint32_t error : {I2C_LL_INTR_NACK, I2C_LL_INTR_TIMEOUT, I2C_LL_INTR_ARBITRATION}) {
        Device device;
        device.raw = device.persistent = error;
        Base base{{&device}};
        Master master{&base};
        events = commands = received = 0;
        unsigned calls = 0;
        // O hardware volta a afirmar o erro depois de cada limpeza do registrador.
        while ((device.raw & device.enabled) && calls < 100) {
            i2c_master_isr_handler_default(&master);
            ++calls;
        }
        if (calls == 100) return 2;  // A task nunca consegue executar a recuperação.
        assert(calls == 1 && events == 1 && commands == 1);
        assert(master.event == (error == I2C_LL_INTR_NACK ? I2C_EVENT_NACK : I2C_EVENT_TIMEOUT));
        // STOP e fim normal continuam habilitados; não mascarar eventos saudáveis.
        assert((device.enabled & (I2C_LL_INTR_MST_COMPLETE | I2C_LL_INTR_END_DETECT)) == 24);
        // A transação seguinte reabilita as interrupções e recebe os bytes normalmente.
        device.enabled = I2C_LL_MASTER_EVENT_INTR;
        device.persistent = 0;
        device.raw = I2C_LL_INTR_MST_COMPLETE;
        master.event = I2C_EVENT_ALIVE;
        master.contains_read = true;
        i2c_master_isr_handler_default(&master);
        assert(master.trans_done && master.event == I2C_EVENT_DONE && received == 1);
        assert(events == 2 && commands == 2 && !(device.raw & device.enabled));
    }
}
'''


class I2cRecoveryTests(unittest.TestCase):
    def test_persistent_error_is_masked_before_returning_to_the_waiting_task(self):
        source = SDK / "components/esp_driver_i2c/i2c_master.c"
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            patched = folder / "i2c_master.c"
            subprocess.run([CMAKE, f"-DI2C_SOURCE_PATH={source}", f"-DI2C_PATCHED_PATH={patched}",
                            "-P", str(ROOT / "cmake/esp_idf_i2c_recovery.cmake")], check=True, capture_output=True)
            for name, contents, expected in (("original", source.read_text(), 2),
                                              ("corrected", patched.read_text(), 0)):
                function = contents[contents.index("static void i2c_master_isr_handler_default"):
                                    contents.index("static esp_err_t i2c_param_master_config")]
                # Exercitar a implementação síncrona usada pelos encoders; excluir apenas
                # o ramo assíncrono, cujas filas e callbacks não existem nesta simulação.
                synchronous = function[:function.index("    if (i2c_master->async_trans)")]
                synchronous += "    (void)ret;\n    xSemaphoreGiveFromISR(i2c_master->cmd_semphr, &HPTaskAwoken);\n"
                synchronous += function[function.index("    if (HPTaskAwoken == pdTRUE)"):]
                program = folder / f"{name}.cpp"
                program.write_text('#include <initializer_list>\n' + ISR_HAL + synchronous + ISR_MAIN)
                executable = folder / name
                subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", str(program),
                                "-o", str(executable)], check=True, capture_output=True)
                result = subprocess.run([str(executable)], check=False, capture_output=True)
                self.assertEqual(result.returncode, expected, result.stderr)

    def test_original_driver_reproduces_storm_and_build_patch_recovers_safely(self):
        source = SDK / "components/esp_driver_i2c/i2c_master.c"
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            patched = folder / "i2c_master.c"
            subprocess.run([CMAKE, f"-DI2C_SOURCE_PATH={source}", f"-DI2C_PATCHED_PATH={patched}",
                            "-P", str(ROOT / "cmake/esp_idf_i2c_recovery.cmake")], check=True, capture_output=True)
            for name, contents, expected in (("original", source.read_text(), 2),
                                              ("corrected", patched.read_text(), 0)):
                function = contents[contents.index("static esp_err_t s_i2c_hw_fsm_reset"):
                                    contents.index("static void s_i2c_err_log_print")]
                program = folder / f"{name}.cpp"
                program.write_text(HAL + function + MAIN)
                executable = folder / name
                subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", str(program),
                                "-o", str(executable)], check=True, capture_output=True)
                result = subprocess.run([str(executable)], check=False, capture_output=True)
                self.assertEqual(result.returncode, expected, result.stderr)

    def test_unknown_sdk_source_requires_review_instead_of_silently_skipping_fix(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "changed.c"
            source.write_text("/* Driver atualizado: revisar correção. */\n")
            result = subprocess.run([CMAKE, f"-DI2C_SOURCE_PATH={source}",
                                     f"-DI2C_PATCHED_PATH={directory}/patched.c", "-P",
                                     str(ROOT / "cmake/esp_idf_i2c_recovery.cmake")],
                                    check=False, capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("driver I2C mudou", result.stderr)
