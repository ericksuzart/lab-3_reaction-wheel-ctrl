"""Verifica a inscrição das tasks no watchdog e os parâmetros de criação."""

import re
from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]
TASKS = ("acquisition_task", "control_task", "bench_link_task")
# Nome da task no FreeRTOS: (função, pilha, prioridade, núcleo).
CREATED_TASKS = {
    "bench_link": ("bench_link_task", 8192, 2, 0),
    "control": ("control_task", 6144, 10, 1),
    "acquisition": ("acquisition_task", 6144, 10, 0),
}


class TaskWatchdogTests(unittest.TestCase):
    def setUp(self):
        self.source = (ROOT / "src/main.cpp").read_text(encoding="utf-8")

    def task_body(self, name):
        match = re.search(rf"static void (?:IRAM_ATTR )?{name}\(void \* argument\)\n\{{", self.source)
        self.assertIsNotNone(match, name)
        start = match.end()
        end = self.source.index("\n}\n", start)
        return self.source[start:end]

    def test_every_task_is_subscribed_and_feeds_the_watchdog(self):
        for name in TASKS:
            body = self.task_body(name)
            self.assertIn("esp_task_wdt_add(nullptr)", body, name)
            if name != "control_task":
                self.assertIn("esp_task_wdt_reset()", body, name)
        body = self.task_body("control_task")
        self.assertIn("control.step()", body)
        control = (ROOT / "src/control/control_loop.cpp").read_text(encoding="utf-8")
        self.assertIn("now_us - last_wdt_feed_us >= 1000000", control)
        self.assertIn("esp_task_wdt_reset()", control)

    def test_watchdog_policy_reboots_the_board_after_a_task_hang(self):
        boot = (ROOT / "src/firmware/firmware_boot.cpp").read_text(encoding="utf-8")
        start = boot.index("void configure_task_watchdog()")
        configure = boot[start : boot.index("\n}\n", start)]
        self.assertIn("trigger_panic = true", configure)
        self.assertIn("esp_task_wdt_reconfigure(&config)", configure)
        self.assertIn("esp_task_wdt_init(&config)", configure)
        self.assertIn("configure_task_watchdog();", self.source)

    def test_tasks_keep_stack_priority_and_core(self):
        creations = {
            name: (function, int(stack), int(priority), int(core))
            for function, name, stack, priority, core in re.findall(
                r'xTaskCreatePinnedToCore\(\s*(\w+),\s*"(\w+)",\s*(\d+),\s*nullptr,\s*'
                r'(\d+),\s*&channels\.\w+,\s*(\d+)\)',
                self.source,
            )
        }
        self.assertEqual(creations, CREATED_TASKS)

    def test_bench_link_task_stays_a_thin_watchdog_loop(self):
        body = self.task_body("bench_link_task")
        self.assertIn("esp_task_wdt_reset();", body)
        self.assertIn("link.process_pending(uart);", body)
        # O processamento do enlace vive no módulo compilado pelos testes nativos.
        for internal in ("transmit_pending", "handle_settings_reply", "publish_control_report"):
            self.assertNotIn(internal, body)


if __name__ == "__main__":
    unittest.main()
