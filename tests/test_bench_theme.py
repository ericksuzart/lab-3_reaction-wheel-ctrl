"""Valida paletas, detecção do tema do sistema e ícone da bancada."""

import json
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import MagicMock, patch

from pendulum_bench import bench_icon, bench_theme


def _luminance(color):
    def channel(value):
        value = value / 255.0
        return value / 12.92 if value <= 0.04045 else ((value + 0.055) / 1.055) ** 2.4
    red, green, blue = (channel(component) for component in color[:3])
    return 0.2126 * red + 0.7152 * green + 0.0722 * blue


def _contrast(first, second):
    light = max(_luminance(first), _luminance(second))
    dark = min(_luminance(first), _luminance(second))
    return (light + 0.05) / (dark + 0.05)


class PaletteTests(unittest.TestCase):
    def test_both_palettes_have_every_token_and_readable_contrast(self):
        for name, palette in bench_theme.PALETTES.items():
            with self.subTest(palette=name):
                self.assertEqual(set(palette), set(bench_theme.TOKEN_NAMES))
                background = palette["BACKGROUND"]
                self.assertGreaterEqual(_contrast(palette["TEXT"], background), 7.0)
                self.assertGreaterEqual(_contrast(palette["SECONDARY"], background), 4.5)
                self.assertGreaterEqual(_contrast(palette["MUTED"], background), 2.0)
                for token in ("ACCENT", "WARNING", "ERROR", "VALID"):
                    self.assertGreaterEqual(_contrast(palette[token], background), 4.0,
                                            f"{name}/{token}")

    def test_set_palette_mutates_the_lists_already_imported(self):
        accent = bench_theme.ACCENT
        background = bench_theme.BACKGROUND
        bench_theme.set_palette("dark")
        dark_accent = list(accent)
        dark_background = list(background)
        bench_theme.set_palette("light")
        self.assertIs(accent, bench_theme.ACCENT)
        self.assertIs(background, bench_theme.BACKGROUND)
        self.assertNotEqual(dark_accent, list(accent))
        self.assertNotEqual(dark_background, list(background))
        bench_theme.set_palette("dark")

    def test_unknown_palette_is_rejected(self):
        with self.assertRaises(ValueError):
            bench_theme.set_palette("sepia")


class DetectionTests(unittest.TestCase):
    def setUp(self):
        self.previous = {name: os.environ.get(name) for name in
                         ("PENDULUM_BENCH_THEME", "PENDULUM_BENCH_THEME_FILE")}
        os.environ.pop("PENDULUM_BENCH_THEME", None)
        os.environ.pop("PENDULUM_BENCH_THEME_FILE", None)

    def tearDown(self):
        for name, value in self.previous.items():
            if value is None:
                os.environ.pop(name, None)
            else:
                os.environ[name] = value

    def test_environment_override_wins(self):
        os.environ["PENDULUM_BENCH_THEME"] = "light"
        with patch.object(bench_theme, "_read_bridge_file", return_value="dark"):
            self.assertEqual(bench_theme.detect_system_theme(), "light")

    def test_fresh_bridge_file_is_used(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "tema.json"
            path.write_text(json.dumps({"theme": "dark"}), encoding="utf-8")
            os.environ["PENDULUM_BENCH_THEME_FILE"] = str(path)
            with patch.object(bench_theme, "_read_gsettings", return_value=None), \
                 patch.object(bench_theme, "_read_gtk_settings", return_value=None), \
                 patch.object(bench_theme, "_read_xsettings_theme_name", return_value=None):
                self.assertEqual(bench_theme.detect_system_theme(), "dark")

    def test_stale_bridge_file_falls_through_to_other_sources(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "tema.json"
            path.write_text(json.dumps({"theme": "dark"}), encoding="utf-8")
            old = time.time() - bench_theme.THEME_FILE_MAX_AGE_S - 10
            os.utime(path, (old, old))
            os.environ["PENDULUM_BENCH_THEME_FILE"] = str(path)
            with patch.object(bench_theme, "_read_gsettings", return_value="light"), \
                 patch.object(bench_theme, "_read_gtk_settings", return_value=None), \
                 patch.object(bench_theme, "_read_xsettings_theme_name", return_value=None):
                self.assertEqual(bench_theme.detect_system_theme(), "light")

    def test_gtk_file_and_xsettings_fallbacks(self):
        with patch.object(bench_theme, "_read_bridge_file", return_value=None), \
             patch.object(bench_theme, "_read_gsettings", return_value=None):
            with patch.object(bench_theme, "_read_gtk_settings", return_value="dark"):
                self.assertEqual(bench_theme.detect_system_theme(), "dark")
            with patch.object(bench_theme, "_read_gtk_settings", return_value=None), \
                 patch.object(bench_theme, "_read_xsettings_theme_name",
                              return_value="Yaru-dark"):
                self.assertEqual(bench_theme.detect_system_theme(), "dark")
            with patch.object(bench_theme, "_read_gtk_settings", return_value=None), \
                 patch.object(bench_theme, "_read_xsettings_theme_name",
                              return_value="Yaru"):
                self.assertEqual(bench_theme.detect_system_theme(), "light")

    def test_theme_from_gnome_color_scheme_mapping(self):
        self.assertEqual(bench_theme._theme_from_color_scheme("prefer-dark", "Yaru"), "dark")
        self.assertEqual(bench_theme._theme_from_color_scheme("default", "Yaru"), "light")
        self.assertEqual(bench_theme._theme_from_color_scheme("prefer-light", "Yaru"), "light")
        self.assertEqual(bench_theme._theme_from_color_scheme("default", "Yaru-dark"), "dark")


    def test_xsettings_closes_display_on_missing_owner(self):
        fake_x11 = MagicMock()
        fake_x11.XOpenDisplay.return_value = 0x1234
        fake_x11.XInternAtom.return_value = 1
        fake_x11.XGetSelectionOwner.return_value = 0
        with patch.object(bench_theme.ctypes, "CDLL", return_value=fake_x11):
            self.assertIsNone(bench_theme._read_xsettings_theme_name())
        fake_x11.XCloseDisplay.assert_called_once_with(0x1234)


class IconTests(unittest.TestCase):
    def test_install_window_properties_closes_display_when_window_not_found(self):
        fake_x11 = MagicMock()
        fake_x11.XOpenDisplay.return_value = 0x5678
        fake_x11.XDefaultRootWindow.return_value = 1
        with patch.object(bench_icon.ctypes, "CDLL", return_value=fake_x11), \
             patch.object(bench_icon, "_find_window", return_value=None):
            self.assertFalse(bench_icon.install_window_properties("bench"))
        fake_x11.XCloseDisplay.assert_called_once_with(0x5678)

    def test_icon_has_transparent_corners_and_colored_center(self):
        for size in (64, 128):
            with self.subTest(size=size):
                pixels = bench_icon.make_icon(size)
                self.assertEqual(len(pixels), size * size)
                self.assertEqual(pixels[0][3], 0)
                opaque = sum(1 for pixel in pixels if pixel[3] > 128)
                self.assertGreater(opaque, size * size * 0.45)
                center = pixels[(size // 2) * size + (size // 2)]
                self.assertGreater(center[3], 200)
                self.assertNotEqual(center[:3], (0, 0, 0))

    def test_png_round_trip_and_cardinals(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "icon.png"
            pixels = bench_icon.make_icon(32)
            bench_icon.write_png(path, pixels, 32)
            loaded, size = bench_icon.read_png(path)
            self.assertEqual(size, 32)
            self.assertEqual([tuple(pixel) for pixel in pixels], loaded)
        cardinals = bench_icon.figure_cardinals()
        self.assertEqual(cardinals[0], 64)
        self.assertEqual(cardinals[1], 64)
        offset = 2 + 64 * 64
        self.assertEqual(cardinals[offset], 128)
        self.assertEqual(cardinals[offset + 1], 128)


if __name__ == "__main__":
    unittest.main()
