"""Paletas claro/escuro e detecção do tema do sistema para a bancada.

As cores são listas mutáveis de propósito: os módulos importam os nomes e
mantêm a mesma referência, então trocar a paleta atualiza os usos futuros sem
recarregar módulos. Os itens já criados no Dear PyGui são atualizados por
`BenchWindow.apply_theme`.
"""

import ctypes
import configparser
import json
import os
from pathlib import Path
import struct
import subprocess
import time

import dearpygui.dearpygui as dpg

# Tokens semânticos usados pelos itens e pelo tema global.
TOKEN_NAMES = (
    "BACKGROUND", "PANEL", "CONTROL", "HOVER", "ACTIVE", "BORDER",
    "TEXT", "SECONDARY", "MUTED", "ACCENT", "WARNING", "ERROR", "VALID",
    "RAW", "ROUTINE_BG", "ROUTINE_HOVER", "ROUTINE_ACTIVE",
    "DANGER_BG", "DANGER_HOVER", "DANGER_ACTIVE",
)

DARK = {
    "BACKGROUND": (25, 27, 29),
    "PANEL": (31, 34, 36),
    "CONTROL": (44, 48, 51),
    "HOVER": (55, 61, 65),
    "ACTIVE": (66, 75, 79),
    "BORDER": (59, 64, 67),
    "TEXT": (232, 236, 237),
    "SECONDARY": (179, 189, 192),
    "MUTED": (144, 157, 162),
    "ACCENT": (123, 195, 241),
    "WARNING": (245, 180, 105),
    "ERROR": (247, 157, 144),
    "VALID": (150, 207, 163),
    "RAW": (210, 157, 107),
    "ROUTINE_BG": (106, 74, 34),
    "ROUTINE_HOVER": (128, 91, 41),
    "ROUTINE_ACTIVE": (143, 103, 48),
    "DANGER_BG": (138, 50, 47),
    "DANGER_HOVER": (165, 61, 56),
    "DANGER_ACTIVE": (116, 41, 40),
}

LIGHT = {
    "BACKGROUND": (244, 246, 247),
    "PANEL": (233, 237, 239),
    "CONTROL": (222, 227, 230),
    "HOVER": (209, 216, 221),
    "ACTIVE": (196, 205, 211),
    "BORDER": (187, 196, 202),
    "TEXT": (30, 34, 37),
    "SECONDARY": (74, 84, 90),
    "MUTED": (108, 119, 126),
    "ACCENT": (20, 104, 168),
    "WARNING": (156, 96, 12),
    "ERROR": (181, 48, 38),
    "VALID": (24, 118, 66),
    "RAW": (166, 96, 30),
    "ROUTINE_BG": (235, 202, 135),
    "ROUTINE_HOVER": (226, 186, 106),
    "ROUTINE_ACTIVE": (214, 170, 84),
    "DANGER_BG": (224, 138, 130),
    "DANGER_HOVER": (214, 116, 108),
    "DANGER_ACTIVE": (201, 96, 88),
}

PALETTES = {"dark": DARK, "light": LIGHT}
THEME_FILE = Path(".cache/system_theme.json")
THEME_FILE_MAX_AGE_S = 20.0

# As listas preservam a identidade entre importações: quem já importou o nome
# enxerga a cor da paleta ativa, sem precisar reimportar o módulo.
BACKGROUND = list(LIGHT["BACKGROUND"])
PANEL = list(LIGHT["PANEL"])
CONTROL = list(LIGHT["CONTROL"])
HOVER = list(LIGHT["HOVER"])
ACTIVE = list(LIGHT["ACTIVE"])
BORDER = list(LIGHT["BORDER"])
TEXT = list(LIGHT["TEXT"])
SECONDARY = list(LIGHT["SECONDARY"])
MUTED = list(LIGHT["MUTED"])
ACCENT = list(LIGHT["ACCENT"])
WARNING = list(LIGHT["WARNING"])
ERROR = list(LIGHT["ERROR"])
VALID = list(LIGHT["VALID"])
RAW = list(LIGHT["RAW"])
ROUTINE_BG = list(LIGHT["ROUTINE_BG"])
ROUTINE_HOVER = list(LIGHT["ROUTINE_HOVER"])
ROUTINE_ACTIVE = list(LIGHT["ROUTINE_ACTIVE"])
DANGER_BG = list(LIGHT["DANGER_BG"])
DANGER_HOVER = list(LIGHT["DANGER_HOVER"])
DANGER_ACTIVE = list(LIGHT["DANGER_ACTIVE"])

TOKENS = {
    "BACKGROUND": BACKGROUND, "PANEL": PANEL, "CONTROL": CONTROL,
    "HOVER": HOVER, "ACTIVE": ACTIVE, "BORDER": BORDER, "TEXT": TEXT,
    "SECONDARY": SECONDARY, "MUTED": MUTED, "ACCENT": ACCENT,
    "WARNING": WARNING, "ERROR": ERROR, "VALID": VALID, "RAW": RAW,
    "ROUTINE_BG": ROUTINE_BG, "ROUTINE_HOVER": ROUTINE_HOVER,
    "ROUTINE_ACTIVE": ROUTINE_ACTIVE, "DANGER_BG": DANGER_BG,
    "DANGER_HOVER": DANGER_HOVER, "DANGER_ACTIVE": DANGER_ACTIVE,
}
TOKEN_NAMES = tuple(TOKENS)
_current = "light"


def current_name():
    """Nome da paleta ativa."""
    return _current


def snapshot():
    """Cópia imutável da paleta ativa, para mapear cores antigas."""
    return {name: tuple(color) for name, color in TOKENS.items()}


def set_palette(name):
    """Troca a paleta ativa mutando as listas já importadas."""
    global _current
    palette = PALETTES.get(name)
    if palette is None:
        raise ValueError("Paleta desconhecida: " + str(name))
    for token, color in TOKENS.items():
        color[:] = palette[token]
    _current = name


def bind_bench_fonts():
    directory = Path("/usr/share/fonts/truetype/dejavu")
    sans = directory / "DejaVuSans.ttf"
    mono = directory / "DejaVuSansMono.ttf"
    if not dpg.does_alias_exist("bench_font") and sans.is_file():
        with dpg.font_registry():
            dpg.add_font(str(sans), 16, tag="bench_font")
            if mono.is_file():
                dpg.add_font(str(mono), 16, tag="bench_readout_font")
    if dpg.does_alias_exist("bench_font"):
        dpg.bind_font("bench_font")


def bind_bench_theme(force=False):
    """Cria (ou recria) o tema global com a paleta ativa."""
    if dpg.does_alias_exist("bench_theme"):
        if not force:
            dpg.bind_theme("bench_theme")
            return
        dpg.delete_item("bench_theme")
        if dpg.does_alias_exist("bench_theme"):
            dpg.remove_alias("bench_theme")
    with dpg.theme(tag="bench_theme"):
        with dpg.theme_component(dpg.mvAll):
            colors = (
                (dpg.mvThemeCol_Text, TEXT),
                (dpg.mvThemeCol_TextDisabled, MUTED),
                (dpg.mvThemeCol_WindowBg, BACKGROUND),
                (dpg.mvThemeCol_PopupBg, PANEL),
                (dpg.mvThemeCol_Button, CONTROL),
                (dpg.mvThemeCol_ButtonHovered, HOVER),
                (dpg.mvThemeCol_ButtonActive, ACTIVE),
                (dpg.mvThemeCol_FrameBg, CONTROL),
                (dpg.mvThemeCol_FrameBgHovered, HOVER),
                (dpg.mvThemeCol_FrameBgActive, ACTIVE),
                (dpg.mvThemeCol_Header, PANEL),
                (dpg.mvThemeCol_HeaderHovered, HOVER),
                (dpg.mvThemeCol_HeaderActive, ACTIVE),
                (dpg.mvThemeCol_Tab, PANEL),
                (dpg.mvThemeCol_TabHovered, HOVER),
                (dpg.mvThemeCol_TabSelected, CONTROL),
                (dpg.mvThemeCol_TabSelectedOverline, ACCENT),
                (dpg.mvThemeCol_CheckMark, ACCENT),
                (dpg.mvThemeCol_SliderGrab, MUTED),
                (dpg.mvThemeCol_SliderGrabActive, ACCENT),
                (dpg.mvThemeCol_NavCursor, ACCENT),
                (dpg.mvThemeCol_Border, BORDER),
                (dpg.mvThemeCol_Separator, BORDER),
                (dpg.mvThemeCol_TableHeaderBg, CONTROL),
                (dpg.mvThemeCol_TableBorderLight, BORDER),
                (dpg.mvThemeCol_TableBorderStrong, BORDER),
                (dpg.mvThemeCol_ScrollbarBg, BACKGROUND),
                (dpg.mvThemeCol_ScrollbarGrab, HOVER),
                (dpg.mvThemeCol_ScrollbarGrabHovered, ACTIVE),
                (dpg.mvThemeCol_ScrollbarGrabActive, MUTED),
            )
            # Slots que o ImGui herda do estilo escuro padrão; sem sobrescrevê-los,
            # painéis e tabelas permanecem escuros na paleta clara.
            extra = (
                (dpg.mvThemeCol_ChildBg, BACKGROUND),
                (dpg.mvThemeCol_MenuBarBg, PANEL),
                (dpg.mvThemeCol_TitleBg, PANEL),
                (dpg.mvThemeCol_TitleBgActive, PANEL),
                (dpg.mvThemeCol_TitleBgCollapsed, PANEL),
                (dpg.mvThemeCol_TabDimmed, PANEL),
                (dpg.mvThemeCol_TabDimmedSelected, CONTROL),
                (dpg.mvThemeCol_TabDimmedSelectedOverline, ACCENT),
                (dpg.mvThemeCol_TabUnfocused, PANEL),
                (dpg.mvThemeCol_TabUnfocusedActive, CONTROL),
                (dpg.mvThemeCol_TableRowBg, (*BACKGROUND, 0)),
                (dpg.mvThemeCol_TableRowBgAlt, (*PANEL, 0)),
                (dpg.mvThemeCol_TextSelectedBg, (*ACCENT, 80)),
                (dpg.mvThemeCol_NavHighlight, ACCENT),
                (dpg.mvThemeCol_DragDropTarget, ACCENT),
                (dpg.mvThemeCol_DragDropTargetBg, (*ACCENT, 40)),
                (dpg.mvThemeCol_SeparatorHovered, ACCENT),
                (dpg.mvThemeCol_SeparatorActive, ACCENT),
                (dpg.mvThemeCol_ResizeGrip, HOVER),
                (dpg.mvThemeCol_ResizeGripHovered, ACTIVE),
                (dpg.mvThemeCol_ResizeGripActive, MUTED),
                (dpg.mvThemeCol_TreeLines, BORDER),
                (dpg.mvThemeCol_InputTextCursor, ACCENT),
                (dpg.mvThemeCol_ModalWindowDimBg, (0, 0, 0, 90)),
            )
            for slot, color in list(colors) + list(extra):
                dpg.add_theme_color(slot, color)
            dpg.add_theme_style(dpg.mvStyleVar_ItemSpacing, 8, 4)
            dpg.add_theme_style(dpg.mvStyleVar_FrameRounding, 4)
            dpg.add_theme_style(dpg.mvStyleVar_TabRounding, 4)
        with dpg.theme_component(dpg.mvPlot):
            colors = (
                (dpg.mvPlotCol_FrameBg, PANEL),
                (dpg.mvPlotCol_PlotBg, BACKGROUND),
                (dpg.mvPlotCol_PlotBorder, BORDER),
                (dpg.mvPlotCol_TitleText, TEXT),
                (dpg.mvPlotCol_AxisText, SECONDARY),
                (dpg.mvPlotCol_AxisGrid, (*MUTED, 64 if _current == "light" else 48)),
                (dpg.mvPlotCol_AxisTick, BORDER),
                (dpg.mvPlotCol_AxisBgHovered, CONTROL),
                (dpg.mvPlotCol_AxisBgActive, ACTIVE),
                (dpg.mvPlotCol_LegendBg, PANEL),
                (dpg.mvPlotCol_LegendBorder, BORDER),
                (dpg.mvPlotCol_LegendText, SECONDARY),
            )
            for slot, color in colors:
                dpg.add_theme_color(slot, color, category=dpg.mvThemeCat_Plots)
            dpg.add_theme_style(dpg.mvPlotStyleVar_PlotPadding, 12, 8,
                                category=dpg.mvThemeCat_Plots)
    dpg.bind_theme("bench_theme")


def _theme_from_color_scheme(value, gtk_theme):
    value = (value or "").strip().lower()
    gtk_theme = (gtk_theme or "").strip().lower()
    if value == "prefer-dark" or "dark" in gtk_theme:
        return "dark"
    return "light"


def _read_bridge_file():
    path = Path(os.environ.get("PENDULUM_BENCH_THEME_FILE", str(THEME_FILE)))
    try:
        age = time.time() - path.stat().st_mtime
        if age > THEME_FILE_MAX_AGE_S:
            return None
        payload = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    theme = payload.get("theme")
    return theme if theme in PALETTES else None


def _read_gsettings():
    try:
        result = subprocess.run(
            ["gsettings", "get", "org.gnome.desktop.interface", "color-scheme"],
            capture_output=True, text=True, timeout=2.0, check=False)
        theme_result = subprocess.run(
            ["gsettings", "get", "org.gnome.desktop.interface", "gtk-theme"],
            capture_output=True, text=True, timeout=2.0, check=False)
    except (OSError, subprocess.SubprocessError):
        return None
    if result.returncode != 0:
        return None
    return _theme_from_color_scheme(result.stdout.replace("'", ""),
                                    theme_result.stdout.replace("'", ""))


def _read_gtk_settings():
    home = Path.home()
    for name in ("gtk-4.0", "gtk-3.0"):
        config = configparser.ConfigParser()
        path = home / ".config" / name / "settings.ini"
        try:
            config.read(path)
        except (OSError, configparser.Error):
            continue
        prefer_dark = config.get("Settings", "gtk-application-prefer-dark-theme",
                                 fallback="").strip().lower()
        if prefer_dark in ("true", "1"):
            return "dark"
        theme = config.get("Settings", "gtk-theme-name", fallback="")
        if "dark" in theme.lower():
            return "dark"
        if theme:
            return "light"
    return None


def _read_xsettings_theme_name():
    """Lê Net/ThemeName do XSETTINGS pelo X11, sem depender de xprop."""
    x11 = None
    display = None
    try:
        x11 = ctypes.CDLL("libX11.so.6")
        x11.XOpenDisplay.argtypes = [ctypes.c_char_p]
        x11.XOpenDisplay.restype = ctypes.c_void_p
        x11.XCloseDisplay.argtypes = [ctypes.c_void_p]
        x11.XCloseDisplay.restype = ctypes.c_int
        x11.XInternAtom.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
        x11.XInternAtom.restype = ctypes.c_ulong
        x11.XGetSelectionOwner.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
        x11.XGetSelectionOwner.restype = ctypes.c_ulong
        x11.XGetWindowProperty.argtypes = [
            ctypes.c_void_p, ctypes.c_ulong, ctypes.c_ulong, ctypes.c_long,
            ctypes.c_long, ctypes.c_int, ctypes.c_ulong,
            ctypes.POINTER(ctypes.c_ulong), ctypes.POINTER(ctypes.c_int),
            ctypes.POINTER(ctypes.c_ulong), ctypes.POINTER(ctypes.c_ulong),
            ctypes.POINTER(ctypes.POINTER(ctypes.c_ubyte))]
        x11.XGetWindowProperty.restype = ctypes.c_int
        x11.XFree.argtypes = [ctypes.c_void_p]
        display = x11.XOpenDisplay(os.environ.get("DISPLAY", ":0").encode())
        if not display:
            return None
        selection = x11.XInternAtom(display, b"_XSETTINGS_S0", 0)
        owner = x11.XGetSelectionOwner(display, selection)
        if not owner:
            return None
        atom = x11.XInternAtom(display, b"_XSETTINGS_SETTINGS", 0)
        actual_type = ctypes.c_ulong()
        actual_format = ctypes.c_int()
        nitems = ctypes.c_ulong()
        after = ctypes.c_ulong()
        data_pointer = ctypes.POINTER(ctypes.c_ubyte)()
        status = x11.XGetWindowProperty(
            display, owner, atom, 0, 1 << 20, 0, ctypes.c_ulong(0),
            ctypes.byref(actual_type), ctypes.byref(actual_format),
            ctypes.byref(nitems), ctypes.byref(after), ctypes.byref(data_pointer))
        if status != 0 or not data_pointer:
            return None
        data = bytes(data_pointer[index] for index in range(nitems.value))
        x11.XFree(data_pointer)
        name = b"Net/ThemeName"
        location = data.find(name)
        if location < 0:
            return None
        start = location + len(name) + 4
        size = struct.unpack_from("<I", data, start)[0]
        if not 1 <= size <= 64:
            return None
        return data[start + 4:start + 4 + size].decode("latin-1", "replace")
    except (OSError, ValueError, struct.error):
        return None
    finally:
        if x11 is not None and display:
            x11.XCloseDisplay(display)


def detect_system_theme():
    """Detecta claro/escuro pelas fontes disponíveis; cai em escuro."""
    override = os.environ.get("PENDULUM_BENCH_THEME", "").strip().lower()
    if override in PALETTES:
        return override
    bridged = _read_bridge_file()
    if bridged is not None:
        return bridged
    settings = _read_gsettings()
    if settings is not None:
        return settings
    settings = _read_gtk_settings()
    if settings is not None:
        return settings
    theme_name = _read_xsettings_theme_name()
    if theme_name:
        return "dark" if "dark" in theme_name.lower() else "light"
    return "dark"


def apply_theme(name):
    """Troca a paleta, recria o tema global e devolve a paleta anterior."""
    if name not in PALETTES:
        raise ValueError("Paleta desconhecida: " + str(name))
    previous = snapshot()
    if name != _current:
        set_palette(name)
    bind_bench_theme(force=True)
    return previous
