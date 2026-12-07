"""Ícone da bancada: desenho do pêndulo e identidade da janela no X11.

O ícone é gerado em memória (RGBA) para não depender de arquivos no runtime; se
os PNGs de assets/ existirem, eles são carregados (caminho rápido). O script
scripts/generate_bench_icon.py grava os PNGs.
"""

import ctypes
import math
import os
import struct
import zlib
from pathlib import Path

INSTANCE_NAME = "bench"
CLASS_NAME = "Bench"
ASSET_DIR = Path(__file__).resolve().parents[1] / "assets"
# Fundo e traços próprios para o ícone funcionar nos dois temas.
_BACKGROUND = (22, 40, 52)
_BORDER = (58, 92, 112)
_ROD = (232, 240, 244)
_BOB = (123, 195, 241)
_WHEEL = (150, 207, 163)
_CARDINALS = None


def _rounded_rect(px, py, size, radius):
    if px < 0 or py < 0 or px >= size or py >= size:
        return False
    left = top = 0
    right = bottom = size
    if left + radius <= px < right - radius or top + radius <= py < bottom - radius:
        return True
    corners = (
        (left + radius, top + radius), (right - radius, top + radius),
        (left + radius, bottom - radius), (right - radius, bottom - radius),
    )
    nearest = min(corners, key=lambda item: (item[0] - px) ** 2 + (item[1] - py) ** 2)
    return (px - nearest[0]) ** 2 + (py - nearest[1]) ** 2 <= radius * radius


def _segment_distance(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    length_square = dx * dx + dy * dy
    if length_square <= 0:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length_square))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def make_icon(size):
    """Gera o ícone RGBA em size x size como lista de tuplas (r, g, b, a)."""
    supersample = 2
    canvas = size * supersample
    pixels = [[(0, 0, 0, 0)] * canvas for _ in range(canvas)]
    radius = canvas * 0.22
    pivot = (canvas * 0.5, canvas * 0.24)
    bob = (canvas * 0.5, canvas * 0.76)
    rod_half_width = canvas * 0.022
    bob_radius = canvas * 0.12
    wheel_radius = canvas * 0.115
    wheel_center = (canvas * 0.5, canvas * 0.24)
    for y in range(canvas):
        for x in range(canvas):
            if not _rounded_rect(x, y, canvas, radius):
                continue
            color = _BACKGROUND
            edge = min(x, y, canvas - 1 - x, canvas - 1 - y)
            if edge <= canvas * 0.012:
                color = _BORDER
            distance_rod = _segment_distance(x, y, pivot[0], pivot[1], bob[0], bob[1])
            distance_bob = math.hypot(x - bob[0], y - bob[1])
            distance_wheel = abs(math.hypot(x - wheel_center[0], y - wheel_center[1])
                                 - wheel_radius)
            if distance_rod <= rod_half_width + canvas * 0.008:
                color = _ROD
            if distance_bob <= bob_radius:
                color = _BOB
            elif abs(distance_bob - bob_radius) <= canvas * 0.008:
                color = _ROD
            if distance_wheel <= canvas * 0.012:
                color = _WHEEL
            pixels[y][x] = (*color, 255)
    out = []
    block = supersample * supersample
    for y in range(size):
        for x in range(size):
            red = green = blue = alpha = 0
            for dy in range(supersample):
                for dx in range(supersample):
                    pixel = pixels[y * supersample + dy][x * supersample + dx]
                    red += pixel[0] * pixel[3]
                    green += pixel[1] * pixel[3]
                    blue += pixel[2] * pixel[3]
                    alpha += pixel[3]
            if alpha == 0:
                out.append((0, 0, 0, 0))
            else:
                out.append((red // alpha, green // alpha, blue // alpha,
                            alpha // block))
    return out


def icon_cardinals(pixels, size):
    """Converte o RGBA para a lista ARGB esperada por _NET_WM_ICON."""
    values = [size, size]
    for red, green, blue, alpha in pixels:
        values.append((alpha << 24) | (red << 16) | (green << 8) | blue)
    return values


def write_png(path, pixels, size):
    """Escreve um PNG RGBA mínimo sem dependências externas."""
    rows = bytearray()
    for y in range(size):
        rows.append(0)
        for x in range(size):
            rows.extend(pixels[y * size + x])

    def chunk(kind, data):
        return (struct.pack(">I", len(data)) + kind + data
                + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF))

    payload = (b"\x89PNG\r\n\x1a\n"
               + chunk(b"IHDR", struct.pack(">IIBBBBB", size, size, 8, 6, 0, 0, 0))
               + chunk(b"IDAT", zlib.compress(bytes(rows), 9))
               + chunk(b"IEND", b""))
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(payload)


def read_png(path):
    """Lê um PNG RGBA (filtro None) gerado por write_png; devolve (pixels, size)."""
    data = Path(path).read_bytes()
    if not data.startswith(b"\x89PNG\r\n\x1a\n"):
        raise ValueError("não é PNG")
    offset = 8
    size = None
    compressed = bytearray()
    while offset + 8 <= len(data):
        length = struct.unpack_from(">I", data, offset)[0]
        kind = data[offset + 4:offset + 8]
        payload = data[offset + 8:offset + 8 + length]
        offset += 12 + length
        if kind == b"IHDR":
            width, height, depth, color_type = struct.unpack(">IIBB", payload[:10])
            if width != height or depth != 8 or color_type != 6:
                raise ValueError("PNG incompatível")
            size = width
        elif kind == b"IDAT":
            compressed.extend(payload)
        elif kind == b"IEND":
            break
    raw = zlib.decompress(bytes(compressed))
    pixels = []
    stride = size * 4
    for y in range(size):
        row = raw[y * (stride + 1):(y + 1) * (stride + 1)]
        if row[0] != 0:
            raise ValueError("filtro PNG não suportado")
        for x in range(size):
            pixels.append(tuple(row[1 + x * 4:5 + x * 4]))
    return pixels, size


def figure_cardinals():
    """Ícones 64 e 128 em formato _NET_WM_ICON concatenado (com cache)."""
    global _CARDINALS
    if _CARDINALS is not None:
        return _CARDINALS
    values = []
    for size in (64, 128):
        path = ASSET_DIR / f"bench_icon_{size}.png"
        try:
            pixels, loaded_size = read_png(path)
            if loaded_size != size:
                raise ValueError("tamanho diferente")
        except (OSError, ValueError):
            pixels = make_icon(size)
        values.extend(icon_cardinals(pixels, size))
    _CARDINALS = values
    return _CARDINALS


def _window_name(x11, display, window):
    """Lê _NET_WM_NAME (UTF-8) e cai em WM_NAME quando necessário."""
    atom = x11.XInternAtom(display, b"_NET_WM_NAME", 0)
    utf8 = x11.XInternAtom(display, b"UTF8_STRING", 0)
    actual_type = ctypes.c_ulong()
    actual_format = ctypes.c_int()
    nitems = ctypes.c_ulong()
    after = ctypes.c_ulong()
    data_pointer = ctypes.POINTER(ctypes.c_ubyte)()
    status = x11.XGetWindowProperty(
        display, window, atom, 0, 1 << 16, 0, ctypes.c_ulong(utf8),
        ctypes.byref(actual_type), ctypes.byref(actual_format),
        ctypes.byref(nitems), ctypes.byref(after), ctypes.byref(data_pointer))
    if status == 0 and data_pointer and nitems.value:
        data = bytes(data_pointer[index] for index in range(nitems.value))
        x11.XFree(data_pointer)
        try:
            return data.decode("utf-8")
        except UnicodeDecodeError:
            pass
    name = ctypes.c_void_p()
    if x11.XFetchName(display, window, ctypes.byref(name)) and name.value:
        try:
            raw_name = ctypes.string_at(name.value)
            try:
                return raw_name.decode("utf-8")
            except UnicodeDecodeError:
                return raw_name.decode("latin-1", "replace")
        finally:
            x11.XFree(name)
    return None


def _find_window(x11, display, window, title):
    if _window_name(x11, display, window) == title:
        return window
    root = ctypes.c_ulong()
    parent = ctypes.c_ulong()
    children = ctypes.POINTER(ctypes.c_ulong)()
    count = ctypes.c_uint()
    if not x11.XQueryTree(display, window, ctypes.byref(root), ctypes.byref(parent),
                          ctypes.byref(children), ctypes.byref(count)):
        return None
    found = None
    for index in range(count.value):
        found = _find_window(x11, display, children[index], title)
        if found:
            break
    if children:
        x11.XFree(children)
    return found


def install_window_properties(title):
    """Dá à janela o nome 'bench' e o ícone do pêndulo; idempotente."""
    x11 = None
    display = None
    try:
        x11 = ctypes.CDLL("libX11.so.6")
        x11.XOpenDisplay.argtypes = [ctypes.c_char_p]
        x11.XOpenDisplay.restype = ctypes.c_void_p
        x11.XCloseDisplay.argtypes = [ctypes.c_void_p]
        x11.XCloseDisplay.restype = ctypes.c_int
        x11.XDefaultRootWindow.argtypes = [ctypes.c_void_p]
        x11.XDefaultRootWindow.restype = ctypes.c_ulong
        x11.XInternAtom.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
        x11.XInternAtom.restype = ctypes.c_ulong
        x11.XFetchName.argtypes = [ctypes.c_void_p, ctypes.c_ulong,
                                   ctypes.POINTER(ctypes.c_void_p)]
        x11.XFetchName.restype = ctypes.c_int
        x11.XQueryTree.argtypes = [
            ctypes.c_void_p, ctypes.c_ulong, ctypes.POINTER(ctypes.c_ulong),
            ctypes.POINTER(ctypes.c_ulong), ctypes.POINTER(ctypes.POINTER(ctypes.c_ulong)),
            ctypes.POINTER(ctypes.c_uint)]
        x11.XQueryTree.restype = ctypes.c_int
        x11.XChangeProperty.argtypes = [
            ctypes.c_void_p, ctypes.c_ulong, ctypes.c_ulong, ctypes.c_ulong,
            ctypes.c_int, ctypes.c_int, ctypes.c_void_p, ctypes.c_int]
        x11.XFree.argtypes = [ctypes.c_void_p]
        x11.XFlush.argtypes = [ctypes.c_void_p]
        display = x11.XOpenDisplay(os_environ_display())
        if not display:
            return False
        window = _find_window(x11, display, x11.XDefaultRootWindow(display), title)
        if not window:
            return False
        cardinals = figure_cardinals()
        array = (ctypes.c_ulong * len(cardinals))(*cardinals)
        icon_atom = x11.XInternAtom(display, b"_NET_WM_ICON", 0)
        x11.XChangeProperty(display, window, icon_atom, ctypes.c_ulong(6), 32, 0,
                            array, len(cardinals))
        settings = b"bench\x00Bench\x00"
        buffer = ctypes.create_string_buffer(settings)
        class_atom = x11.XInternAtom(display, b"WM_CLASS", 0)
        x11.XChangeProperty(display, window, class_atom,
                            x11.XInternAtom(display, b"STRING", 0), 8, 0,
                            buffer, len(settings))
        x11.XFlush(display)
        return True
    except (OSError, ValueError):
        return False
    finally:
        if x11 is not None and display:
            x11.XCloseDisplay(display)


def os_environ_display():
    """DISPLAY usado pelo processo (separado para facilitar testes)."""
    return os.environ.get("DISPLAY", ":0").encode()
