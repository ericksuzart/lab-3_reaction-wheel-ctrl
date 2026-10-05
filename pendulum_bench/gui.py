"""Janela da bancada: conexão, comandos dos encoders e gráficos interativos."""

import json
import math
import sys
import threading
import time
from collections import deque
from pathlib import Path
from queue import Empty, Full, Queue
from types import SimpleNamespace

import dearpygui.dearpygui as dpg

from .diagnostics import diagnostic_summary, diagnostic_text
from .settings import SETTING_LIMITS, SETTINGS_FIELDS, BenchSettings, settings_command, validate_settings
from .stream import run_session, status_text

MODE_LABELS = {"Analógico": "ANALOG", "I2C": "I2C"}
FILTER_LABELS = {"IIR · Butterworth": 0, "FIR · Hamming": 1}
COMMAND_TIMEOUT_S = 3.0
SETTING_LABELS = {
    "motor_period_us": "Intervalo do motor (ms)",
    "pendulum_period_us": "Intervalo da haste (ms)",
    "i2c_hz": "Velocidade I2C (kHz)",
    "i2c_timeout_ms": "I2C: timeout (ms)",
    "oversampling": "Conversões ADC por amostra",
    "motor_filter_cutoff_hz": "Corte do motor (Hz)",
    "pendulum_filter_cutoff_hz": "Corte da haste (Hz)",
    "filter_type": "Tipo de filtro",
    "filter_order": "Ordem",
    "adc_vref_mv": "Referência ADC de reserva (V)",
    "motor_min_mv": "OUT mínimo (V)",
    "motor_max_mv": "OUT máximo (V)",
    "motor_zero_mdeg": "Zero do ângulo (°)",
    "motor_reverse": "Inverter sentido",
    "pendulum_min_mv": "OUT mínimo (V)",
    "pendulum_max_mv": "OUT máximo (V)",
    "pendulum_zero_mdeg": "Zero do ângulo (°)",
    "pendulum_reverse": "Inverter sentido",
    "telemetry_enabled": "Enviar leituras pela serial",
    "telemetry_period_ms": "Intervalo de envio (ms)",
    "motor_supply_mv": "Tensão da fonte do motor (V)",
}
# A interface usa ms, V e graus; o protocolo conserva us, mV e milésimos de grau.
SETTING_SCALES = {name: 1000 for name in SETTINGS_FIELDS if name.endswith(("_us", "_mv", "_mdeg")) or name == "i2c_hz"}


def curve_data(history, name):
    """Quebra a curva em falhas, mudanças de modo e passagens por uma volta."""
    times, angles = [], []
    previous_time_us = None
    previous_angle_rad = None
    previous_mode = None
    for point in history:
        time_us = getattr(point, f"{name}_time_us")
        if time_us == previous_time_us and point.read_mode == previous_mode:
            continue
        angle_rad = getattr(point, f"{name}_angle_rad")
        valid = getattr(point, f"{name}_valid")
        if previous_mode is not None and (
            point.read_mode != previous_mode
            or (previous_angle_rad is not None and valid and abs(angle_rad - previous_angle_rad) > math.pi)
        ):
            times.append(time_us / 1e6)
            angles.append(math.nan)
        times.append(time_us / 1e6)
        angles.append(angle_rad if valid else math.nan)
        previous_time_us = time_us
        previous_angle_rad = angle_rad if valid else None
        previous_mode = point.read_mode
    return [times, angles]


class BenchWindow:
    """Mantém os widgets e o histórico gráfico; a serial pertence à outra thread."""

    def __init__(self, args):
        self.args = args
        self.pending = Queue(maxsize=256)
        self.commands = Queue(maxsize=1)
        self.messages = Queue()
        self.selected_port = Queue()
        self.stop = threading.Event()
        self.history = deque(maxlen=10000)
        self.latest = None
        self.last_received_s = time.monotonic()
        self.last_plot_s = 0.0
        self.connected = False
        self.paused = False
        self.request_id = 0
        self.request_action = None
        self.active_settings = None
        self.request_deadline_s = 0.0
        self.dirty = False
        self.axes_to_release = {}
        self.last_diagnostic_s = 0.0
        self.diagnostics = {}
        self.layout_size = (0, 0)

    def build(self):
        # A fonte inclui acentos e símbolos usados nos rótulos em português.
        font_path = Path("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf")
        if font_path.exists():
            with dpg.font_registry():
                font = dpg.add_font(str(font_path), 16)
            dpg.bind_font(font)
        with dpg.window(tag="bench", label="pendulum_bench"):
            with dpg.group(horizontal=True):
                dpg.add_text("Procurando a placa...", tag="connection_status", wrap=1050)
                dpg.add_text("Leitura: aguardando", tag="active_mode", color=(170, 180, 195))
            with dpg.group(tag="ports"):
                pass
            dpg.add_text("Aguardando a placa.", tag="command_status", wrap=1050, color=(170, 180, 195))
            dpg.add_separator()
            with dpg.tab_bar(tag="bench_tabs"):
                with dpg.tab(label="Monitor", tag="monitor_tab"):
                    self.build_monitor_tab()
                with dpg.tab(label="Encoders", tag="encoders_tab"):
                    self.build_encoders_tab()
                with dpg.tab(label="Diagnóstico", tag="diagnostics_tab"):
                    self.build_diagnostics_tab()
        with dpg.handler_registry(tag="bench_handlers"):
            dpg.add_mouse_wheel_handler(callback=self.manual_view)
            dpg.add_mouse_down_handler(callback=self.manual_view)
        self.reset_view()

    def build_monitor_tab(self):
        with dpg.child_window(tag="monitor_content", border=False, width=-1, height=-1):
            with dpg.table(header_row=False, policy=dpg.mvTable_SizingStretchSame):
                dpg.add_table_column()
                dpg.add_table_column()
                with dpg.table_row():
                    for name, label in (("pendulum", "Haste"), ("motor", "Motor")):
                        with dpg.group():
                            dpg.add_text(label, color=(170, 180, 195))
                            dpg.add_text("— rad", tag=f"{name}_reading")
                            dpg.add_text("Aguardando leitura", tag=f"{name}_state", color=(170, 180, 195))
            dpg.add_separator()
            with dpg.group(horizontal=True):
                dpg.add_button(label="Pausar gráfico", tag="pause", callback=self.toggle_pause)
                dpg.add_checkbox(label="Seguir tempo", tag="follow", default_value=True, callback=self.change_follow)
                dpg.add_input_float(
                    label="Janela (s)",
                    tag="window_s",
                    default_value=self.args.window,
                    min_value=0.1,
                    max_value=300,
                    min_clamped=True,
                    max_clamped=True,
                    width=105,
                    callback=self.change_window,
                )
                dpg.add_button(label="Restaurar", callback=self.reset_view)
                dpg.add_button(label="Limpar", callback=self.clear_history)
            with dpg.collapsing_header(label="Escala e zoom", tag="plot_options"):
                with dpg.group(horizontal=True):
                    dpg.add_input_float(label="Mín. (rad)", tag="y_min", default_value=-0.15, width=110)
                    dpg.add_input_float(label="Máx. (rad)", tag="y_max", default_value=math.tau + 0.15, width=110)
                    dpg.add_button(label="Aplicar escala", callback=self.apply_y_range)
                    dpg.add_button(label="Zoom +", callback=self.zoom, user_data=0.5)
                    dpg.add_button(label="Zoom -", callback=self.zoom, user_data=2.0)
            dpg.add_text(
                "Pausar congela o gráfico; a aquisição e o registro continuam.",
                tag="monitor_notice",
                color=(170, 180, 195),
                wrap=1050,
            )
            for name, label in (("pendulum", "Haste"), ("motor", "Motor")):
                with dpg.plot(label=label, tag=f"{name}_plot", height=230, width=-1):
                    dpg.add_plot_axis(dpg.mvXAxis, label="Tempo (s)", tag=f"{name}_x", no_initial_fit=True)
                    dpg.add_plot_axis(dpg.mvYAxis, label="Ângulo (rad)", tag=f"{name}_y", no_initial_fit=True)
                    dpg.add_line_series([], [], tag=f"{name}_curve", parent=f"{name}_y")
            dpg.add_text("Use a roda do mouse para zoom e arraste para deslocar.", color=(170, 180, 195))

    def build_setting(self, name):
        default = getattr(BenchSettings(), name)
        label = SETTING_LABELS[name]
        tag = f"setting_{name}"
        if name == "filter_type":
            dpg.add_combo(
                list(FILTER_LABELS),
                tag=tag,
                default_value=next(iter(FILTER_LABELS)),
                label=label,
                width=200,
                callback=self.change_filter_type,
            )
            return
        if name.endswith("_reverse") or name == "telemetry_enabled":
            dpg.add_checkbox(label=label, tag=tag, default_value=bool(default))
            return
        lower, upper = SETTING_LIMITS[name]
        if name == "filter_order":
            upper = 3
        scale = SETTING_SCALES.get(name, 1)
        if scale != 1:
            step = 0.01 if name.endswith("_mv") else 1
            dpg.add_input_float(
                label=label,
                tag=tag,
                width=150,
                default_value=default / scale,
                min_value=lower / scale,
                max_value=upper / scale,
                format="%.3f",
                step=step,
                step_fast=step * 10,
                min_clamped=True,
                max_clamped=True,
                callback=self.update_filter_hint if name.endswith("_period_us") else None,
            )
        else:
            dpg.add_input_int(
                label=label,
                tag=tag,
                width=150,
                default_value=default,
                min_value=lower,
                max_value=upper,
                min_clamped=True,
                max_clamped=True,
                callback=self.update_filter_hint if "filter_" in name else None,
            )

    def build_encoders_tab(self):
        with dpg.child_window(border=False, width=-1, height=-72):
            dpg.add_text("Ajustes ativos ainda não recebidos.", tag="settings_status", wrap=1050)
            dpg.add_separator()
            self.build_setting("motor_supply_mv")
            dpg.add_text(
                "Informe a tensão da fonte conectada à MKS (12–24 V). Este campo não regula a fonte.",
                tag="supply_hint",
                wrap=1050,
                color=(170, 180, 195),
            )
            dpg.add_spacer(height=8)
            dpg.add_text("Aquisição")
            dpg.add_combo(
                list(MODE_LABELS),
                default_value="Analógico",
                tag="mode",
                label="Leitura do ângulo",
                width=150,
                callback=self.update_filter_hint,
            )
            self.build_setting("motor_period_us")
            self.build_setting("pendulum_period_us")
            dpg.add_spacer(height=8)
            with dpg.collapsing_header(label="Filtro analógico", tag="filter_panel"):
                for name in ("filter_type", "filter_order", "motor_filter_cutoff_hz", "pendulum_filter_cutoff_hz"):
                    self.build_setting(name)
                dpg.add_text(
                    "Tipo e ordem valem para ambos; cada encoder tem seu próprio corte.",
                    tag="filter_hint",
                    wrap=1050,
                    color=(170, 180, 195),
                )
                dpg.add_text("", tag="filter_validation", wrap=1050)
            dpg.add_spacer(height=8)
            with dpg.collapsing_header(label="Calibração", tag="calibration_panel"):
                dpg.add_text(
                    "Os limites de OUT correspondem a uma volta completa do sensor.", tag="calibration_hint", wrap=1050
                )
                with dpg.table(header_row=True, policy=dpg.mvTable_SizingStretchSame, borders_innerV=True):
                    dpg.add_table_column(label="Motor · REDUCED (10–90% VCC)")
                    dpg.add_table_column(label="Haste · FULL (0–100% VCC)")
                    with dpg.table_row():
                        for name in ("motor", "pendulum"):
                            with dpg.group():
                                for field in ("min_mv", "max_mv", "zero_mdeg", "reverse"):
                                    self.build_setting(f"{name}_{field}")
            dpg.add_spacer(height=8)
            with dpg.collapsing_header(label="Ajustes avançados", tag="settings_panel"):
                with dpg.table(header_row=True, policy=dpg.mvTable_SizingStretchSame):
                    dpg.add_table_column(label="Leitura analógica")
                    dpg.add_table_column(label="Comunicação")
                    with dpg.table_row():
                        with dpg.group():
                            for name in ("oversampling", "adc_vref_mv"):
                                self.build_setting(name)
                        with dpg.group():
                            for name in ("i2c_hz", "i2c_timeout_ms", "telemetry_period_ms", "telemetry_enabled"):
                                self.build_setting(name)
        with dpg.group(horizontal=True):
            dpg.add_button(
                label="Aplicar alterações", tag="apply_settings", callback=self.apply_settings, enabled=False
            )
            dpg.add_button(label="Salvar na placa", tag="save_settings", callback=self.save_settings, enabled=False)
            dpg.add_button(label="Recarregar da placa", tag="get_settings", callback=self.get_settings, enabled=False)
        dpg.add_text(
            "Aplicar vale nesta sessão. Salvar mantém os ajustes após reiniciar a placa.",
            tag="save_hint",
            color=(170, 180, 195),
            wrap=1050,
        )

    def build_diagnostics_tab(self):
        with dpg.child_window(border=False, width=-1, height=-1):
            dpg.add_text("Saúde dos sensores")
            dpg.add_text("Motor: aguardando diagnóstico da placa.", tag="motor_diagnostic", wrap=1050)
            dpg.add_text("Haste: aguardando diagnóstico da placa.", tag="pendulum_diagnostic", wrap=1050)
            dpg.add_separator()
            dpg.add_text("Aquisição e conexão")
            dpg.add_text("Aguardando leituras...", tag="sample_status", wrap=1050)
            dpg.add_separator()
            dpg.add_text(f"Registro CSV: {self.args.csv or 'desativado'}", tag="csv_status", wrap=1050)

    def resize_layout(self):
        size = (dpg.get_viewport_client_width(), dpg.get_viewport_client_height())
        if size == self.layout_size:
            return
        self.layout_size = size
        width = max(350, size[0] - 48)
        for tag in (
            "connection_status",
            "command_status",
            "settings_status",
            "monitor_notice",
            "save_hint",
            "calibration_hint",
            "filter_hint",
            "filter_validation",
            "supply_hint",
            "motor_diagnostic",
            "pendulum_diagnostic",
            "sample_status",
            "csv_status",
        ):
            dpg.configure_item(tag, wrap=width)
        # Reserva o espaço do cabeçalho e dos controles acima dos dois gráficos.
        plot_height = max(160, (size[1] - 300) // 2)
        for name in ("pendulum", "motor"):
            dpg.configure_item(f"{name}_plot", height=plot_height)

    def change_filter_type(self):
        fir = FILTER_LABELS[dpg.get_value("setting_filter_type")] == 1
        dpg.configure_item("setting_filter_order", min_value=2 if fir else 1, max_value=64 if fir else 3)
        dpg.set_value("setting_filter_order", 16 if fir else 1)
        self.update_filter_hint()

    def update_filter_hint(self):
        fir = FILTER_LABELS[dpg.get_value("setting_filter_type")] == 1
        order = dpg.get_value("setting_filter_order")
        if fir:
            motor_ms = dpg.get_value("setting_motor_period_us") * order / 2
            pendulum_ms = dpg.get_value("setting_pendulum_period_us") * order / 2
            hint = f"FIR: {order + 1} coeficientes. Atraso nominal: motor {motor_ms:g} ms · haste {pendulum_ms:g} ms."
        else:
            hint = "Tipo e ordem valem para ambos. IIR: ordens 1 a 3; cada corte corresponde a −3 dB."
        dpg.set_value("filter_hint", hint)
        try:
            self.read_settings_form()
            message = (
                "O modo I2C usa a leitura direta, sem este filtro."
                if dpg.get_value("mode") == "I2C"
                else "Filtro válido para os dois intervalos de aquisição."
            )
            color = (170, 180, 195)
        except ValueError as error:
            message, color = str(error), (245, 180, 105)
        dpg.set_value("filter_validation", message)
        dpg.configure_item("filter_validation", color=color)

    def update_sensor_summary(self, sample=None):
        for name in ("pendulum", "motor"):
            valid = sample is not None and getattr(sample, f"{name}_valid")
            reading = f"{getattr(sample, f'{name}_angle_rad'):.3f} rad" if valid else "— rad"
            if valid:
                state = "Leitura válida"
            elif sample is None:
                state = "Aguardando leitura"
            else:
                state = "Leitura inválida · veja Diagnóstico"
            diagnostic = self.diagnostics.get(name)
            if (
                sample
                and diagnostic
                and diagnostic.read_mode == sample.read_mode
                and diagnostic.error == getattr(sample, f"{name}_error")
            ):
                state = diagnostic_summary(diagnostic)
            color = (120, 215, 155) if valid else (170, 180, 195) if sample is None else (245, 180, 105)
            dpg.set_value(f"{name}_reading", reading)
            dpg.set_value(f"{name}_state", state)
            dpg.configure_item(f"{name}_state", color=color)

    def change_follow(self, sender=None, app_data=None):
        if not dpg.get_value("follow"):
            for name in ("pendulum", "motor"):
                dpg.set_axis_limits_auto(f"{name}_x")
        self.dirty = True

    def manual_view(self, sender=None, app_data=None):
        if any(dpg.is_item_hovered(f"{name}_plot") for name in ("pendulum", "motor")):
            dpg.set_value("follow", False)
            self.change_follow()

    def toggle_pause(self):
        self.paused = not self.paused
        dpg.configure_item("pause", label="Retomar gráfico" if self.paused else "Pausar gráfico")
        message = "Gráfico pausado; recepção e CSV continuam." if self.paused else "Gráfico retomado."
        dpg.set_value("monitor_notice", message)
        self.dirty = True

    def change_window(self):
        dpg.set_value("follow", True)
        self.dirty = True

    def reset_view(self):
        dpg.set_value("follow", True)
        dpg.set_value("y_min", -0.15)
        dpg.set_value("y_max", math.tau + 0.15)
        self.apply_y_range()
        self.dirty = True

    def apply_y_range(self):
        lower, upper = dpg.get_value("y_min"), dpg.get_value("y_max")
        if not math.isfinite(lower) or not math.isfinite(upper) or lower >= upper:
            dpg.set_value("command_status", "Escala inválida: mínimo e máximo devem ser finitos e mínimo < máximo.")
            return
        for name in ("pendulum", "motor"):
            dpg.set_axis_limits(f"{name}_y", lower, upper)
            # Libera os limites para a interação do mouse após aplicar a escala.
            self.axes_to_release[f"{name}_y"] = 2
        self.dirty = True

    def zoom(self, sender, app_data, factor):
        dpg.set_value("follow", False)
        for name in ("pendulum", "motor"):
            for axis in ("x", "y"):
                tag = f"{name}_{axis}"
                lower, upper = dpg.get_axis_limits(tag)
                center = (lower + upper) / 2
                half_span = max((upper - lower) * factor / 2, 1e-6)
                dpg.set_axis_limits(tag, center - half_span, center + half_span)
        # Os limites aplicados são liberados no próximo quadro, após o desenho.
        for name in ("pendulum", "motor"):
            for axis in ("x", "y"):
                self.axes_to_release[f"{name}_{axis}"] = 2

    def after_render(self):
        # ImPlot cria os eixos no primeiro desenho; manter limites por dois quadros.
        for axis, frames in list(self.axes_to_release.items()):
            if frames == 1:
                dpg.set_axis_limits_auto(axis)
                del self.axes_to_release[axis]
            else:
                self.axes_to_release[axis] = frames - 1

    def clear_history(self):
        self.history.clear()
        for name in ("pendulum", "motor"):
            dpg.set_value(f"{name}_curve", [[], []])
        self.dirty = True

    def write_settings_form(self, settings):
        label = next(label for label, mode in MODE_LABELS.items() if mode == settings.read_mode)
        dpg.set_value("mode", label)
        for name in SETTING_LABELS:
            value = getattr(settings, name)
            if name == "filter_type":
                value = next(label for label, kind in FILTER_LABELS.items() if kind == value)
            elif name.endswith("_reverse") or name == "telemetry_enabled":
                value = bool(value)
            elif name in SETTING_SCALES:
                value /= SETTING_SCALES[name]
            dpg.set_value(f"setting_{name}", value)
        fir = settings.filter_type == 1
        dpg.configure_item("setting_filter_order", min_value=2 if fir else 1, max_value=64 if fir else 3)
        self.update_filter_hint()

    def read_settings_form(self):
        values = {}
        for name in SETTINGS_FIELDS[1:]:
            value = dpg.get_value(f"setting_{name}")
            if name == "filter_type":
                values[name] = FILTER_LABELS[value]
                continue
            if not math.isfinite(value):
                raise ValueError(f"{SETTING_LABELS[name]}: informe um valor finito")
            values[name] = int(round(value * SETTING_SCALES.get(name, 1)))
        settings = BenchSettings(read_mode=MODE_LABELS[dpg.get_value("mode")], **values)
        validate_settings(settings)
        return settings

    def configure_settings_buttons(self):
        idle = self.connected and self.request_action is None
        dpg.configure_item("get_settings", enabled=idle)
        for tag in ("apply_settings", "save_settings"):
            dpg.configure_item(tag, enabled=idle and self.active_settings is not None)

    def send_request(self, action, settings=None):
        if not self.connected or self.request_action is not None:
            return
        request_id = (self.request_id + 1) & 0xFFFFFFFF
        try:
            self.commands.put_nowait(settings_command(request_id, action, settings))
        except (Full, ValueError) as error:
            dpg.set_value("command_status", f"Pedido não enviado: {error}")
            return
        self.request_id = request_id
        self.request_action = action
        timeout_s = COMMAND_TIMEOUT_S
        if action == "SET":
            # OUTS: até três transações por sensor; I2C lê também STATUS e ANGLE.
            transactions = 10 if settings.read_mode == "I2C" else 6
            timeout_s = max(timeout_s, transactions * settings.i2c_timeout_ms / 1000 + 1)
        self.request_deadline_s = time.monotonic() + timeout_s
        self.configure_settings_buttons()
        dpg.set_value("command_status", "Aguardando confirmação da placa...")

    def get_settings(self):
        self.send_request("GET")

    def apply_settings(self):
        if self.active_settings is None:
            return
        try:
            settings = self.read_settings_form()
        except ValueError as error:
            dpg.set_value("command_status", f"Ajustes inválidos: {error}")
            return
        if settings == self.active_settings:
            dpg.set_value("command_status", "Esses ajustes já estão aplicados.")
            return
        self.send_request("SET", settings)

    def save_settings(self):
        if self.active_settings is None:
            return
        try:
            if self.read_settings_form() != self.active_settings:
                raise ValueError("Aplique os campos editados antes de salvar na placa")
        except ValueError as error:
            dpg.set_value("command_status", str(error))
            return
        self.send_request("SAVE")

    def finish_request(self, message):
        self.request_action = None
        dpg.set_value("command_status", message)
        self.configure_settings_buttons()

    def receive_settings(self, settings, show_form):
        if self.active_settings is not None and settings != self.active_settings:
            self.clear_diagnostics()
            self.history.clear()
            self.latest = None
            self.update_sensor_summary()
            # Descarta cópias anteriores à confirmação; o CSV permanece completo.
            while True:
                try:
                    item = self.pending.get_nowait()
                except Empty:
                    break
                if isinstance(item, Exception):
                    self.pending.put_nowait(item)
                    break
            self.dirty = True
        self.active_settings = settings
        if show_form:
            self.write_settings_form(settings)
        mode = "analógica" if settings.read_mode == "ANALOG" else "I2C"
        enabled = "ativa" if settings.telemetry_enabled else "desativada"
        filter_label = "IIR" if settings.filter_type == 0 else "FIR"
        active_filter = (
            f"{filter_label} ordem {settings.filter_order} · motor {settings.motor_filter_cutoff_hz} Hz · "
            f"haste {settings.pendulum_filter_cutoff_hz} Hz"
            if settings.read_mode == "ANALOG"
            else "sem filtro"
        )
        dpg.set_value("active_mode", f"Leitura: {mode} · {active_filter}")
        dpg.set_value(
            "settings_status",
            f"Na placa: fonte {settings.motor_supply_mv / 1000:g} V · "
            f"motor {settings.motor_period_us / 1000:g} ms · "
            f"haste {settings.pendulum_period_us / 1000:g} ms · "
            f"transmissão {enabled}, {settings.telemetry_period_ms} ms",
        )
        if not settings.telemetry_enabled:
            dpg.set_value(
                "monitor_notice", "Envio de leituras desativado na placa. Reative nos ajustes avançados de Encoders."
            )
        elif not self.paused:
            dpg.set_value("monitor_notice", "Pausar congela o gráfico; a aquisição e o registro continuam.")
        self.configure_settings_buttons()

    def clear_diagnostics(self):
        self.last_diagnostic_s = 0.0
        self.diagnostics.clear()
        for name, label in (("motor", "Motor"), ("pendulum", "Haste")):
            dpg.set_value(f"{name}_diagnostic", f"{label}: aguardando diagnóstico da placa.")
        self.update_sensor_summary(self.latest[0] if self.latest else None)

    def show_ports(self, results):
        dpg.delete_item("ports", children_only=True)
        labels = {
            "firmware": "Firmware detectado",
            "empty": "Sem telemetria compatível",
            "busy": "Ocupada ou indisponível",
        }
        for result in results:
            with dpg.group(parent="ports", horizontal=True):
                dpg.add_text(f"{result.device}: {result.description} — {labels[result.status]}")
                if result.status == "firmware":
                    dpg.add_button(label="Conectar", callback=self.choose_port, user_data=result.device)
        matching = sum(result.status == "firmware" for result in results)
        if matching > 1:
            dpg.add_button(label="Buscar novamente", parent="ports", callback=self.choose_port, user_data="__rescan__")
        message = (
            "Selecione uma placa."
            if matching > 1
            else "Conectando..."
            if matching == 1
            else "Sem firmware compatível. A busca continuará automaticamente."
        )
        dpg.set_value("connection_status", message)

    def choose_port(self, sender, app_data, device):
        if not self.connected:
            self.selected_port.put(device)
            dpg.delete_item("ports", children_only=True)

    def update(self):
        self.resize_layout()
        now_s = time.monotonic()
        while True:
            try:
                kind, value = self.messages.get_nowait()
            except Empty:
                break
            if kind == "search":
                dpg.set_value("connection_status", value)
            elif kind == "ports":
                self.show_ports(value)
            elif kind == "connected":
                self.connected = True
                self.clear_diagnostics()
                self.last_received_s = now_s
                dpg.delete_item("ports", children_only=True)
                dpg.set_value("connection_status", f"Conectado: {value}")
                self.get_settings()
            elif kind == "diagnostic":
                if self.active_settings is None or value.read_mode == self.active_settings.read_mode:
                    self.last_diagnostic_s = now_s
                    self.diagnostics[value.sensor.lower()] = value
                    dpg.set_value(f"{value.sensor.lower()}_diagnostic", diagnostic_text(value))
                    self.update_sensor_summary(self.latest[0] if self.latest else None)
            elif kind == "reply":
                if value.action == "STATUS":
                    if self.request_action is None or self.active_settings is None:
                        show_form = self.active_settings is None or value.settings != self.active_settings
                        self.receive_settings(value.settings, show_form)
                elif value.request_id == self.request_id and value.action == self.request_action:
                    if value.status == "OK":
                        self.receive_settings(value.settings, True)
                        message = {
                            "GET": "Ajustes ativos lidos da placa.",
                            "SET": "Ajustes de aquisição confirmados. Confira o diagnóstico dos sensores.",
                            "SAVE": "Ajustes salvos na placa; serão restaurados no próximo boot.",
                        }[value.action]
                        self.finish_request(message)
                    else:
                        message = {
                            "BUSY": "Placa ocupada. Tente novamente.",
                            "INVALID": "A placa rejeitou os ajustes; confira faixas e tensões mínima/máxima.",
                            "ERROR": "A placa não conseguiu preparar os recursos ou salvar os ajustes.",
                        }
                        self.finish_request(message[value.status])
        while True:
            try:
                item = self.pending.get_nowait()
            except Empty:
                break
            if isinstance(item, Exception):
                self.connected = False
                self.latest = None
                self.clear_diagnostics()
                self.finish_request(f"Falha na bancada: {item}. Feche a janela e tente novamente.")
                dpg.set_value("connection_status", "Conexão encerrada.")
                dpg.set_value("active_mode", "Leitura: desconectada")
                dpg.set_value("monitor_notice", "Conexão encerrada. Reabra a bancada para conectar novamente.")
                continue
            sample, stats = item
            if self.latest and sample.time_us < self.latest[0].time_us:
                self.history.clear()
                self.clear_diagnostics()
                self.active_settings = None
                self.finish_request("A placa reiniciou. Relendo os ajustes salvos...")
                self.get_settings()
            self.latest = item
            self.update_sensor_summary(sample)
            self.history.append(sample)
            self.last_received_s = now_s
            self.dirty = True
            dpg.set_value("sample_status", status_text(sample, stats))
        if self.request_action is not None and now_s >= self.request_deadline_s:
            self.finish_request("Sem confirmação. Confira a conexão e o firmware com protocolo de configuração v3.")
        if self.last_diagnostic_s and now_s - self.last_diagnostic_s > 3:
            self.clear_diagnostics()
        if self.active_settings is not None and not self.active_settings.telemetry_enabled:
            dpg.set_value("sample_status", "Transmissão de ângulos desativada. Aquisição e comandos continuam ativos.")
        if (
            self.connected
            and now_s - self.last_received_s > 2
            and (self.active_settings is None or self.active_settings.telemetry_enabled)
            and now_s - self.last_received_s
            > (self.active_settings.telemetry_period_ms / 1000 + 2 if self.active_settings else 2)
        ):
            dpg.set_value("sample_status", "Sem telemetria válida há mais de 2 s. Verifique a placa e a conexão.")
            self.update_sensor_summary()
            dpg.set_value("monitor_notice", "Sem leituras recentes. Verifique a placa e a conexão.")
        if self.dirty and not self.paused and now_s - self.last_plot_s >= 0.04:
            for name in ("pendulum", "motor"):
                dpg.set_value(f"{name}_curve", curve_data(self.history, name))
            if self.latest and dpg.get_value("follow"):
                end_s = self.latest[0].time_us / 1e6
                window_s = dpg.get_value("window_s")
                if not math.isfinite(window_s) or window_s <= 0:
                    window_s = self.args.window
                    dpg.set_value("window_s", window_s)
                for name in ("pendulum", "motor"):
                    dpg.set_axis_limits(f"{name}_x", max(0, end_s - window_s), max(window_s, end_s))
            self.last_plot_s = now_s
            self.dirty = False


def watch_gui(args):
    dpg.create_context()
    bench = BenchWindow(args)
    worker = threading.Thread(
        target=run_session,
        args=(args, bench.pending, bench.commands, bench.messages, bench.selected_port, bench.stop),
        daemon=True,
    )
    try:
        # Todos os callbacks rodam na mesma thread do histórico e dos widgets.
        dpg.configure_app(manual_callback_management=True)
        dpg.create_viewport(
            title="pendulum_bench — bancada do pêndulo",
            width=1180,
            height=880,
            min_width=850,
            min_height=650,
            vsync=True,
        )
        bench.build()
        dpg.setup_dearpygui()
        dpg.set_primary_window("bench", True)
        dpg.show_viewport()
        dpg.render_dearpygui_frame()
        bench.after_render()
        print("Interface aberta. Feche a janela ou use Ctrl+C para encerrar.", flush=True)
        worker.start()
        while dpg.is_dearpygui_running():
            dpg.run_callbacks(dpg.get_callback_queue())
            bench.update()
            dpg.render_dearpygui_frame()
            bench.after_render()
            time.sleep(0.01)
    finally:
        bench.stop.set()
        if worker.ident is not None:
            worker.join(timeout=2)
        dpg.destroy_context()


if __name__ == "__main__":
    # Argumentos enviados pelo processo supervisor.
    options = json.loads(sys.argv[1])
    if options["csv"]:
        options["csv"] = Path(options["csv"])
    watch_gui(SimpleNamespace(**options))
