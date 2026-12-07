"""Janela da bancada: conexão, comandos dos encoders e gráficos interativos."""

import json
import math
import re
import sys
import time
import unicodedata
from collections import deque
from dataclasses import fields, is_dataclass, replace
from pathlib import Path
from types import SimpleNamespace

import dearpygui.dearpygui as dpg

from .agent_bridge import (AGENT_PROTOCOL_VERSION, DEFAULT_AGENT_HOST, DEFAULT_AGENT_PORT,
                           AgentBridge)
from . import bench_theme as theme_module
from .bench_icon import install_window_properties
from .bench_theme import (ACCENT, ACTIVE, DANGER_ACTIVE, DANGER_BG, DANGER_HOVER, ERROR,
                          MUTED, PANEL, RAW, ROUTINE_ACTIVE, ROUTINE_BG, ROUTINE_HOVER,
                          SECONDARY, VALID, WARNING, bind_bench_fonts, bind_bench_theme)
from .control import (FAULT_LABELS, STAGE_LABELS, calibration_text, motor_diagnostic_text,
                     motor_drive_text, current_sense_text, inductance_text)
from .lqr import calibrate_stops
from .diagnostics import diagnostic_summary, diagnostic_text, magnet_warning, system_diagnostic_text
from .settings import SETTING_LIMITS, BenchSettings, minimum_fir_order, validate_settings
from .stream import status_text
from .session import (CONNECTION_DISCONNECTED, CONTROL_ACTIONS, ROUTINE_CENTER_STOPS,
                      ROUTINE_ENCODER_CALIBRATION, ROUTINE_LQR_CALIBRATION,
                      ROUTINE_VERTICAL_CENTER, BenchSession, BenchState,
                      alignment_block_reason, lqr_guard_reason)
from .plot_data import curves_data
from .settings_view import (SETTING_LABELS, SETTING_SCALES, SETTING_STEPS, DRIVER_SETTINGS,
                            FILTER_TYPE_LABELS, LQR_SETTINGS, MOTOR_SETTINGS, READ_MODE_LABELS,
                            settings_to_form, form_to_settings)
from .twin_panel import MODE_LIVE, TwinPanel
from .motion import (MODE_LABELS as MOTOR_MODE_LABELS, MotorCommand, motion_text,
                     dial_point, dial_angle, dial_target_position, available_torque_unm, validate_motor_command)

# Largura da coluna do gêmeo: ao vivo, o status fica abaixo do desenho e a coluna
# só precisa do desenho. Reprodução tem campos largos e pede ~500 px.
TWIN_COLUMN_WIDTH = 320
TWIN_COLUMN_WIDTH_OFFLINE = 510
MONITOR_COLUMN_GAP = 8
PLOT_GAP = 8
PLOT_AXIS_MARGIN = 32
PLOT_OPTIONS_MIN_WIDTH = 200
CURVE_LABELS = {"raw_curve": "Antes do filtro", "curve": "Após o filtro", "i2c_curve": "I2C"}
# Na faixa de exibição o nome fica curto e a cor identifica a série no gráfico.
CURVE_SHORT_LABELS = {"raw_curve": "Antes", "curve": "Após", "i2c_curve": "I2C"}
CURVE_COLORS = {"raw_curve": RAW, "i2c_curve": VALID, "curve": ACCENT}
APP_TITLE = "bench — bancada do pêndulo"
CURVE_SERIES = (("raw_curve", "raw"), ("curve", "filtered"), ("i2c_curve", "i2c"))
# Nomes usados nos widgets; o rótulo de exibição vem de control.CALIBRATION_ENCODERS.
CALIBRATION_NAMES = ("motor", "pendulum")
# Cobertura mínima para concluir a volta completa. O firmware exige 0,44 da
# volta para a haste (158,4°, por causa do anteparo); exigir 160° na interface
# deixa margem para o arredondamento do valor exibido.
CALIBRATION_FINISH_MIN_COVERAGE_DEG = 160

# Botões que iniciam rotinas longas e recebem o visual de alternância enquanto rodam.
MOTOR_TEST_BUTTONS = {"CALIBRATE": "calibrate_motor", "MEASURE_RL": "measure_rl",
                      "MEASURE_KV": "measure_kv", "TEST_DRIVE": "test_drive"}
ROUTINE_BUTTONS = ("start_lqr_calibration", "start_vertical_center",
                   "start_center_calibration", "motor_calibrate", "pendulum_calibrate",
                   "pendulum_calibrate_center", "calibrate_motor",
                   "measure_rl", "measure_kv", "test_drive")

_LINK_ERROR_PREFIX = re.compile(r"^[\w.]+(?:Error|Exception):\s*")


def search_key(text):
    """Minúsculas e sem acento para comparar rótulos de ajuste."""
    lowered = unicodedata.normalize("NFKD", text.casefold())
    return "".join(char for char in lowered if not unicodedata.combining(char))


def link_error_text(message):
    """Remove o tipo da exceção para o operador ver apenas a causa."""
    cause = _LINK_ERROR_PREFIX.sub("", message or "").strip()
    return cause or "erro desconhecido"


# A ponte do agente só existe enquanto a GUI está aberta; os limites evitam
# respostas grandes e mantêm cada quadro curto.
AGENT_SAMPLE_LIMIT = 600
AGENT_PENDING_LIMIT = 8


def _agent_value(value):
    """Converte dataclasses e tuplas do estado em valores serializáveis em JSON."""
    if is_dataclass(value) and not isinstance(value, type):
        return {field.name: _agent_value(getattr(value, field.name)) for field in fields(value)}
    if isinstance(value, dict):
        return {str(key): _agent_value(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_agent_value(item) for item in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def _agent_calibration_update(update):
    """Resumo serializável da calibração automática (o modelo não vai no status)."""
    if update is None:
        return None
    return {"active": update.active, "phase": update.phase,
            "progress": update.progress, "message": update.message}


def _agent_sample(sample):
    """Amostra do histórico com as idades que a GUI calcula para os encoders."""
    if sample is None:
        return None
    data = _agent_value(sample)
    data["pendulum_age_ms"] = sample.pendulum_age_ms
    data["motor_age_ms"] = sample.motor_age_ms
    return data


class BenchWindow:
    """Controles e histórico da bancada."""

    def __init__(self, args, session=None):
        self.args = args
        self.session = session if session is not None else BenchSession(
            port=getattr(args, "port", None), baud=getattr(args, "baud", 921600),
            csv_path=getattr(args, "csv", None), raw_log_path=getattr(args, "raw_log", None))
        self.presented_state = BenchState()
        self.twin_panel = TwinPanel()
        self.history = deque(maxlen=60000)  # 60000 amostras: 300 s a 200 Hz, 120 s a 500 Hz.
        # A velocidade filtrada do controle chega a 20 Hz, separada da telemetria.
        self.control_history = deque(maxlen=12000)
        self.latest = None
        self.last_received_s = time.monotonic()
        self.last_plot_s = 0.0
        self.connected = False
        self.paused = False
        # Fim do trecho congelado pela pausa, para habilitar uma curva durante
        # a pausa sem incluir amostras recebidas depois dela.
        self.paused_end_s = None
        self.request_action = None
        self.active_settings = None
        self.dirty = False
        self.axes_to_release = {}
        self.auto_y_suspended = set()
        self.last_diagnostic_s = 0.0
        self.diagnostics = {}
        # Busca de ajustes: termo atual, ocorrência destacada e rolagem pendente.
        self.search_term = ""
        self.search_index = 0
        self.search_hit = None
        self.search_scroll_frames = 0
        self.layout_size = (0, 0)
        self.header_wraps = None
        # Estado publicado pela placa; a GUI não acumula amostras nem calcula.
        self.calibration_status = None
        self.encoder_calibration_active = False
        self.calibration_tag = None
        self.calibration_encoder = 0
        self.control_status = None
        self.motion_status = None
        self.motion_torque_initialized = False
        self.dial_target_angle_rad = None
        self.motion_origin_angle_rad = None
        self.dial_dragging = False
        self.last_motor_drive_s = 0
        self.motor_result = None
        self.motor_diagnostic = None
        self.motor_drive_diagnostic = None
        self.discarded_changes = False
        self.center_capture_start_us = None
        self.vertical_center_calibration = None
        self.lqr_calibrating = False
        self.active_test_tag = None
        self.active_test_seen = False
        self.active_test_since = 0.0
        self.lqr_enable_confirmed = False
        self.alignment_calibration_pending = False
        self.balance_status = None
        self.visible_plots = set()
        self.agent_bridge = None
        self.last_theme_check_s = 0.0
        self.window_identity_done = False
        self.window_identity_attempts = 0

    def build(self):
        # A paleta inicial segue o tema do sistema (ponte/arquivo, gsettings,
        # GTK ou XSETTINGS); sem fonte, cai no escuro.
        theme_module.set_palette(theme_module.detect_system_theme())
        bind_bench_theme(force=True)
        bind_bench_fonts()
        self.create_color_themes()
        with dpg.window(tag="bench", label="bench", no_scrollbar=True, no_scroll_with_mouse=True):
            self.build_header()
            with dpg.group(tag="ports"):
                pass
            with dpg.child_window(tag="workspace_content", border=False, width=-1, height=-1,
                                  no_scrollbar=True, no_scroll_with_mouse=True):
                with dpg.tab_bar(tag="bench_tabs"):
                    with dpg.tab(label="Bancada", tag="monitor_tab"):
                        self.build_monitor_tab()
                    with dpg.tab(label="Configuração e calibração", tag="config_tab"):
                        self.build_config_tab()
                    with dpg.tab(label="Diagnóstico", tag="diagnostics_tab"):
                        self.build_diagnostics_tab()
        with dpg.handler_registry(tag="bench_handlers"):
            dpg.add_key_press_handler(key=dpg.mvKey_F, callback=self.focus_settings_search)
            dpg.add_mouse_wheel_handler(callback=self.manual_view)
            dpg.add_mouse_drag_handler(button=dpg.mvMouseButton_Left, threshold=4,
                                       callback=self.manual_view)
            dpg.add_mouse_drag_handler(button=dpg.mvMouseButton_Right, threshold=4,
                                       callback=self.manual_view)
            dpg.add_mouse_double_click_handler(button=dpg.mvMouseButton_Left,
                                               callback=self.refit_hovered_plot)
            dpg.add_mouse_click_handler(button=dpg.mvMouseButton_Left, callback=self.begin_motor_dial_drag)
            dpg.add_mouse_drag_handler(button=dpg.mvMouseButton_Left, threshold=0,
                                       callback=self.drag_motor_dial)
            dpg.add_mouse_release_handler(button=dpg.mvMouseButton_Left, callback=self.end_motor_dial_drag)
        dpg.bind_item_theme("stop_motor", "stop_theme")
        for suffix in CURVE_COLORS:
            for name in ("pendulum", "motor"):
                dpg.bind_item_theme(f"{name}_{suffix}", f"{suffix}_line_theme")
        self.reset_view()

    def create_color_themes(self):
        """Cria (ou recria) os temas de cor locais a partir da paleta ativa."""
        tags = ["routine_active_theme", "search_hit_theme", "stop_theme"]
        for kind in ("label", "line"):
            tags.extend(f"{suffix}_{kind}_theme" for suffix in CURVE_COLORS)
        for tag in tags:
            if dpg.does_alias_exist(tag):
                dpg.delete_item(tag)
                if dpg.does_alias_exist(tag):
                    dpg.remove_alias(tag)
        with dpg.theme(tag="routine_active_theme"):
            with dpg.theme_component(dpg.mvButton):
                dpg.add_theme_color(dpg.mvThemeCol_Button, ROUTINE_BG)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered, ROUTINE_HOVER)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonActive, ROUTINE_ACTIVE)
        # A cor de cada série vale para o seletor de curvas e para a linha.
        for suffix, color in CURVE_COLORS.items():
            with dpg.theme(tag=f"{suffix}_label_theme"):
                with dpg.theme_component(dpg.mvCheckbox):
                    dpg.add_theme_color(dpg.mvThemeCol_Text, color)
            with dpg.theme(tag=f"{suffix}_line_theme"):
                with dpg.theme_component(dpg.mvLineSeries):
                    dpg.add_theme_color(dpg.mvPlotCol_Line, color,
                                        category=dpg.mvThemeCat_Plots)
                    dpg.add_theme_style(dpg.mvPlotStyleVar_LineWeight,
                                        1.75 if suffix == "curve" else 1,
                                        category=dpg.mvThemeCat_Plots)
        with dpg.theme(tag="search_hit_theme"):
            for kind in (dpg.mvInputInt, dpg.mvInputFloat, dpg.mvCombo):
                with dpg.theme_component(kind):
                    dpg.add_theme_color(dpg.mvThemeCol_FrameBg, ACTIVE)
            with dpg.theme_component(dpg.mvCheckbox):
                dpg.add_theme_color(dpg.mvThemeCol_Text, ACCENT)
        with dpg.theme(tag="stop_theme"):
            with dpg.theme_component(dpg.mvButton):
                dpg.add_theme_color(dpg.mvThemeCol_Button, DANGER_BG)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered, DANGER_HOVER)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonActive, DANGER_ACTIVE)

    def rebuild_color_themes(self):
        """Recria e reaplica os temas de cor depois de trocar a paleta."""
        self.create_color_themes()
        dpg.bind_item_theme("stop_motor", "stop_theme")
        for suffix in CURVE_COLORS:
            for name in ("pendulum", "motor"):
                dpg.bind_item_theme(f"{name}_{suffix}", f"{suffix}_line_theme")
                dpg.bind_item_theme(f"{name}_show_{suffix}", f"{suffix}_label_theme")

    @staticmethod
    def _rgb(value):
        """Normaliza uma cor do DPG (0..255 ou 0..1) para (r, g, b) inteiros."""
        try:
            components = [float(component) for component in list(value)[:3]]
        except (TypeError, ValueError):
            return None
        if len(components) < 3:
            return None
        if max(components) <= 1.0:
            components = [component * 255.0 for component in components]
        return tuple(int(round(component)) for component in components)

    def remap_item_colors(self, previous):
        """Atualiza as cores explícitas dos itens já criados para a paleta nova."""
        current = theme_module.snapshot()
        mapping = {tuple(previous[token]): current[token] for token in previous}
        def walk(tag):
            try:
                configuration = dpg.get_item_configuration(tag)
            except Exception:  # noqa: BLE001 - itens sem configuração pública
                configuration = None
            if isinstance(configuration, dict):
                updates = {}
                for key in ("color", "fill", "background_color", "border_color"):
                    value = configuration.get(key)
                    rgb = self._rgb(value) if value is not None else None
                    new = mapping.get(rgb) if rgb is not None else None
                    if new is None:
                        continue
                    # O DPG devolve a cor como floats 0..1, mas configure_item
                    # espera componentes 0..255, inclusive o alfa (1,0 em vez
                    # de 255 deixa o texto quase transparente).
                    alpha = float(value[3]) if len(value) >= 4 else 1.0
                    alpha_byte = int(round(alpha * 255.0)) if alpha <= 1.0 else int(round(alpha))
                    updates[key] = [int(component) for component in new] + [alpha_byte]
                if updates:
                    try:
                        dpg.configure_item(tag, **updates)
                    except Exception:  # noqa: BLE001 - item pode já ter sido removido
                        pass
            for slot in (1, 2):
                try:
                    children = dpg.get_item_children(tag, slot) or []
                except Exception:  # noqa: BLE001 - item sem filhos consultáveis
                    children = []
                for child in children:
                    walk(child)
        for root_tag in ("bench", "bench_handlers"):
            if dpg.does_alias_exist(root_tag):
                walk(root_tag)

    def apply_theme(self, name):
        """Troca a paleta e propaga a mudança para temas e itens existentes."""
        previous = theme_module.apply_theme(name)
        self.rebuild_color_themes()
        self.remap_item_colors(previous)
        self.dirty = True

    def poll_system_theme(self, now_s):
        """Segue o tema do sistema, verificando a fonte a cada 1,5 s."""
        if now_s - self.last_theme_check_s < 1.5:
            return
        self.last_theme_check_s = now_s
        detected = theme_module.detect_system_theme()
        if detected and detected != theme_module.current_name():
            self.apply_theme(detected)

    def apply_window_identity(self):
        """Aplica nome 'bench' e ícone do pêndulo à janela do sistema."""
        if self.window_identity_done:
            return
        if install_window_properties(APP_TITLE):
            self.window_identity_done = True

    def build_header(self):
        with dpg.group(tag="top_bar"):
            with dpg.table(tag="top_bar_table", header_row=False,
                           policy=dpg.mvTable_SizingStretchProp,
                           borders_innerH=False, borders_innerV=False):
                dpg.add_table_column(init_width_or_weight=1.0)
                dpg.add_table_column(width_fixed=True, init_width_or_weight=140)
                with dpg.table_row(tag="top_bar_row"):
                    with dpg.group(tag="top_bar_left"):
                        with dpg.group(horizontal=True, tag="top_status"):
                            dpg.add_text("Procurando a placa...", tag="connection_status", wrap=0)
                            dpg.add_text("Leitura: aguardando", tag="active_mode",
                                         color=SECONDARY)
                        with dpg.group(horizontal=True, tag="board_toolbar"):
                            dpg.add_button(label="Aplicar alterações", tag="apply_settings",
                                           callback=self.apply_settings, enabled=False)
                            dpg.add_button(label="Gravar ajustes na placa", tag="save_settings",
                                           callback=self.save_settings, enabled=False)
                            dpg.add_button(label="Recarregar da placa", tag="get_settings",
                                           callback=self.get_settings, enabled=False)
                            dpg.add_button(label="Reconectar", tag="reconnect",
                                           callback=self.reconnect, enabled=False)
                            dpg.add_text("", tag="toolbar_hint", wrap=0,
                                         color=ERROR)
                        with dpg.group(horizontal=True, tag="top_hints"):
                            dpg.add_text("", tag="quick_hint", wrap=0,
                                         color=ERROR)
                            dpg.add_text("", tag="save_hint", color=SECONDARY, wrap=0)
                        dpg.add_text("Aguardando a placa.", tag="command_status", wrap=0,
                                     color=SECONDARY)
                    with dpg.group(tag="command_bar"):
                        dpg.add_button(label="Parar motor", tag="stop_motor", width=130,
                                       enabled=False,
                                       callback=lambda: self.request_control("DISABLE"))
                        dpg.add_button(label="Armar motor", tag="quick_arm", width=130,
                                       enabled=False,
                                       callback=lambda: self.request_control("ARM"))
                        dpg.add_button(label="Ativar controle", tag="quick_enable", width=130,
                                       enabled=False,
                                       callback=lambda: self.request_control("ENABLE"))

    def build_monitor_tab(self):
        with dpg.child_window(tag="monitor_content", border=False, width=-1, height=-1):
            # Resumo dos encoders e controles dos gráficos dividem a faixa acima
            # das colunas, deixando a coluna dos gráficos dedicada aos dois desenhos.
            with dpg.group(tag="monitor_strip"):
                with dpg.group(tag="monitor_strip_status", horizontal=True):
                    self.build_sensor_summary()
                    dpg.add_text("", tag="monitor_notice", color=SECONDARY,
                                 wrap=0)
                with dpg.group(tag="monitor_plot_strip", horizontal=True):
                    self.build_plot_controls()
                    self.build_curve_toggles()
                    self.build_plot_options()
            with dpg.group(tag="monitor_main"):
                with dpg.child_window(tag="monitor_twin_column", border=False, width=620,
                                      height=520):
                    self.twin_panel.build()
                with dpg.child_window(tag="monitor_plot_column", border=False, width=-1,
                                      height=520):
                    with dpg.group(horizontal=True, tag="monitor_plot_pair"):
                        for name, label in (("pendulum", "Ângulo da haste"),
                                            ("motor", "Velocidade do motor")):
                            with dpg.plot(label=label, tag=f"{name}_plot", height=200, width=-1):
                                dpg.add_plot_axis(dpg.mvXAxis, label="Tempo (s)",
                                                  tag=f"{name}_x", no_initial_fit=True)
                                dpg.add_plot_axis(
                                    dpg.mvYAxis,
                                    label=("Ângulo (rad)" if name == "pendulum"
                                           else "Velocidade (rad/s)"),
                                    tag=f"{name}_y", auto_fit=True, range_fit=True)
                                if name == "pendulum":
                                    # Eixo à direita em graus; espelha o eixo em rad.
                                    dpg.add_plot_axis(dpg.mvYAxis, label="Ângulo (°)",
                                                      tag="pendulum_deg_y", opposite=True,
                                                      no_initial_fit=True)
                                # Desenha a curva filtrada por último quando as leituras coincidem.
                                for suffix in CURVE_COLORS:
                                    dpg.add_line_series([], [], label=CURVE_LABELS[suffix],
                                                        tag=f"{name}_{suffix}", parent=f"{name}_y",
                                                        show=suffix != "raw_curve")

    def build_plot_controls(self):
        """Pausa, janela e limite do histórico em uma única faixa."""
        with dpg.group(tag="monitor_plot_controls", horizontal=True):
            dpg.add_button(label="Pausar", tag="pause", width=80, callback=self.toggle_pause)
            dpg.add_checkbox(label="Seguir tempo", tag="follow", default_value=True,
                             callback=self.change_follow)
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
            dpg.add_button(label="Limpar histórico", tag="clear_history", callback=self.clear_history)

    def build_curve_toggles(self):
        """Quais curvas aparecem, com a cor de cada série.

        Os controles usam a cor de cada série para identificá-la, preservando a
        altura útil dos gráficos.
        """
        with dpg.group(tag="monitor_curve_toggles", horizontal=True):
            for name, label in (("pendulum", "Haste"), ("motor", "Motor")):
                with dpg.group(tag=f"{name}_curves", horizontal=True):
                    dpg.add_text(label, color=SECONDARY)
                    for suffix, short_label in CURVE_SHORT_LABELS.items():
                        dpg.add_checkbox(
                            label=short_label,
                            tag=f"{name}_show_{suffix}",
                            # A leitura bruta é diagnóstico; o controle usa Após.
                            default_value=suffix != "raw_curve",
                            callback=self.toggle_curve,
                            user_data=f"{name}_{suffix}",
                        )
                        dpg.bind_item_theme(f"{name}_show_{suffix}", f"{suffix}_label_theme")
                        if suffix == "raw_curve":
                            with dpg.tooltip(f"{name}_show_{suffix}"):
                                dpg.add_text("Leitura bruta do encoder; o controle usa a curva Após.")

    def build_plot_options(self):
        with dpg.collapsing_header(label="Escala e zoom", tag="plot_options"):
            dpg.add_text(
                "Use a roda do mouse para zoom e arraste para deslocar.",
                tag="plot_options_hint", color=SECONDARY, wrap=0,
            )
            with dpg.group(horizontal=True):
                dpg.add_checkbox(label="Y automático: haste", tag="pendulum_auto_y",
                                 default_value=True, callback=self.change_y_scale)
                dpg.add_checkbox(label="Y automático: motor", tag="motor_auto_y",
                                 default_value=True, callback=self.change_y_scale)
            with dpg.group(horizontal=True):
                dpg.add_input_float(label="Mín.", tag="y_min",
                                    default_value=-math.pi, width=110)
                dpg.add_input_float(label="Máx.", tag="y_max",
                                    default_value=math.pi, width=110)
            with dpg.group(horizontal=True):
                dpg.add_button(label="Aplicar aos dois", callback=self.apply_y_range)
                dpg.add_button(label="Restaurar", tag="restore_view", callback=self.reset_view)
                dpg.add_button(label="Zoom +", callback=self.zoom, user_data=0.5)
                dpg.add_button(label="Zoom -", callback=self.zoom, user_data=2.0)
            self.indent_header_content("plot_options")

    def build_sensor_summary(self):
        """Uma linha por encoder: leitura e estado.

        A idade da amostra só aparece quando passa do limite, e a leitura I2C só
        quando difere do caminho em uso. Valores estáveis ficam em Diagnóstico.
        """
        with dpg.group(tag="sensor_summary"):
            for name, label in (("pendulum", "Haste"), ("motor", "Motor")):
                with dpg.group(horizontal=True):
                    dpg.add_text(label, color=SECONDARY)
                    dpg.add_text("— rad", tag=f"{name}_reading")
                    if dpg.does_alias_exist("bench_readout_font"):
                        dpg.bind_item_font(f"{name}_reading", "bench_readout_font")
                    dpg.add_text("Aguardando leitura", tag=f"{name}_state",
                                 color=SECONDARY)
                    dpg.add_text("", tag=f"{name}_age", color=WARNING,
                                 show=False)
                    dpg.add_text("", tag=f"{name}_i2c_state", color=SECONDARY,
                                 show=False)

    def build_setting(self, name):
        default = getattr(BenchSettings(), name)
        label = SETTING_LABELS[name]
        tag = f"setting_{name}"
        if name == "filter_type":
            dpg.add_combo(
                list(FILTER_TYPE_LABELS),
                tag=tag,
                default_value=next(iter(FILTER_TYPE_LABELS)),
                label=label,
                width=200,
                callback=self.change_filter_type,
            )
            return
        if name.endswith("_reverse") or name in ("telemetry_enabled", "balance_adaptation_enabled"):
            dpg.add_checkbox(label=label, tag=tag, default_value=bool(default))
            return
        lower, upper = SETTING_LIMITS[name]
        if name == "filter_order":
            # O FIR não tem ordem livre: configure_filter_fields fixa o valor e
            # desabilita o campo quando o tipo confirmado é FIR ou sem filtro.
            upper = 3
        scale = SETTING_SCALES.get(name, 1)
        step = SETTING_STEPS[name]
        if scale != 1:
            dpg.add_input_float(
                label=label,
                tag=tag,
                width=150,
                default_value=default / scale,
                min_value=lower / scale,
                max_value=upper / scale,
                format="%.6f" if scale == 1000000 else "%.3f",
                step=step,
                step_fast=step * 10,
                min_clamped=True,
                max_clamped=True,
                callback=self.update_filter_fields if name.endswith("_period_us") else None,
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
                step=step,
                step_fast=step * 10,
                callback=self.update_filter_fields if "filter_" in name else None,
            )

    def setting_tags(self):
        """Ajustes editáveis da aba, na ordem em que aparecem no formulário."""
        return ("mode",) + tuple(f"setting_{name}" for name in self.setting_fields())

    @staticmethod
    def setting_label(tag):
        return "Leitura do ângulo" if tag == "mode" else SETTING_LABELS[tag[len("setting_"):]]

    @staticmethod
    def parent_headers(tag):
        """Cabeçalhos recolhíveis que precisam estar abertos para ver o ajuste."""
        headers = []
        parent = dpg.get_item_parent(tag)
        while parent and parent != "config_content":
            if dpg.get_item_type(parent) == "mvAppItemType::mvCollapsingHeader":
                headers.append(parent)
            parent = dpg.get_item_parent(parent)
        return tuple(reversed(headers))

    def search_matches(self, term):
        """Ajustes cujo rótulo ou nome casa com o termo digitado."""
        key = search_key(term)
        matches = []
        for tag in self.setting_tags():
            if not dpg.does_item_exist(tag):
                continue
            name = "read_mode" if tag == "mode" else tag[len("setting_"):]
            label = self.setting_label(tag)
            options = ()
            if dpg.get_item_type(tag) == "mvAppItemType::mvCombo":
                options = dpg.get_item_configuration(tag).get("items") or ()
            candidates = [search_key(label), search_key(name)]
            candidates.extend(search_key(option) for option in options)
            if any(key in candidate for candidate in candidates):
                matches.append((label, tag, self.parent_headers(tag)))
        return matches

    def focus_settings_search(self, sender=None, app_data=None):
        """Ctrl+F abre a busca de ajustes de qualquer aba."""
        if not dpg.is_key_down(dpg.mvKey_ModCtrl):
            return
        dpg.set_value("bench_tabs", "config_tab")
        dpg.focus_item("setting_search")

    def search_settings(self, sender=None, app_data=None):
        """Abre a seção, destaca e rola até o ajuste encontrado."""
        term = dpg.get_value("setting_search").strip()
        matches = self.search_matches(term) if term else []
        self.clear_search_highlight()
        if not term:
            dpg.set_value("search_result", "")
            self.search_term, self.search_index = "", 0
            return
        if not matches:
            dpg.set_value("search_result", "Nenhum ajuste encontrado.")
            self.search_term, self.search_index = term, 0
            return
        # O mesmo termo avança para a próxima ocorrência; um termo novo começa
        # pela primeira.
        if term == self.search_term:
            self.search_index = (self.search_index + 1) % len(matches)
        else:
            self.search_term, self.search_index = term, 0
        label, tag, headers = matches[self.search_index]
        for header in headers:
            dpg.set_value(header, True)
        dpg.bind_item_theme(tag, "search_hit_theme")
        self.search_hit = tag
        # A rolagem depende da geometria do próximo quadro, depois de abrir a
        # seção; repete até o layout assentar.
        self.search_scroll_frames = 8
        dpg.set_value("search_result", f"{self.search_index + 1} de {len(matches)} · {label}")

    def clear_search_highlight(self):
        if self.search_hit is not None and dpg.does_item_exist(self.search_hit):
            dpg.bind_item_theme(self.search_hit, 0)
        self.search_hit = None
        self.search_scroll_frames = 0

    def scroll_to_search_hit(self):
        """Rola a aba até o ajuste destacado enquanto o layout assenta.

        A geometria só existe depois de a aba ser desenhada; enquanto o item
        não tem posição, a rolagem continua pendente.
        """
        if not self.search_scroll_frames:
            return
        if self.search_hit is None or not dpg.does_item_exist(self.search_hit):
            self.search_scroll_frames = 0
            return
        if not dpg.get_item_state("config_content").get("ok"):
            return
        hit = dpg.get_item_state(self.search_hit).get("rect_min")
        if hit is None:
            return
        self.search_scroll_frames -= 1
        if abs(hit[1] - 8) <= 2:
            self.search_scroll_frames = 0
            return
        limit = dpg.get_y_scroll_max("config_content")
        # rect_min já vem descontada a rolagem; a diferença até o topo da área
        # visível é o quanto falta rolar.
        dpg.set_y_scroll("config_content",
                         max(0.0, min(limit,
                                      dpg.get_y_scroll("config_content") + hit[1] - 8)))

    def indent_header_content(self, header_tag, indent=18):
        """Recua o conteúdo de um cabeçalho recolhível e dos cabeçalhos aninhados.

        Os textos e controles acompanham a hierarquia da tag; um cabeçalho
        aninhado mantém o próprio nível e recua o conteúdo dele um nível mais.
        """
        for child in dpg.get_item_children(header_tag, 1) or ():
            if dpg.get_item_type(child) == "mvAppItemType::mvCollapsingHeader":
                self.indent_header_content(child, indent)
            elif "indent" in dpg.get_item_configuration(child):
                try:
                    dpg.configure_item(child, indent=indent)
                except SystemError:
                    pass
                self._indent_nested_headers(child, indent)

    def _indent_nested_headers(self, container, indent):
        """Encontra cabeçalhos dentro de grupos, tabelas e painéis aninhados."""
        for child in dpg.get_item_children(container, 1) or ():
            if dpg.get_item_type(child) == "mvAppItemType::mvCollapsingHeader":
                self.indent_header_content(child, indent)
            else:
                self._indent_nested_headers(child, indent)

    def build_config_tab(self):
        # A busca fica fixa; só o formulário rola, então o campo continua
        # visível depois de saltar para uma seção. Cada busca abre a seção do
        # ajuste e destaca o campo; o mesmo termo avança para a próxima.
        with dpg.group(tag="config_search", horizontal=True):
            dpg.add_input_text(tag="setting_search", hint="Buscar ajuste",
                               width=240, on_enter=True, callback=self.search_settings)
            dpg.add_button(label="Buscar", tag="search_settings_button",
                           callback=self.search_settings)
            dpg.add_text("", tag="search_result", color=SECONDARY, wrap=0)
        with dpg.child_window(tag="config_content", border=False, width=-1, height=-1):
            with dpg.collapsing_header(label="Sensores e calibração", tag="config_sensors_section",
                                       default_open=True):
                self.build_acquisition_section()
                dpg.add_separator()
                self.build_encoders_section()
                self.indent_header_content("config_sensors_section")
            with dpg.collapsing_header(label="Motor e operação", tag="motor_section"):
                self.build_motor_section()
                self.indent_header_content("motor_section")
            with dpg.collapsing_header(label="Equilíbrio LQR", tag="lqr_section"):
                self.build_lqr_section()
                self.indent_header_content("lqr_section")
            # Margem no fim: o último ajuste também precisa poder subir até o
            # topo da área visível quando a busca o encontra.
            dpg.add_spacer(height=24)

    def build_acquisition_section(self):
        self.build_setting("motor_supply_mv")
        dpg.add_text(
            "Informe a tensão da fonte da MKS (12–24 V). O driver usa esse valor para calcular o PWM.",
            tag="supply_hint",
            wrap=0,
            color=SECONDARY,
        )
        dpg.add_spacer(height=8)
        dpg.add_text("Aquisição")
        dpg.add_combo(
            list(READ_MODE_LABELS),
            default_value="Analógico",
            tag="mode",
            label="Leitura do ângulo",
            width=150,
            callback=self.update_filter_fields,
        )
        self.build_setting("motor_period_us")
        self.build_setting("pendulum_period_us")
        dpg.add_spacer(height=8)
        with dpg.collapsing_header(label="Filtro analógico", tag="filter_panel", indent=18):
            for name in ("filter_type", "filter_order", "motor_filter_cutoff_hz",
                         "pendulum_filter_cutoff_hz"):
                self.build_setting(name)
            dpg.add_text(
                "Tipo e ordem comuns aos encoders; cortes independentes.",
                tag="filter_hint",
                wrap=0,
                color=SECONDARY,
            )
            dpg.add_text("", tag="filter_validation", wrap=0)
        with dpg.collapsing_header(label="Estimativa de velocidade", indent=18,
                                   tag="rate_filter_panel"):
            for name in ("motor_rate_cutoff_hz", "pendulum_rate_cutoff_hz"):
                self.build_setting(name)
            dpg.add_text("Cortes independentes do filtro angular. Valem para analógico e I2C.",
                         wrap=0)
        dpg.add_spacer(height=8)
        with dpg.collapsing_header(label="Ajustes avançados", tag="settings_panel", indent=18):
            with dpg.table(header_row=True, policy=dpg.mvTable_SizingStretchSame):
                dpg.add_table_column(label="Leitura analógica")
                dpg.add_table_column(label="Comunicação")
                with dpg.table_row():
                    with dpg.group():
                        for name in ("oversampling", "adc_vref_mv"):
                            self.build_setting(name)
                        dpg.add_text("Mais conversões exigem mais tempo. Se houver períodos perdidos, "
                                     "reduza as conversões ou aumente os intervalos de aquisição. "
                                     "Lacunas reiniciam o filtro.", wrap=0, color=SECONDARY)
                    with dpg.group():
                        for name in ("i2c_hz", "i2c_timeout_ms", "telemetry_period_ms",
                                     "telemetry_enabled"):
                            self.build_setting(name)

    def build_encoders_section(self):
        dpg.add_text(
            "No motor, a calibração gira o rotor pelo próprio acionamento. "
            "Na haste, percorra devagar até o anteparo (o curso é menor que 180°) "
            "e use Concluir calibração se a coleta não fechar. "
            "A calibração corrige a curva do ADC e alinha ao I2C; use "
            "Gravar ajustes na placa para persistir.",
            tag="calibration_hint", wrap=0
        )
        with dpg.table(header_row=True, policy=dpg.mvTable_SizingStretchSame, borders_innerV=True):
            dpg.add_table_column(label="Motor · REDUCED (10–90% VCC)", tag="motor_adc_column")
            dpg.add_table_column(label="Haste · REDUCED (10–90% VCC)", tag="pendulum_adc_column")
            with dpg.table_row():
                for name in ("motor", "pendulum"):
                    with dpg.group():
                        with dpg.group(horizontal=True):
                            if name == "motor":
                                dpg.add_button(label="Calibrar encoder do motor",
                                               tag=f"{name}_calibrate",
                                               callback=self.start_motor_spin_calibration,
                                               enabled=False)
                            else:
                                dpg.add_button(label="Calibrar encoder da haste", tag=f"{name}_calibrate",
                                               callback=self.start_calibration, user_data=name,
                                               enabled=False)
                            dpg.add_button(label="Cancelar coleta", tag=f"{name}_cancel_calibration",
                                           callback=self.cancel_calibration, enabled=False)
                            dpg.add_button(label="Concluir calibração",
                                           tag=f"{name}_finish_calibration",
                                           callback=self.finish_calibration, user_data=name,
                                           enabled=False)
                        dpg.add_text("Aguardando calibração.", tag=f"{name}_calibration_status", wrap=0)
                        dpg.add_text("", tag=f"{name}_adc_correction_status", wrap=0)
                        if name == "pendulum":
                            dpg.add_button(label="Refinar perto do centro",
                                           tag="pendulum_calibrate_center",
                                           callback=self.start_center_adc_calibration, enabled=False)
                            dpg.add_text("Motor desligado: percorra devagar de −16° a +16°, "
                                         "nos dois sentidos. Refina a curva ADC sem alterar o zero "
                                         "ou os extremos.", wrap=0)
                        if name == "motor":
                            dpg.add_text("Gira 1,25 volta em malha aberta e coleta a curva do ADC. "
                                         "Mantenha a haste presa e a roda livre; exige leitura "
                                         "analógica e telemetria.",
                                         wrap=0, color=SECONDARY)
                        for field in ("min_mv", "max_mv", "zero_mdeg", "reverse"):
                            self.build_setting(f"{name}_{field}")

    def build_motor_section(self):
        with dpg.group(horizontal=True):
            self.build_motor_parameters()
            with dpg.child_window(tag="motor_dial_panel", width=332, height=560, border=True):
                self.build_motor_dial()
                dpg.add_button(label="Aplicar comando", tag="motion_start", width=200,
                               enabled=False, callback=self.send_motion)
                dpg.add_text("Arraste o marcador para escolher a posição.\n"
                             "Confirme no botão acima.", tag="motor_dial_hint", wrap=0)
                dpg.add_text("Aguardando leitura.", tag="motor_dial_summary", wrap=0)
        with dpg.tooltip("motor_dial_panel"):
            dpg.add_text("Arraste o marcador para escolher a posição. "
                         "Confirme no botão Aplicar comando, abaixo do dial. "
                         "Azul: medido. Laranja: alvo.", wrap=300)

    def build_motor_parameters(self):
        with dpg.child_window(tag="motor_parameters_panel", border=False, width=-344, height=560):
            dpg.add_text("Controle manual", color=SECONDARY)
            dpg.add_combo(list(MOTOR_MODE_LABELS), label="Modo", default_value="Posição", tag="motion_mode", width=180,
                          callback=self.configure_motion_fields)
            dpg.add_input_double(label="Limite de torque (N·m)", tag="motion_torque_limit",
                                 default_value=0, width=180, format="%.5f", step=0.0001, step_fast=0.001,
                                 min_value=0.000001, min_clamped=True, max_value=0.001, max_clamped=True,
                                 callback=self.configure_settings_buttons)
            dpg.add_text("", tag="motion_available_torque", color=SECONDARY, wrap=0)
            dpg.add_input_double(label="Torque direto (N·m)", tag="motion_torque",
                                 default_value=0, width=180, format="%.5f", step=0.0001, show=False,
                                 callback=self.configure_settings_buttons)
            dpg.add_input_double(label="Velocidade (rad/s)", tag="motion_speed", default_value=1,
                                 width=180, min_value=0, min_clamped=True, step=0.1, show=False,
                                 callback=self.configure_settings_buttons)
            dpg.add_combo(["Anti-horário", "Horário"], label="Sentido", tag="motion_direction",
                          default_value="Anti-horário", width=180, show=False,
                          callback=self.configure_settings_buttons)
            dpg.add_input_double(label="Posição relativa (rad; multivoltas)", tag="motion_position",
                                 default_value=0, width=180, format="%.4f", step=0.1,
                                 callback=self.edit_motion_position)
            dpg.add_input_double(label="Limite de velocidade (rad/s)", tag="motion_speed_limit",
                                 default_value=10, width=180, min_value=0.001, min_clamped=True, step=0.1,
                                 callback=self.configure_settings_buttons)
            with dpg.collapsing_header(label="Ganhos do controle manual", indent=18,
                                       tag="manual_gains_panel"):
                dpg.add_input_double(label="Kp velocidade (N·m por rad/s)", tag="motion_velocity_kp",
                                     default_value=0.02, width=180, format="%.6f",
                                     callback=self.configure_settings_buttons)
                dpg.add_input_double(label="Ki velocidade (N·m por rad)", tag="motion_velocity_ki",
                                     default_value=0.002, width=180, format="%.6f",
                                     callback=self.configure_settings_buttons)
                dpg.add_input_double(label="Kp posição (1/s)", tag="motion_position_kp",
                                     default_value=8, width=180, format="%.3f",
                                     callback=self.configure_settings_buttons)
            dpg.add_text("Aguardando ajustes da placa.", tag="motion_input_hint", wrap=0)
            dpg.add_text("Aguardando estado do controle manual.", tag="motion_status", wrap=0)
            dpg.add_text("Referências e ganhos manuais valem nesta sessão.", color=SECONDARY, wrap=0)
            dpg.add_separator()
            dpg.add_text("Preparação e calibração", color=SECONDARY)
            dpg.add_button(label="Armar com torque zero", tag="arm_control", enabled=False,
                           callback=lambda: self.request_control("ARM"))
            dpg.add_text("", tag="arm_hint", wrap=0, color=ERROR, show=False)
            dpg.add_text("Aplicar comando arma automaticamente após o alinhamento.", wrap=0)
            dpg.add_separator()
            dpg.add_text("Identificação pelo ESP32")
            dpg.add_text("Haste presa. Polos/KV: roda livre. R/L: rotor travado mecanicamente.", wrap=0)
            with dpg.group():
                for tag, label, action in (
                    ("calibrate_motor", "1. Identificar polos e alinhar", "CALIBRATE"),
                    ("measure_rl", "2. Medir R/L · rotor imobilizado", "MEASURE_RL"),
                    ("measure_kv", "3. Medir KV · roda livre", "MEASURE_KV"),
                ):
                    dpg.add_button(label=label, tag=tag, enabled=False,
                                   user_data=action,
                                   callback=lambda sender, app_data, user_data: self.send_request(user_data))
            dpg.add_button(label="Testar acionamento · 3 s · sem encoder", tag="test_drive", enabled=False,
                           callback=lambda: self.send_request("TEST_DRIVE"))
            dpg.add_text("O teste sem encoder para em 3 s e exige novo alinhamento.", wrap=0)
            dpg.add_text("Aguardando estado do alinhamento.", tag="motor_test_hint", wrap=0)
            dpg.add_text("Aguardando ensaio.", tag="motor_test_status", wrap=0)
            dpg.add_button(label="Copiar resultados para os ajustes", tag="adopt_motor_result",
                           enabled=False, callback=self.adopt_motor_result)
            dpg.add_text("Revise, aplique e grave no topo. O alinhamento compatível também é conservado.", wrap=0)
            with dpg.collapsing_header(label="Diagnóstico do acionamento",
                                       tag="motor_diagnostics_panel", indent=18):
                dpg.add_text("Aguardando diagnóstico do driver.", tag="motor_driver_diagnostic", wrap=0)
                dpg.add_text("Aguardando EN, PWM e ângulos do acionamento.", tag="motor_drive_diagnostic", wrap=0)
                dpg.add_text("Aguardando ADC e offsets de corrente.", tag="current_sense", wrap=0)
                dpg.add_text("Aguardando pulsos do ensaio de indutância.", tag="inductance", wrap=0)
            with dpg.collapsing_header(label="Parâmetros identificados", indent=18,
                                       tag="motor_identified_panel"):
                dpg.add_text("", tag="motor_parameters_hint", wrap=0, color=SECONDARY)
                for name in MOTOR_SETTINGS:
                    self.build_setting(name)
            with dpg.collapsing_header(label="Ajustes do acionamento", indent=18,
                                       tag="motor_drive_settings_panel"):
                dpg.add_text("Corrente, tensão e tempos do FOC, do alinhamento e da aquisição de ângulo.",
                             wrap=0)
                for name in DRIVER_SETTINGS:
                    self.build_setting(name)
                    if name == "motor_voltage_limit_mv":
                        with dpg.tooltip("setting_motor_voltage_limit_mv"):
                            dpg.add_text("Na componente senoidal entre fases, o pico equivale a √3 vezes este valor.\n"
                                         "Para 12 V entre fases, use 6,928 V. O limite de fase não supera fonte/2.")

    def build_motor_dial(self):
        with dpg.drawlist(width=300, height=300, tag="motor_dial"):
            dpg.draw_circle((150, 150), 112, color=MUTED, fill=PANEL, thickness=2)
            for index in range(24):
                angle = index * math.tau / 24
                dpg.draw_line(dial_point(angle, 100 if index % 6 == 0 else 106), dial_point(angle, 112),
                              color=SECONDARY, thickness=2 if index % 6 == 0 else 1)
            for angle, label in ((0, "0°"), (math.pi / 2, "90°"), (math.pi, "180°"), (3 * math.pi / 2, "270°")):
                x, y = dial_point(angle, 126)
                dpg.draw_text((x - 14, y - 8), label, size=16, color=SECONDARY)
            dpg.draw_line((150, 150), dial_point(0, 88), tag="motor_dial_needle",
                          color=ACCENT, thickness=4, show=False)
            dpg.draw_circle((150, 150), 5, color=ACCENT, fill=ACCENT)
            dpg.draw_circle(dial_point(0, 112), 8, tag="motor_dial_target",
                            color=WARNING, fill=WARNING, thickness=2, show=False)
            dpg.draw_text((104, 187), "Sem leitura", tag="motor_dial_reading", size=17, color=SECONDARY)
            dpg.draw_text((94, 213), "", tag="motor_dial_target_reading", size=15, color=WARNING)

    def current_motor_angle(self):
        if not self.connected:
            return None
        now_s = time.monotonic()
        if self.latest is not None and now_s - self.last_received_s <= 0.5:
            sample = self.latest[0]
            limit_us = self.active_settings.sample_timeout_us if self.active_settings else 30000
            if (sample.motor_valid and math.isfinite(sample.motor_raw_angle_rad)
                    and 0 <= sample.time_us - sample.motor_time_us <= limit_us):
                return sample.motor_raw_angle_rad % math.tau
            return None
        drive = self.motor_drive_diagnostic
        if (drive is not None and drive.sample_valid and now_s - self.last_motor_drive_s <= 0.5
                and (self.motor_diagnostic is None or self.motor_diagnostic.sample_age_us <=
                     (self.active_settings.sample_timeout_us if self.active_settings else 30000))):
            return (drive.sample_angle_urad / 1e6) % math.tau
        return None

    def update_motor_dial(self):
        angle_rad = self.current_motor_angle()
        valid = angle_rad is not None
        dpg.configure_item("motor_dial_needle", show=valid)
        dpg.configure_item("motor_dial_reading", text=f"{math.degrees(angle_rad):6.1f}°" if valid else "Sem leitura",
                           color=ACCENT if valid else SECONDARY)
        if valid:
            dpg.configure_item("motor_dial_needle", p2=dial_point(angle_rad, 88))
        target = self.dial_target_angle_rad
        status = self.motion_status
        if target is None and valid:
            position_rad = status.actual_position_mrad / 1000 if status is not None and status.mode else 0
            origin = (self.motion_origin_angle_rad if status is not None and status.mode
                      and self.motion_origin_angle_rad is not None else angle_rad - position_rad)
            target = origin + dpg.get_value("motion_position")
        show_target = (valid and target is not None and math.isfinite(target)
                       and dpg.get_value("motion_mode") == "Posição")
        dpg.configure_item("motor_dial_target", show=show_target)
        dpg.configure_item("motor_dial_target_reading", show=show_target,
                           text=f"Alvo {math.degrees(target) % 360:.1f}°" if show_target else "")
        if show_target:
            dpg.configure_item("motor_dial_target", center=dial_point(target, 112))
        speed = status.actual_speed_mrad_s / 1000 if status is not None else None
        summary = f"{self.motor_state_text()}\n"
        if valid and speed is not None:
            summary += f"Velocidade medida: {speed:.2f} rad/s"
            if status.mode == 2:
                summary += f"\nVelocidade alvo: {status.speed_mrad_s / 1000:.2f} rad/s"
            elif status.mode == 3:
                summary += f"\nErro de posição: {(status.position_mrad - status.actual_position_mrad) / 1000:.3f} rad"
        else:
            summary += "Aguardando leitura válida."
        dpg.set_value("motor_dial_summary", summary)

    def set_dial_target(self, angle_rad):
        actual = self.current_motor_angle()
        if actual is None or not math.isfinite(angle_rad):
            return False
        self.dial_target_angle_rad = angle_rad % math.tau
        status = self.motion_status
        position = status.actual_position_mrad / 1000 if status is not None and status.mode else 0
        reference_angle = (self.motion_origin_angle_rad + position if status is not None and status.mode
                           and self.motion_origin_angle_rad is not None else actual)
        dpg.set_value("motion_position", dial_target_position(angle_rad, reference_angle, position))
        dpg.set_value("motion_mode", "Posição")
        self.configure_motion_fields()
        self.update_motor_dial()
        return True

    def begin_motor_dial_drag(self):
        if not dpg.is_item_visible("motor_dial") or not dpg.is_item_hovered("motor_dial"):
            return
        x, y = self.motor_dial_mouse_position()
        if 60 <= math.hypot(x - 150, y - 150) <= 145:
            self.dial_dragging = self.set_dial_target(dial_angle(x, y))

    def motor_dial_mouse_position(self):
        x, y = dpg.get_mouse_pos(local=False)
        left, top = dpg.get_item_rect_min("motor_dial")
        return x - left, y - top

    def drag_motor_dial(self):
        if self.dial_dragging:
            x, y = self.motor_dial_mouse_position()
            if math.hypot(x - 150, y - 150) >= 20:
                self.set_dial_target(dial_angle(x, y))

    def end_motor_dial_drag(self):
        self.dial_dragging = False

    def edit_motion_position(self):
        self.dial_target_angle_rad = None
        self.update_motor_dial()
        self.configure_settings_buttons()

    def build_lqr_section(self):
        with dpg.group():
            dpg.add_text("Aguardando estado do controle.", tag="control_status", wrap=0)
            with dpg.group(horizontal=True):
                dpg.add_button(label="Ativar controle", tag="enable_control", enabled=False,
                               callback=lambda: self.request_control("ENABLE"))
            dpg.add_text("Aguardando estado da placa.", tag="lqr_ready_hint", wrap=0)
            dpg.add_text("Ativar controle fecha a malha sobre o motor alinhado e exige Kt e ganhos "
                         "diferentes de zero; sem armar antes, a placa liga a ponte junto. "
                         "Parar desarma e interrompe ensaios.", wrap=0)
            dpg.add_text("Ativar controle mantém o equilíbrio continuamente, sem limite de duração. "
                         "A validação de 25 s pertence somente à calibração.", wrap=0)
            dpg.add_separator()
            with dpg.collapsing_header(label="Equilíbrio adaptativo", default_open=True,
                                       indent=18, tag="balance_adaptation_panel"):
                for name in ("balance_adaptation_enabled", "balance_adaptation_time_ms",
                             "balance_max_rate_mdeg_s"):
                    self.build_setting(name)
                dpg.add_text("Ajusta a referência para reduzir o giro sustentado da roda, "
                             "preservando o zero geométrico. "
                             "A referência validada é salva ao parar o motor.", wrap=0)
                dpg.add_text("Aguardando estado do equilíbrio.", tag="balance_status", wrap=0)
            with dpg.collapsing_header(label="Calibração automática do LQR",
                                       default_open=True, indent=18,
                                       tag="lqr_calibration_panel"):
                dpg.add_text("Inicie com a haste apoiada no batente e a roda livre.", wrap=0)
                dpg.add_text("Quando indicado, leve a haste perto da vertical e solte: uma vez "
                             "para identificar e outra para validar. O motor atual não consegue "
                             "fazer essa subida sozinho.", wrap=0)
                dpg.add_text("Usa a fonte selecionada em Aquisição e filtros e ajusta os filtros "
                             "e períodos de aquisição. Conserva os limites de corrente, tensão e "
                             "torque. Parar motor cancela a rotina.", wrap=0)
                with dpg.group(horizontal=True):
                    dpg.add_button(label="Calibrar LQR", tag="start_lqr_calibration",
                                   enabled=False, callback=self.start_lqr_calibration)
                    dpg.add_button(label="Cancelar calibração", tag="cancel_lqr_calibration",
                                   enabled=False, callback=self.cancel_lqr_calibration)
                dpg.add_progress_bar(tag="lqr_calibration_progress", default_value=0, width=-1)
                dpg.add_text("Aguardando início. A calibração valida os ganhos por 25 s e os "
                             "mantém nesta sessão; use Gravar ajustes na placa para persistir.",
                             tag="lqr_calibration_status", wrap=0)
                dpg.add_text("", tag="lqr_calibration_result", wrap=0)
            with dpg.collapsing_header(label="Centro pela vertical", default_open=True,
                                       indent=18, tag="vertical_center_panel"):
                dpg.add_text("Segure a haste o mais vertical possível e mantenha parada: o zero "
                             "da haste passa a ser essa pose, aplicado por SET; Gravar ajustes na "
                             "placa persiste. Exige telemetria de pelo menos 60 Hz (envio de até 16 ms; "
                             "aquisição de 1 ms atende).", wrap=0)
                with dpg.group(horizontal=True):
                    dpg.add_button(label="Calibrar centro na vertical", tag="start_vertical_center",
                                   enabled=False, callback=self.start_vertical_center_calibration)
                    dpg.add_button(label="Cancelar", tag="cancel_vertical_center", enabled=False,
                                   callback=lambda: self.cancel_vertical_center("Calibração do centro cancelada."))
                dpg.add_progress_bar(tag="vertical_center_progress", default_value=0, width=-1)
                dpg.add_text("Aguardando início.", tag="vertical_center_status", wrap=0)
            with dpg.collapsing_header(label="Centro pelos batentes", default_open=False,
                                       indent=18, tag="center_stops_panel"):
                dpg.add_text("Com o motor parado, percorra lentamente até os dois batentes e "
                             "permaneça 2 s em cada um. O curso é o medido e o ponto médio vai "
                             "para o zero da haste.", wrap=0)
                with dpg.group(horizontal=True):
                    dpg.add_button(label="Iniciar medição dos batentes",
                                   tag="start_center_calibration", enabled=False,
                                   callback=self.start_center_calibration)
                    dpg.add_button(label="Concluir medição", tag="finish_center_calibration",
                                   enabled=False, callback=self.finish_center_calibration)
                    dpg.add_button(label="Cancelar", tag="cancel_center_calibration", enabled=False,
                                   callback=lambda: self.end_center_calibration("Medição cancelada."))
                dpg.add_text("A medição usa a referência I2C e altera somente o formulário. "
                             "Aplicar e Gravar ajustes na placa continuam explícitos.",
                             tag="center_calibration_status", wrap=0)
            with dpg.collapsing_header(label="Ganhos e limites do LQR", default_open=False,
                                       indent=18, tag="lqr_gains_panel"):
                dpg.add_text("Zero da haste = vertical superior. Estado: ângulo da haste, "
                             "velocidade da haste e velocidade da roda relativa à haste. "
                             "u = −Kx, em N·m.", wrap=0)
                for name in LQR_SETTINGS:
                    self.build_setting(name)

    def start_lqr_calibration(self):
        if self.lqr_calibrating:
            dpg.set_value("lqr_calibration_status",
                          "A calibração automática do LQR já está em andamento; use Cancelar calibração.")
            return False
        if self.control_status is not None and self.control_status.driver_error:
            dpg.set_value("lqr_calibration_status",
                          "Use Parar motor para limpar a falha do driver antes de iniciar a calibração.")
            return False
        if (not self.connected or self.active_settings is None or self.request_action is not None
                or self.calibration_busy or self.center_capture_start_us is not None
                or self.vertical_center_calibration is not None
                or self.lqr_calibrating or self.motor_powered
                or self.control_status is None or self.control_status.calibrating
                or self.motor_drive_diagnostic is None
                or time.monotonic() - self.last_motor_drive_s > 1):
            dpg.set_value("lqr_calibration_status", "Conecte a placa, pare o motor e aguarde o diagnóstico.")
            return False
        if self.active_settings.torque_constant_unm_a <= 0 or self.active_settings.motor_resistance_mohm <= 0:
            dpg.set_value(
                "lqr_calibration_status",
                "Identifique Kt e resistência em Motor e operação antes de iniciar.",
            )
            return False
        try:
            if self.read_settings_form() != self.active_settings:
                raise ValueError("Aplique ou recarregue os campos editados antes de iniciar a calibração")
        except ValueError as error:
            dpg.set_value("lqr_calibration_status", str(error))
            return False
        try:
            self.session.start_lqr_calibration()
        except (ValueError, RuntimeError):
            dpg.set_value("lqr_calibration_status", "Aguarde o comando pendente antes de iniciar.")
            return False
        self.lqr_calibrating = True
        self.lock_lqr_calibration_form(True)
        dpg.set_value("lqr_calibration_result", "")
        dpg.set_value("lqr_calibration_status", "Preparando a calibração automática...")
        self.configure_settings_buttons()
        return True

    def lock_lqr_calibration_form(self, locked):
        for name in self.setting_fields():
            dpg.configure_item(f"setting_{name}", enabled=not locked)
        dpg.configure_item("mode", enabled=not locked)

    def reset_lqr_calibration_display(self, message):
        """Limpa progresso, resultado e trava quando a rotina é interrompida fora da sessão."""
        self.lqr_calibrating = False
        self.lock_lqr_calibration_form(False)
        dpg.set_value("lqr_calibration_progress", 0)
        dpg.set_value("lqr_calibration_status", message)
        dpg.set_value("lqr_calibration_result", "")

    def cancel_lqr_calibration(self):
        """Cancela a calibração do LQR pelo mesmo envio de Parar motor."""
        if not self.lqr_calibrating:
            return False
        return self.request_control("DISABLE").sent

    def start_vertical_center_calibration(self):
        """Usa a pose vertical em que a haste é mantida como novo zero (SET).

        O operador segura a haste o mais vertical possível e mantém parada; a
        rotina espera o repouso, confere a dispersão e envia o zero por SET.
        Gravar ajustes na placa continua sendo o passo de persistência.
        """
        reason = self.read_only_routine_block_reason()
        if reason is not None:
            dpg.set_value("vertical_center_status", reason)
            return False
        if not self.latest[0].pendulum_valid:
            dpg.set_value("vertical_center_status",
                          "A leitura da haste está inválida; aguarde e repita.")
            return False
        rate_hz = self.telemetry_rate_hz()
        if rate_hz < 60.0:
            dpg.set_value("vertical_center_status",
                          f"A taxa de amostras está em ~{rate_hz:.0f} Hz; a medição do centro precisa "
                          "de 60 Hz ou mais. Reduza o envio de telemetria a 16 ms ou menos "
                          "(aquisição de 1 ms atende) e repita.")
            return False
        try:
            if self.read_settings_form() != self.active_settings:
                raise ValueError("Aplique ou recarregue os campos editados antes de medir o centro")
        except ValueError as error:
            dpg.set_value("vertical_center_status", str(error))
            return False
        self.vertical_center_calibration = {
            "started": time.monotonic(), "settings": self.active_settings,
            "still_since": None, "text_s": 0.0,
        }
        dpg.set_value("vertical_center_progress", 0.05)
        dpg.set_value("vertical_center_status",
                      "Segure a haste na vertical (o mais vertical possível) e mantenha parada.")
        self.configure_settings_buttons()
        return True

    def cancel_vertical_center(self, message):
        self.vertical_center_calibration = None
        dpg.set_value("vertical_center_progress", 0.0)
        dpg.set_value("vertical_center_status", message)
        self.configure_settings_buttons()

    def _history_since(self, time_us):
        """Amostras do histórico a partir do instante pedido, em ordem."""
        points = []
        for sample in reversed(self.history):
            if sample.time_us < time_us:
                break
            points.append(sample)
        points.reverse()
        return points

    def telemetry_rate_hz(self):
        """Taxa efetiva de amostras recebidas, medida na janela recente do histórico."""
        if self.latest is None:
            return 0.0
        points = self._history_since(self.latest[0].time_us - 1500000)
        if len(points) < 20:
            return 0.0
        span_s = (points[-1].time_us - points[0].time_us) / 1e6
        return len(points) / span_s if span_s > 0 else 0.0

    @staticmethod
    def _vertical_hold_metrics(points):
        """Repouso da janela: média bruta (pose) e desvio-padrão do ângulo filtrado."""
        if len(points) < 12:
            return None
        valid = [sample for sample in points if sample.pendulum_valid]
        if len(valid) < 12 or len(valid) < 0.8 * len(points):
            return None
        duration_s = (points[-1].time_us - points[0].time_us) / 1e6
        if duration_s < 0.25:
            return None
        filtered = [sample.pendulum_angle_rad for sample in valid]
        mean_filtered = sum(filtered) / len(filtered)
        variance = sum((value - mean_filtered) ** 2 for value in filtered) / len(filtered)
        std_deg = math.degrees(math.sqrt(variance))
        raw = [sample.pendulum_raw_angle_rad for sample in valid
               if sample.pendulum_raw_angle_rad is not None]
        if len(raw) < 12:
            return None
        total = raw[0]
        previous = None
        angles = []
        for angle in raw:
            if previous is not None:
                total += math.remainder(angle - previous, math.tau)
            angles.append(total)
            previous = angle
        return {"mean_raw_deg": math.degrees(math.remainder(sum(angles) / len(angles), math.tau)),
                "std_deg": std_deg, "duration_s": duration_s, "samples": len(valid)}

    def update_vertical_center(self, now_s):
        """Espera a haste parada na vertical e aplica o zero dessa pose."""
        center = self.vertical_center_calibration
        if center is None:
            return
        if (not self.connected or self.latest is None or self.control_status is None
                or self.motor_powered or self.lqr_calibrating
                or self.control_status.calibrating or self.control_status.enabled
                or self.request_action is not None or self.calibration_busy
                or self.center_capture_start_us is not None
                or self.active_settings is not center["settings"]
                or now_s - self.last_received_s > 1.0
                or not self.drive_state_fresh()):
            self.cancel_vertical_center("Calibração do centro interrompida; confira o motor e a conexão.")
            return
        if now_s - center["started"] > 120:
            self.cancel_vertical_center("Tempo esgotado: a haste não ficou parada na vertical.")
            return
        metrics = self._vertical_hold_metrics(
            self._history_since(self.latest[0].time_us - 500000))
        still = (metrics is not None and metrics["std_deg"] <= 0.4
                 and metrics["duration_s"] >= 0.4)
        if still:
            if center["still_since"] is None:
                center["still_since"] = now_s
            dpg.set_value("vertical_center_progress", 0.6)
            if now_s - center["still_since"] >= 0.3:
                self.apply_vertical_center_zero(metrics["mean_raw_deg"], metrics["std_deg"])
                return
        else:
            center["still_since"] = None
            dpg.set_value("vertical_center_progress", 0.2)
        if now_s - center["text_s"] >= 0.3:
            center["text_s"] = now_s
            if metrics is None:
                dpg.set_value("vertical_center_status",
                              "Segure a haste na vertical e mantenha parada (aguardando amostras).")
            else:
                dpg.set_value("vertical_center_status",
                              f"Segure a haste na vertical e mantenha parada · θ "
                              f"{metrics['mean_raw_deg']:+.1f}° · "
                              f"oscilação {metrics['std_deg']:.2f}° · o zero será esta pose.")

    def apply_vertical_center_zero(self, mean_deg, std_deg):
        """Calcula o zero a partir da pose medida e envia por SET."""
        center, self.vertical_center_calibration = self.vertical_center_calibration, None
        settings = center["settings"]
        try:
            if (not self.connected or time.monotonic() - self.last_received_s > 1
                    or not self.drive_state_fresh()):
                raise ValueError("Sem leituras recentes; repita a medição")
            direction = -1 if settings.pendulum_reverse else 1
            new_zero_mdeg = round(settings.pendulum_zero_mdeg
                                  + direction * mean_deg * 1000) % 360000
            proposed = replace(settings, pendulum_zero_mdeg=new_zero_mdeg)
            validate_settings(proposed)
            if self.read_settings_form() != self.active_settings:
                raise ValueError("O formulário mudou durante a medição; aplique e repita")
        except ValueError as error:
            dpg.set_value("vertical_center_progress", 0.0)
            dpg.set_value("vertical_center_status", str(error))
            self.configure_settings_buttons()
            return None
        self.write_settings_form(proposed)
        if not self.send_request("SET", proposed):
            dpg.set_value("vertical_center_progress", 0.0)
            dpg.set_value("vertical_center_status",
                          "Centro medido, mas o SET não foi enviado; use Aplicar alterações.")
            self.configure_settings_buttons()
            return None
        dpg.set_value("vertical_center_progress", 1.0)
        dpg.set_value("vertical_center_status",
                      f"Centro medido: pose {mean_deg:+.2f}° (oscilação {std_deg:.2f}°) → zero "
                      f"{settings.pendulum_zero_mdeg / 1000:.3f}° → {new_zero_mdeg / 1000:.3f}°, "
                      "enviado à sessão (SET); a confirmação aparece no status de ajustes. "
                      "Gravar ajustes na placa grava na NVS.")
        self.configure_settings_buttons()
        return {"pose_deg": mean_deg, "std_deg": std_deg,
                "zero_mdeg": new_zero_mdeg, "settings": proposed}

    def start_center_calibration(self):
        reason = self.read_only_routine_block_reason()
        if reason is not None:
            dpg.set_value("center_calibration_status", reason)
            return
        if not self.latest[0].pendulum_i2c_valid:
            dpg.set_value("center_calibration_status", "O encoder da haste precisa de referência I2C válida.")
            return
        self.center_capture_start_us = self.latest[0].time_us
        dpg.set_value("center_calibration_status", "Percorra os dois batentes, permaneça 2 s em cada um e conclua.")
        self.configure_settings_buttons()

    def end_center_calibration(self, message):
        self.center_capture_start_us = None
        dpg.set_value("center_calibration_status", message)
        self.configure_settings_buttons()

    def finish_center_calibration(self):
        """Calcula o centro do curso e só escreve o zero no formulário.

        Devolve o resultado medido ou None quando a captura não serve; o
        chamador continua sendo responsável por Aplicar e Gravar.
        """
        if self.center_capture_start_us is None or self.active_settings is None:
            return None
        points = [sample for sample in self.history if sample.time_us >= self.center_capture_start_us]
        try:
            if not self.connected or self.motor_powered:
                raise ValueError("Aguarde leituras com o motor desarmado; repita a medição")
            if self.history and self.history[0].time_us > self.center_capture_start_us:
                raise ValueError("A captura ultrapassou o histórico disponível; repita a medição")
            if any(not sample.pendulum_i2c_valid for sample in points):
                raise ValueError("Houve falha do encoder; repita a medição")
            settings = self.active_settings
            result = calibrate_stops(((sample.pendulum_i2c_time_us, sample.pendulum_i2c_angle_rad)
                                      for sample in points), settings.pendulum_zero_mdeg,
                                     settings.pendulum_reverse)
        except ValueError as error:
            self.end_center_calibration(str(error))
            return None
        dpg.set_value("setting_pendulum_zero_mdeg", result["pendulum_zero_mdeg"] / 1000)
        # Os batentes ficam no referencial do zero novo; o gêmeo só os usa depois
        # que esse zero for aplicado e confirmado na placa.
        self.twin_panel.set_measured_stops(
            (math.radians(result["stop_lower_mdeg"] / 1000),
             math.radians(result["stop_upper_mdeg"] / 1000)),
            result["pendulum_zero_mdeg"], settings.pendulum_reverse)
        self.end_center_calibration(
            f"Curso medido: {result['stroke_mdeg'] / 1000:.3f}° · "
            f"batentes em {result['stop_lower_mdeg'] / 1000:.3f}° e "
            f"{result['stop_upper_mdeg'] / 1000:.3f}° · "
            f"zero no formulário: {result['pendulum_zero_mdeg'] / 1000:.3f}°. "
            "Revise e use Aplicar alterações; Gravar ajustes na placa grava na NVS.")
        return result

    def copy_identified_values(self):
        """Leva ao formulário os valores medidos que ainda não estão aplicados."""
        if self.motor_result is None or self.active_settings is None:
            return False
        result = self.motor_result
        values = {
            "motor_pole_pairs": result.pole_pairs,
            "motor_resistance_mohm": result.resistance_mohm,
            "motor_inductance_d_uh": result.inductance_d_uh,
            "motor_inductance_q_uh": result.inductance_q_uh,
            "motor_kv_milli": result.kv_milli,
            "torque_constant_unm_a": result.torque_constant_unm_a,
        }
        copied = False
        for name, value in values.items():
            if value > 0:
                scale = SETTING_SCALES.get(name, 1)
                dpg.set_value(f"setting_{name}", value if scale == 1 else value / scale)
                copied = True
        return copied

    def adopt_motor_result(self):
        if self.copy_identified_values():
            dpg.set_value("command_status", "Resultados copiados. Revise e aplique; nada foi gravado na placa.")

    def update_motor_parameters_hint(self):
        """Mostra o que foi medido e ainda não está nos ajustes aplicados."""
        result, applied = self.motor_result, self.active_settings
        if result is None or applied is None:
            dpg.set_value("motor_parameters_hint", "")
            return
        measured = (
            ("polos", result.pole_pairs, applied.motor_pole_pairs, f"{result.pole_pairs}"),
            ("R", result.resistance_mohm, applied.motor_resistance_mohm,
             f"{result.resistance_mohm / 1000:.3f} Ω"),
            ("Ld", result.inductance_d_uh, applied.motor_inductance_d_uh,
             f"{result.inductance_d_uh / 1000:.3f} mH"),
            ("Lq", result.inductance_q_uh, applied.motor_inductance_q_uh,
             f"{result.inductance_q_uh / 1000:.3f} mH"),
            ("KV", result.kv_milli, applied.motor_kv_milli, f"{result.kv_milli / 1000:.2f} rpm/Vq"),
            ("Kt", result.torque_constant_unm_a, applied.torque_constant_unm_a,
             f"{result.torque_constant_unm_a / 1e6:.5f} N·m/A"),
        )
        pending = [f"{label} {text}" for label, value, applied_value, text in measured
                   if value > 0 and value != applied_value]
        dpg.set_value("motor_parameters_hint",
                      "Medido e ainda não aplicado: " + " · ".join(pending) +
                      ". Use Aplicar alterações ou Gravar ajustes na placa."
                      if pending else "Os valores medidos já estão nos ajustes aplicados.")

    def build_diagnostics_tab(self):
        with dpg.child_window(border=False, width=-1, height=-1):
            dpg.add_text("ESP32: aguardando motivo do reset e margens de memória.", tag="system_diagnostic", wrap=0)
            dpg.add_separator()
            dpg.add_text("Saúde dos sensores")
            dpg.add_text("Motor: aguardando diagnóstico da placa.", tag="motor_diagnostic", wrap=0)
            dpg.add_text("Haste: aguardando diagnóstico da placa.", tag="pendulum_diagnostic", wrap=0)
            dpg.add_separator()
            dpg.add_text("Aquisição e conexão")
            dpg.add_text("Aguardando leituras...", tag="sample_status", wrap=0)
            dpg.add_text("Descartes da apresentação: 0", tag="dropped_samples", wrap=0)
            dpg.add_separator()
            dpg.add_text(f"Registro CSV: {self.args.csv or 'desativado'}", tag="csv_status", wrap=0)

    def resize_header(self, viewport_width):
        """Mantém as dicas do cabeçalho em uma linha, quebrando só quando preciso."""
        buttons = sum(dpg.get_item_rect_size(tag)[0] for tag in
                      ("apply_settings", "save_settings", "get_settings", "reconnect"))
        if buttons <= 0:
            buttons = 560
        command = dpg.get_item_rect_size("stop_motor")[0] or 140
        active = dpg.get_item_rect_size("active_mode")[0]
        left_width = max(360, viewport_width - command - 40)
        wraps = (max(220, left_width - active - 24),
                 max(180, left_width - buttons - 24),
                 max(180, left_width - 24),
                 max(150, (left_width - 24) // 2))
        if wraps == self.header_wraps:
            return
        self.header_wraps = wraps
        for tag, wrap in zip(("connection_status", "toolbar_hint", "command_status",
                              "quick_hint"), wraps):
            dpg.configure_item(tag, wrap=wrap)
        dpg.configure_item("save_hint", wrap=wraps[3])

    def resize_layout(self):
        viewport_width, viewport_height = (dpg.get_viewport_client_width(),
                                           dpg.get_viewport_client_height())
        self.resize_header(viewport_width)
        content_size = dpg.get_item_rect_size("monitor_content")
        # Antes do primeiro quadro o conteúdo da aba ainda não tem medida.
        content_width = content_size[0] or viewport_width - 18
        content_height = content_size[1]
        # A faixa de cima não expõe medida antes do primeiro quadro.
        strip_height = dpg.get_item_state("monitor_strip").get("rect_size", (0, 0))[1]
        sensor_width = dpg.get_item_rect_size("sensor_summary")[0]
        twin_notice_height = dpg.get_item_rect_size("twin_notice")[1]
        config_height = dpg.get_item_rect_size("config_content")[1] or content_height
        size = (viewport_width, viewport_height, dpg.get_value("plot_options"),
                dpg.get_value("bench_tabs"), content_width, content_height, config_height,
                strip_height, sensor_width, twin_notice_height, self.twin_panel.mode)
        if size == self.layout_size:
            return
        self.layout_size = size
        self.resize_monitor(viewport_width, content_width, content_height, strip_height, sensor_width)

        # Em janelas baixas o painel do motor mantém o dial e o botão acessíveis.
        motor_min_height = 450 if viewport_width < 1100 else 380
        motor_height = max(motor_min_height, config_height - 110) if config_height > 0 else 480
        for tag in ("motor_parameters_panel", "motor_dial_panel"):
            dpg.configure_item(tag, height=motor_height)
        dpg.configure_item("motor_dial_hint", show=motor_height >= 470)

    def resize_monitor(self, viewport_width, content_width, content_height, strip_height, sensor_width):
        live = self.twin_panel.mode == MODE_LIVE
        twin_width = TWIN_COLUMN_WIDTH if live else TWIN_COLUMN_WIDTH_OFFLINE
        columns = content_width >= twin_width + MONITOR_COLUMN_GAP + 420
        plots_side_by_side = viewport_width >= 1500
        dpg.configure_item("monitor_main", horizontal=columns)
        dpg.configure_item("monitor_plot_pair", horizontal=plots_side_by_side)
        # Os controles cabem em uma linha depois dos seletores de curva quando a
        # aba é larga o bastante; abaixo disso empilham, sempre dentro da borda.
        controls_width = dpg.get_item_rect_size("monitor_plot_controls")[0] or 480
        toggles_width = dpg.get_item_rect_size("monitor_curve_toggles")[0] or 486
        plot_strip_row = controls_width + toggles_width + PLOT_OPTIONS_MIN_WIDTH <= content_width - 40
        dpg.configure_item("monitor_plot_strip", horizontal=plot_strip_row)
        # Sobra para as colunas: a área da aba menos a faixa de cima (resumo dos
        # encoders, aviso da bancada e controles dos gráficos) e o espaçamento
        # entre a faixa e as colunas.
        main_height = max(304, content_height - strip_height - 4)
        dpg.configure_item("monitor_notice", wrap=max(200, content_width - sensor_width - 48))
        if columns:
            plot_column_width = content_width - twin_width - MONITOR_COLUMN_GAP
        else:
            twin_width = -1
            plot_column_width = content_width
        # A folga na borda dá espaço ao último rótulo do eixo X.
        plot_width = max(280, plot_column_width - PLOT_AXIS_MARGIN)
        twin_height = plot_column_height = main_height
        if plots_side_by_side:
            pair_width = plot_width - PLOT_GAP
            pendulum_width = round(pair_width * 0.58)
            plot_sizes = ((pendulum_width, main_height), (pair_width - pendulum_width, main_height))
        else:
            if not columns:
                plot_column_height = max(272, main_height // 2)
            pair_height = plot_column_height - PLOT_GAP
            pendulum_height = round(pair_height * 0.56)
            plot_sizes = ((plot_width, pendulum_height), (plot_width, pair_height - pendulum_height))
        dpg.configure_item("monitor_twin_column", width=twin_width, height=twin_height)
        dpg.configure_item("monitor_plot_column",
                           width=plot_column_width if columns else -1,
                           height=plot_column_height)
        for name, (width, height) in zip(("pendulum", "motor"), plot_sizes):
            dpg.configure_item(f"{name}_plot", height=height, width=width)
        self.twin_panel.resize(twin_width if columns else content_width, twin_height)
        # Avisos de sensor (ímã, erro I2C) são longos: quebram dentro da faixa em
        # vez de esticar a linha do resumo.
        sensor_wrap = max(200, content_width - 400)
        for name in ("pendulum", "motor"):
            dpg.configure_item(f"{name}_state", wrap=sensor_wrap)
            dpg.configure_item(f"{name}_i2c_state", wrap=sensor_wrap)
            dpg.configure_item(f"{name}_age", wrap=max(160, content_width - 480))
        dpg.configure_item("plot_options_hint", wrap=max(200, content_width - 120))

    def change_filter_type(self):
        self.configure_filter_fields()

    def update_filter_fields(self, sender=None, app_data=None):
        """Recalcula a ordem automática do FIR e os avisos após uma edição."""
        self.configure_filter_fields()

    def auto_fir_order(self):
        """Menor ordem FIR que atinge os dois cortes do formulário."""
        orders = []
        for name in ("motor", "pendulum"):
            cutoff_hz = dpg.get_value(f"setting_{name}_filter_cutoff_hz")
            period_us = dpg.get_value(f"setting_{name}_period_us") * 1000
            normalized = cutoff_hz * period_us / 1e6
            orders.append(minimum_fir_order(normalized) if 0 < normalized < .5 else 64)
        return max(orders)

    def configure_filter_fields(self, order=None):
        """Faixa e estado da ordem conforme o tipo de filtro.

        O FIR não tem ordem livre: o formulário usa a menor que atinge os dois
        cortes e o campo fica só de leitura. Quando a placa informa uma ordem
        confirmada, ela é mantida para o formulário não mentir.
        """
        filter_type = FILTER_TYPE_LABELS[dpg.get_value("setting_filter_type")]
        if filter_type == 1:
            dpg.configure_item("setting_filter_order", min_value=2, max_value=64,
                               enabled=False)
            dpg.set_value("setting_filter_order",
                          self.auto_fir_order() if order is None else order)
        elif filter_type == 2:
            dpg.configure_item("setting_filter_order", min_value=1, max_value=64,
                               enabled=False)
            dpg.set_value("setting_filter_order", 1 if order is None else order)
        else:
            dpg.configure_item("setting_filter_order", min_value=1, max_value=3,
                               enabled=True)
            if order is not None:
                dpg.set_value("setting_filter_order", order)
            elif dpg.get_value("setting_filter_order") > 3:
                dpg.set_value("setting_filter_order", 1)
        self.update_filter_hint()

    def update_filter_hint(self):
        filter_type = FILTER_TYPE_LABELS[dpg.get_value("setting_filter_type")]
        order = dpg.get_value("setting_filter_order")
        if filter_type == 2:
            hint = ("Sem filtro: a leitura analógica chega crua ao estimador. "
                    "Ordem e cortes são ignorados; use só para comparar o equilíbrio.")
        elif filter_type == 1:
            motor_ms = dpg.get_value("setting_motor_period_us") * order / 2
            pendulum_ms = dpg.get_value("setting_pendulum_period_us") * order / 2
            hint = (f"FIR automático: ordem {order} ({order + 1} coeficientes), a menor "
                    f"que atinge os cortes. Atraso nominal: motor {motor_ms:g} ms · "
                    f"haste {pendulum_ms:g} ms.")
        else:
            hint = "IIR Butterworth de 1ª a 3ª ordem; cada corte corresponde a −3 dB."
        dpg.set_value("filter_hint", hint)
        try:
            self.read_settings_form()
            message = (
                "O modo I2C usa a leitura direta, sem este filtro."
                if dpg.get_value("mode") == "I2C"
                else "Filtro válido para os dois intervalos de aquisição."
            )
            color = SECONDARY
        except ValueError as error:
            message, color = str(error), WARNING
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
            color = VALID if valid else SECONDARY if sample is None else WARNING
            warning = magnet_warning(getattr(sample, f"{name}_i2c_magnet_status")) if sample else ""
            if valid and sample.read_mode == "I2C" and warning:
                state = f"Leitura com aviso · {warning.lower()}"
                color = WARNING
            dpg.set_value(f"{name}_reading", reading)
            dpg.set_value(f"{name}_state", state)
            dpg.configure_item(f"{name}_state", color=color)
            i2c_valid = sample is not None and getattr(sample, f"{name}_i2c_valid")
            if i2c_valid:
                i2c_state = f"I2C: {getattr(sample, f'{name}_i2c_angle_rad'):.3f} rad"
                if warning:
                    i2c_state += f" · aviso: {warning.lower()}"
            elif sample is None or getattr(sample, f"{name}_i2c_time_us") == 0:
                i2c_state = "I2C: aguardando"
            else:
                i2c_state = f"I2C: erro 0x{getattr(sample, f'{name}_i2c_error'):x}"
            dpg.set_value(f"{name}_i2c_state", i2c_state)
            i2c_color = WARNING if warning and i2c_valid else VALID if i2c_valid else SECONDARY
            dpg.configure_item(f"{name}_i2c_state", color=i2c_color)
            # No modo analógico, a leitura I2C só interessa quando destoa: sem
            # aviso e com valor válido ela repete a mesma informação do estado.
            show_i2c = (sample is not None and (sample.read_mode == "I2C"
                                                or not i2c_valid or bool(warning)))
            dpg.configure_item(f"{name}_i2c_state", show=show_i2c)
            if sample is None:
                age_text, stale = "", False
            else:
                age_ms = getattr(sample, f"{name}_age_ms")
                limit_ms = (self.active_settings.sample_timeout_us / 1000
                            if self.active_settings is not None else 30)
                stale = age_ms > limit_ms
                age_text = f"idade {age_ms:.1f} ms" if stale else ""
            dpg.set_value(f"{name}_age", age_text)
            dpg.configure_item(f"{name}_age", show=stale)

    def restore_suspended_auto_y(self):
        """Religa o Y automático suspenso por arraste ou zoom ao voltar a seguir o tempo."""
        for name in tuple(self.auto_y_suspended):
            dpg.set_value(f"{name}_auto_y", True)
            self.enable_axis_auto_fit(f"{name}_y")
        self.auto_y_suspended.clear()

    def change_follow(self, sender=None, app_data=None):
        if dpg.get_value("follow"):
            self.restore_suspended_auto_y()
        else:
            for name in ("pendulum", "motor"):
                dpg.set_axis_limits_auto(f"{name}_x")
        self.dirty = True

    def manual_view(self, sender=None, app_data=None):
        hovered = [name for name in ("pendulum", "motor") if dpg.is_item_hovered(f"{name}_plot")]
        if not hovered:
            return
        for name in hovered:
            if dpg.get_value(f"{name}_auto_y"):
                dpg.set_value(f"{name}_auto_y", False)
                self.auto_y_suspended.add(name)
                self.freeze_axis(f"{name}_y")
            elif dpg.get_item_configuration(f"{name}_y")["auto_fit"]:
                self.freeze_axis(f"{name}_y")
        if dpg.get_value("follow"):
            dpg.set_value("follow", False)
            self.change_follow()

    def refit_hovered_plot(self, sender=None, app_data=None):
        """Duplo clique no gráfico religa o Y automático desse eixo."""
        hovered = [name for name in ("pendulum", "motor") if dpg.is_item_hovered(f"{name}_plot")]
        if not hovered:
            return
        for name in hovered:
            dpg.set_value(f"{name}_auto_y", True)
            self.auto_y_suspended.discard(name)
            self.enable_axis_auto_fit(f"{name}_y")
        self.dirty = True

    def toggle_pause(self):
        self.paused = not self.paused
        self.paused_end_s = (self.latest[0].time_us / 1e6
                             if self.paused and self.latest is not None else None)
        dpg.configure_item("pause", label="Retomar" if self.paused else "Pausar")
        message = "Gráfico pausado · recepção e CSV continuam" if self.paused else ""
        dpg.set_value("monitor_notice", message)
        self.dirty = True

    def refresh_curves(self, following):
        """Reconstrói as curvas visíveis a partir do histórico.

        Com `following`, a janela acompanha a última amostra. Sem ele, mantém
        os limites atuais do eixo X: a pausa e a troca de visibilidade não
        deslocam o gráfico.
        """
        following = bool(following) and self.latest is not None
        if following:
            end_s = self.latest[0].time_us / 1e6
            window_s = dpg.get_value("window_s")
            if not math.isfinite(window_s) or window_s <= 0:
                window_s = self.args.window
                dpg.set_value("window_s", window_s)
            start_s, end_s = max(0, end_s - window_s), max(window_s, end_s)
            for name in ("pendulum", "motor"):
                dpg.set_axis_limits(f"{name}_x", start_s, end_s)
        for name in ("pendulum", "motor"):
            if not following:
                start_s, end_s = dpg.get_axis_limits(f"{name}_x")
                if self.paused and self.paused_end_s is not None:
                    # Durante a pausa o histórico continua crescendo; a curva
                    # habilitada mostra só o trecho congelado.
                    end_s = min(end_s, self.paused_end_s)
            visible = []
            for point in reversed(self.history):
                if point.time_us / 1e6 < start_s:
                    break
                if point.time_us / 1e6 <= end_s:
                    visible.append(point)
            visible.reverse()
            sources = tuple(source for suffix, source in CURVE_SERIES
                            if dpg.get_value(f"{name}_show_{suffix}"))
            control_visible = tuple(point for point in self.control_history
                                    if start_s <= point.time_us / 1e6 <= end_s)
            data_by_source = curves_data(
                visible, (name,), sources,
                control_history=control_visible if name == "motor" else (),
            )
            for suffix, source in CURVE_SERIES:
                if source not in sources:
                    continue
                dpg.set_value(f"{name}_{suffix}", data_by_source[(name, source)])

    def fit_axis_to_curves(self, name):
        """Ajusta o Y manual ao trecho exibido, incluindo a curva recém-mostrada."""
        values = []
        for suffix, _source in CURVE_SERIES:
            if not dpg.get_value(f"{name}_show_{suffix}"):
                continue
            values.extend(value for value in dpg.get_value(f"{name}_{suffix}")[1]
                          if math.isfinite(value))
        if not values:
            return
        lower, upper = min(values), max(values)
        padding = max((upper - lower) * 0.05, 0.01)
        self.freeze_axis(f"{name}_y", lower - padding, upper + padding)

    def toggle_curve(self, sender, app_data, curve_tag):
        dpg.configure_item(curve_tag, show=app_data)
        self.dirty = True
        if not app_data:
            return
        # A curva marcada mostra o trecho guardado já neste quadro; a janela
        # fica nos limites atuais para a troca não deslocar o gráfico.
        self.refresh_curves(False)
        name = curve_tag.split("_", 1)[0] if isinstance(curve_tag, str) else ""
        if name not in ("pendulum", "motor") and isinstance(sender, str):
            name = sender.split("_show_", 1)[0]
        if name not in ("pendulum", "motor"):
            return
        if dpg.get_value(f"{name}_auto_y"):
            self.enable_axis_auto_fit(f"{name}_y")
        else:
            self.fit_axis_to_curves(name)

    def change_window(self):
        dpg.set_value("follow", True)
        self.restore_suspended_auto_y()
        self.dirty = True

    def enable_axis_auto_fit(self, tag):
        """Religa o auto-fit nativo do eixo Y (configuração e limites automáticos)."""
        dpg.configure_item(tag, auto_fit=True)
        dpg.set_axis_limits_auto(tag)
        self.axes_to_release.pop(tag, None)

    def freeze_axis(self, tag, lower=None, upper=None):
        """Desliga o auto-fit mantendo os limites atuais ou aplicando os informados."""
        dpg.configure_item(tag, auto_fit=False)
        if lower is None:
            self.axes_to_release.pop(tag, None)
            dpg.set_axis_limits_auto(tag)
            return
        dpg.set_axis_limits(tag, lower, upper)
        # Libera os limites para a interação do mouse após o desenho.
        self.axes_to_release[tag] = 2

    def reset_view(self):
        dpg.set_value("follow", True)
        self.auto_y_suspended.clear()
        # Mantém −π..π apenas como padrão dos campos de escala manual.
        dpg.set_value("y_min", -math.pi)
        dpg.set_value("y_max", math.pi)
        for name in ("pendulum", "motor"):
            dpg.set_value(f"{name}_auto_y", True)
            self.enable_axis_auto_fit(f"{name}_y")
        self.dirty = True

    def change_y_scale(self):
        self.auto_y_suspended.clear()
        for name in ("pendulum", "motor"):
            tag = f"{name}_y"
            if dpg.get_value(f"{name}_auto_y"):
                self.enable_axis_auto_fit(tag)
            else:
                self.freeze_axis(tag)
        self.dirty = True

    def apply_y_range(self):
        lower, upper = dpg.get_value("y_min"), dpg.get_value("y_max")
        if not math.isfinite(lower) or not math.isfinite(upper) or lower >= upper:
            dpg.set_value("command_status", "Escala inválida: mínimo e máximo devem ser finitos e mínimo < máximo.")
            return
        self.auto_y_suspended.clear()
        for name in ("pendulum", "motor"):
            dpg.set_value(f"{name}_auto_y", False)
            self.freeze_axis(f"{name}_y", lower, upper)
        self.dirty = True

    def zoom(self, sender, app_data, factor):
        dpg.set_value("follow", False)
        for name in ("pendulum", "motor"):
            if dpg.get_value(f"{name}_auto_y"):
                self.auto_y_suspended.add(name)
            dpg.set_value(f"{name}_auto_y", False)
            dpg.configure_item(f"{name}_y", auto_fit=False)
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
        visible = {name for name in ("pendulum", "motor") if dpg.is_item_visible(f"{name}_plot")}
        if visible - self.visible_plots:
            self.dirty = True
        self.visible_plots = visible
        # ImPlot cria os eixos no primeiro desenho; manter limites por dois quadros.
        for axis, frames in list(self.axes_to_release.items()):
            if frames == 1:
                dpg.set_axis_limits_auto(axis)
                del self.axes_to_release[axis]
            else:
                self.axes_to_release[axis] = frames - 1
        if not self.window_identity_done and self.window_identity_attempts < 10:
            self.window_identity_attempts += 1
            self.apply_window_identity()

    def clear_history(self):
        self.history.clear()
        self.control_history.clear()
        for name in ("pendulum", "motor"):
            for suffix in ("curve", "raw_curve", "i2c_curve"):
                dpg.set_value(f"{name}_{suffix}", [[], []])
        self.dirty = True

    @property
    def calibration_busy(self):
        """Verdadeiro enquanto a placa coleta, calcula ou aplica uma calibração."""
        status = self.calibration_status
        return (self.encoder_calibration_active
                or (status is not None and status.state in (1, 2)))

    def calibration_block_reason(self):
        """Motivo para recusar um novo pedido de calibração; None libera."""
        if (not self.connected or self.active_settings is None or self.request_action is not None
                or self.calibration_busy or self.lqr_calibrating):
            return "Aguarde a conexão e a confirmação dos ajustes"
        if self.active_settings.read_mode != "ANALOG":
            return "Aplique a leitura analógica antes de calibrar"
        return None

    def send_encoder_calibration(self, encoder, mode, tag):
        """Envia somente o pedido; coleta, cálculo e aplicação são do firmware.

        A calibração não grava na NVS: a única gravação é o botão de gravar.
        """
        name = CALIBRATION_NAMES[encoder]
        try:
            if self.motor_powered:
                raise ValueError("Desarme o motor antes de calibrar o encoder")
            reason = self.calibration_block_reason()
            if reason is not None:
                raise ValueError(reason)
            if self.control_status is not None and self.control_status.calibrating:
                raise ValueError("Aguarde o ensaio em andamento terminar ou use Parar motor")
        except ValueError as error:
            dpg.set_value(f"{name}_calibration_status", str(error))
            return False
        if not self.send_request("CALIBRATION", calibration=(encoder, mode, 1)):
            dpg.set_value(f"{name}_calibration_status",
                          "Não foi possível enviar o pedido de calibração.")
            return False
        self.encoder_calibration_active = True
        self.calibration_tag = tag
        self.calibration_encoder = encoder
        dpg.set_value(f"{name}_calibration_status", "Coleta solicitada; aguardando a placa.")
        return True

    def start_calibration(self, sender, app_data, name):
        """Calibra a volta completa do encoder, já alinhando a referência ao I2C."""
        self.send_encoder_calibration(0 if name == "motor" else 1, 0, f"{name}_calibrate")

    def finish_calibration(self, sender=None, app_data=None, user_data=None):
        """Conclui a coleta ativa sem esperar o percurso total de 180 graus.

        O anteparo da haste limita o curso; o firmware aceita a conclusão
        quando a cobertura mínima do ajuste já foi atingida.
        """
        status = self.calibration_status
        if status is None or status.state != 1:
            return
        name = CALIBRATION_NAMES[status.encoder]
        if (status.mode == 0
                and status.coverage_deg < CALIBRATION_FINISH_MIN_COVERAGE_DEG):
            missing = CALIBRATION_FINISH_MIN_COVERAGE_DEG - status.coverage_deg
            dpg.set_value(
                f"{name}_calibration_status",
                f"Faltam {missing}° para concluir (cobertura {status.coverage_deg}°/"
                f"{CALIBRATION_FINISH_MIN_COVERAGE_DEG}°); continue varrendo. "
                "A coleta conclui sozinha ao atingir o mínimo.")
            return
        if not self.send_request(
                "CALIBRATION", calibration=(status.encoder, status.mode, 2)):
            dpg.set_value(f"{name}_calibration_status",
                          "Não foi possível enviar a conclusão da calibração.")
            return
        self.encoder_calibration_active = True
        dpg.set_value(f"{name}_calibration_status",
                      "Conclusão solicitada; calculando a curva...")

    def start_center_adc_calibration(self, sender=None, app_data=None):
        self.send_encoder_calibration(1, 1, "pendulum_calibrate_center")

    def start_motor_spin_calibration(self, sender=None, app_data=None, user_data=None):
        self.send_encoder_calibration(0, 0, "motor_calibrate")

    def cancel_calibration(self, sender=None, app_data=None, user_data=None):
        if not self.calibration_busy:
            return
        status = self.calibration_status
        encoder = status.encoder if status is not None else 1
        mode = status.mode if status is not None else 0
        name = CALIBRATION_NAMES[encoder]
        if not self.send_request("CALIBRATION", calibration=(encoder, mode, 0)):
            return
        self.encoder_calibration_active = False
        self.calibration_tag = None
        dpg.set_value(f"{name}_calibration_status",
                      "Cancelamento solicitado; aguardando a placa.")

    def present_calibration_status(self, status):
        """Apresenta o estado vindo da placa, sem acumular amostras localmente."""
        self.calibration_status = status
        name = CALIBRATION_NAMES[status.encoder]
        if status.state in (1, 2):
            self.encoder_calibration_active = True
            message = calibration_text(status)
            if status.state == 1 and status.mode == 0:
                message += (f" · mín. {CALIBRATION_FINISH_MIN_COVERAGE_DEG}° "
                            "para concluir")
        elif status.state == 3:
            self.encoder_calibration_active = False
            self.calibration_tag = None
            # A calibração só aplica; gravar na NVS é exclusivamente o botão.
            message = calibration_text(status) + " Use Gravar ajustes na placa para persistir."
        elif status.state == 4:
            self.encoder_calibration_active = False
            self.calibration_tag = None
            message = calibration_text(status)
        else:
            self.encoder_calibration_active = False
            self.calibration_tag = None
            message = "Calibração cancelada; nenhum ajuste foi alterado."
        dpg.set_value(f"{name}_calibration_status", message)
        self.configure_settings_buttons()

    @staticmethod
    def setting_fields():
        return tuple(name for name in SETTING_LABELS
                     if name not in ("read_mode", "balance_max_offset_mdeg")
                     and not name.endswith("_adc_correction_mv"))

    def write_settings_form(self, settings):
        self.form_settings = settings
        form = settings_to_form(settings)
        dpg.set_value("mode", form["read_mode"])
        for name in self.setting_fields():
            dpg.set_value(f"setting_{name}", form[name])
        for name in ("motor", "pendulum"):
            nonlinear = any(getattr(settings, f"{name}_adc_correction_mv"))
            dpg.set_value(f"{name}_adc_correction_status",
                          "ADC: correção por 32 faixas." if nonlinear else "ADC: conversão linear.")
        self.configure_filter_fields(order=form["filter_order"])

    def read_settings_form(self):
        form = {name: dpg.get_value(f"setting_{name}") for name in self.setting_fields()}
        form["read_mode"] = dpg.get_value("mode")
        return form_to_settings(form, base=getattr(self, "form_settings", self.active_settings))

    def form_has_pending_edits(self, settings=None):
        """Campos do formulário diferentes do conjunto que a placa executa."""
        base = self.active_settings if settings is None else settings
        if base is None:
            return False
        try:
            return self.read_settings_form() != base
        except ValueError:
            return True

    @property
    def motor_powered(self):
        # Na falha, o driver já pediu a parada. O diagnóstico de PWM conserva
        # o ciclo do disparo e pode ainda mostrar EN=1; não é o estado atual.
        if self.control_status is not None and self.control_status.driver_error:
            return False
        return (self.motor_drive_diagnostic is not None
                and bool(self.motor_drive_diagnostic.enable_requested))

    @property
    def motor_armed(self):
        return (self.motor_powered
                and (self.motion_status is None or self.motion_status.mode == 0)
                and (self.control_status is None or not self.control_status.enabled))

    def motor_state_text(self):
        if self.control_status is None:
            return "aguardando estado do controle"
        if self.control_status.enabled:
            return "Controle ativado"
        if self.motion_status is not None and self.motion_status.mode:
            return "manual: " + ("", "torque", "velocidade", "posição")[self.motion_status.mode]
        if self.control_status.calibrating:
            return "ensaio em andamento"
        return "motor armado · torque zero" if self.motor_armed else "motor desabilitado"

    def control_status_text(self):
        value = self.control_status
        if value is None:
            return None
        fault_text = f"última falha: {FAULT_LABELS[value.fault]}" if value.fault else "sem falha"
        return (
            f"{self.motor_state_text()} · {fault_text} · driver 0x{value.driver_error:x}\n"
            f"haste {value.pendulum_angle_urad / 1e6:.3f} rad · "
            f"velocidades {value.pendulum_speed_urad_s / 1e6:.2f} / "
            f"{value.wheel_speed_urad_s / 1e6:.2f} rad/s · "
            f"torque {value.torque_unm / 1e6:.5f} N·m\n"
            f"Iq alvo {value.target_current_ma / 1000:.3f} A · "
            f"Id/Iq {value.current_d_ma / 1000:.3f} / {value.current_q_ma / 1000:.3f} A · "
            f"períodos perdidos {value.missed_periods}"
        )

    def arm_block_reason(self):
        """Motivo para recusar armar, com o estado confirmado (sem DPG).

        O manual do motor usa esta resposta porque um comando manual também
        exige alinhamento; a ponte já energizada fica na decisão de envio.
        """
        return alignment_block_reason(self.control_status, self.motor_diagnostic,
                                      self.balance_status)

    def motor_test_block_reason(self, action):
        if self.motor_powered:
            return "Desarme o motor antes de iniciar um ensaio."
        if self.control_status is None:
            return "Aguarde a placa informar o estado do alinhamento."
        if self.control_status.calibrating:
            return "Aguarde o ensaio em andamento terminar ou use Parar motor."
        if (self.control_status.driver_error
                or (self.motor_diagnostic is not None and self.motor_diagnostic.fault)):
            return "Use Parar motor para limpar a falha antes de iniciar outro ensaio."
        if (not self.control_status.calibrated
                or (self.motor_result is not None and self.motor_result.stage in (13, 14))):
            return ("Antes de R/L ou KV, clique em 1. Identificar polos e alinhar, com a roda livre. "
                    "Gravar ajustes na placa conserva o alinhamento compatível após reiniciar. "
                    "Sem zero elétrico nos parâmetros salvos, essa etapa ainda é necessária. "
                    "Alterar a referência do encoder ou testar sem encoder exige novo alinhamento.")
        resistance = self.motor_result.resistance_mohm if self.motor_result is not None else 0
        if self.active_settings is not None:
            resistance = max(resistance, self.active_settings.motor_resistance_mohm)
        if action == "MEASURE_KV" and resistance <= 0:
            return "Para medir KV, meça R/L ou aplique uma resistência de fase conhecida."
        return None

    def lqr_block_reason(self):
        """Motivo para recusar ativar o LQR, com o estado confirmado (sem DPG)."""
        return lqr_guard_reason(self.control_status, self.active_settings,
                                self.motor_diagnostic, self.balance_status)

    def settings_block_reason(self):
        """Motivo pelo qual Aplicar/Gravar estão indisponíveis, mostrado junto da barra."""
        if not self.connected:
            return "Conecte a placa para aplicar ou gravar ajustes."
        if self.request_action is not None:
            return "Aguarde a confirmação da placa antes de aplicar ou gravar."
        if (self.calibration_busy or self.center_capture_start_us is not None
                or self.vertical_center_calibration is not None or self.lqr_calibrating):
            return "Aguarde a calibração terminar para aplicar ou gravar ajustes."
        if self.active_settings is None:
            return "Aguarde os ajustes confirmados da placa."
        if self.motor_powered:
            return "Desarme o motor para aplicar ou gravar ajustes."
        return None

    def drive_state_fresh(self):
        """Estado do acionamento recente, ou driver em falha (ponte desligada pelo firmware)."""
        if self.control_status is not None and self.control_status.driver_error:
            return True
        return (self.motor_drive_diagnostic is not None
                and time.monotonic() - self.last_motor_drive_s <= 1)

    def read_only_routine_block_reason(self):
        """Motivo para não iniciar uma rotina que só observa a placa, sem acionar o motor."""
        if not self.connected:
            return "Conecte a placa antes de iniciar."
        if self.active_settings is None:
            return "Aguarde os ajustes confirmados da placa."
        if self.latest is None or time.monotonic() - self.last_received_s > 1:
            return "Aguarde leituras recentes da telemetria."
        if self.control_status is None or self.motor_drive_diagnostic is None:
            return "Aguarde o estado do acionamento."
        if not self.drive_state_fresh():
            return "Aguarde o diagnóstico recente do acionamento."
        if self.request_action is not None:
            return "Aguarde a confirmação do pedido pendente."
        if (self.calibration_busy or self.center_capture_start_us is not None
                or self.vertical_center_calibration is not None or self.lqr_calibrating):
            return "Aguarde a calibração em andamento terminar."
        if self.control_status.calibrating:
            return "Aguarde o ensaio em andamento terminar ou use Parar motor."
        if self.control_status.enabled:
            return "Use Parar motor para desligar o controle antes de medir."
        if self.motor_powered:
            return "Desarme o motor (Parar motor) antes de medir."
        return None

    def set_routine_button_active(self, tag, active):
        """Mostra o botão da rotina em andamento como alternado (toggle) e volta ao normal."""
        current = dpg.get_item_theme(tag)
        theme = dpg.get_alias_id("routine_active_theme")
        if not active and current:
            dpg.bind_item_theme(tag, 0)
        elif active and current not in (theme, "routine_active_theme"):
            dpg.bind_item_theme(tag, theme)

    def active_routine_buttons(self):
        """Botões de rotinas longas que estão em andamento agora."""
        active = set()
        if self.lqr_calibrating:
            active.add("start_lqr_calibration")
        if self.vertical_center_calibration is not None:
            active.add("start_vertical_center")
        if self.center_capture_start_us is not None:
            active.add("start_center_calibration")
        if self.calibration_busy and self.calibration_tag is not None:
            active.add(self.calibration_tag)
        if self.active_test_tag is not None:
            active.add(self.active_test_tag)
        return active

    def update_routine_buttons(self):
        """Atualiza o visual de alternância e limpa o ensaio do motor ao terminar."""
        if self.active_test_tag is not None:
            calibrating = self.control_status is not None and self.control_status.calibrating
            if calibrating:
                self.active_test_seen = True
            elif self.active_test_seen or time.monotonic() - self.active_test_since > 3:
                self.active_test_tag = None
                self.active_test_seen = False
        active = self.active_routine_buttons()
        for tag in ROUTINE_BUTTONS:
            self.set_routine_button_active(tag, tag in active)

    def configure_settings_buttons(self):
        self.update_routine_buttons()
        center_collecting = self.center_capture_start_us is not None
        vertical_collecting = self.vertical_center_calibration is not None
        idle = (self.connected and self.request_action is None and not self.calibration_busy
                and not center_collecting and not vertical_collecting
                and not self.lqr_calibrating)
        dpg.configure_item("get_settings", enabled=idle)
        dpg.configure_item("stop_motor", enabled=self.connected)
        dpg.configure_item("reconnect",
                           enabled=self.session.state.connection == CONNECTION_DISCONNECTED)
        active_test = self.control_status is not None and self.control_status.calibrating
        dpg.configure_item("start_lqr_calibration", enabled=idle and not self.motor_powered
                           and not active_test and self.active_settings is not None)
        dpg.configure_item("cancel_lqr_calibration", enabled=self.connected and self.lqr_calibrating)
        dpg.configure_item("start_center_calibration", enabled=idle and not self.motor_powered
                           and not active_test and self.active_settings is not None)
        for tag in ("finish_center_calibration", "cancel_center_calibration"):
            dpg.configure_item(tag, enabled=self.connected and center_collecting)
        dpg.configure_item("start_vertical_center", enabled=idle and not self.motor_powered
                           and not active_test and self.active_settings is not None
                           and self.control_status is not None and not self.control_status.enabled)
        dpg.configure_item("cancel_vertical_center",
                           enabled=self.connected and vertical_collecting)
        # O botão da rotina em andamento fica habilitado e colorido (toggle);
        # um novo clique só repete o aviso de que ela já está em andamento.
        for tag in ("start_lqr_calibration", "start_vertical_center",
                    "start_center_calibration"):
            if tag in self.active_routine_buttons():
                dpg.configure_item(tag, enabled=True)
        driver_fault = ((self.control_status is not None and self.control_status.driver_error != 0)
                        or (self.motor_diagnostic is not None and self.motor_diagnostic.fault != 0))
        available = (idle and self.active_settings is not None and not active_test and not driver_fault
                     and (self.balance_status is None or self.balance_status.save_state != 3))
        block_reason = self.settings_block_reason()
        dpg.set_value("toolbar_hint", block_reason or "")
        command = None
        reason = "Conecte a placa." if not self.connected else None
        if self.connected:
            try:
                command = self.read_motion_command()
            except ValueError as error:
                reason = str(error)
            if reason is None:
                reason = self.arm_block_reason()
        hint = reason or ""
        if not hint and command is not None and command.mode == 2 and command.speed_mrad_s == 0:
            hint = "Velocidade zero mantém o motor parado. Informe um valor maior que zero para girar."
        elif not hint and command is not None and command.mode == 1 and command.torque_unm == 0:
            hint = "Torque zero não acelera o motor."
        elif (not hint and command is not None and command.mode == 3
              and command.position_mrad == 0 and not self.motor_powered):
            hint = "Posição zero mantém o ponto inicial. Arraste o dial ou informe um deslocamento para mover."
        dpg.set_value("motion_input_hint", hint)
        dpg.configure_item("motion_input_hint", show=bool(hint),
                           color=ERROR if reason else WARNING)
        label = ("Manter velocidade zero" if command is not None and command.mode == 2
                 and command.speed_mrad_s == 0 else "Aplicar comando")
        dpg.configure_item("motion_start", enabled=available and reason is None, label=label)
        powered = self.motor_powered
        dpg.configure_item("test_drive",
                           enabled=available and not powered and self.motor_drive_diagnostic is not None)
        # Armar e ativar usam a decisão compartilhada com a ponte: o botão e a
        # dica saem do estado confirmado, sem guards duplicados na GUI.
        arm_reason = self.control_block_reason("ARM")
        enable_reason = self.control_block_reason("ENABLE")
        dpg.configure_item("arm_control", enabled=arm_reason is None)
        dpg.configure_item("quick_arm", enabled=arm_reason is None)
        dpg.set_value("arm_hint", arm_reason or "")
        dpg.configure_item("arm_hint", show=bool(arm_reason))
        dpg.configure_item("enable_control", enabled=enable_reason is None)
        dpg.configure_item("quick_enable", enabled=enable_reason is None)
        dpg.set_value("lqr_ready_hint",
                      enable_reason or "Pronto para ativar o controle perto do centro.")
        if arm_reason is not None:
            quick_reason = "Armar motor: " + arm_reason
        elif enable_reason is not None:
            quick_reason = "Ativar controle: " + enable_reason
        else:
            quick_reason = ""
        dpg.set_value("quick_hint", quick_reason)
        dpg.configure_item("calibrate_motor", enabled=available and not powered)
        for tag, action in (("measure_rl", "MEASURE_RL"), ("measure_kv", "MEASURE_KV")):
            dpg.configure_item(tag, enabled=available and self.motor_test_block_reason(action) is None)
        if not self.connected:
            hint = "Conecte a placa para preparar os ensaios."
        elif self.request_action is not None:
            hint = "Aguarde a confirmação da placa."
        elif active_test:
            hint = "Ensaio em andamento; aguarde o término ou use Parar motor."
        elif powered:
            hint = ("Motor armado com torque zero: desarme antes de iniciar um ensaio ou aplicar ajustes."
                    if self.motor_armed
                    else f"{self.motor_state_text()}: pare o motor antes de iniciar um ensaio ou aplicar ajustes.")
        else:
            hint = (self.motor_test_block_reason("MEASURE_KV")
                    or "Pronto para KV: mantenha a haste presa e a roda livre.")
        dpg.set_value("motor_test_hint", hint)
        dpg.configure_item(
            "adopt_motor_result",
            enabled=available and self.motor_result is not None
            and self.motor_result.stage in (5, 10),
        )
        for tag in ("apply_settings", "save_settings"):
            dpg.configure_item(tag, enabled=idle and self.active_settings is not None and not powered)
        dpg.configure_item("motor_calibrate", enabled=available and not powered)
        dpg.configure_item("pendulum_calibrate", enabled=available and not powered)
        dpg.configure_item("pendulum_calibrate_center", enabled=available and not powered)
        dpg.configure_item("motor_cancel_calibration", enabled=self.calibration_busy)
        dpg.configure_item("pendulum_cancel_calibration", enabled=self.calibration_busy)
        # Concluir só vale para a volta completa do encoder em coleta; o refino
        # central fecha sozinho com a cobertura local.
        collecting = (self.calibration_status is not None
                      and self.calibration_status.state == 1
                      and self.calibration_status.mode == 0)
        for encoder, tag in ((0, "motor_finish_calibration"),
                             (1, "pendulum_finish_calibration")):
            dpg.configure_item(
                tag,
                enabled=(collecting and self.connected
                         and self.calibration_status.encoder == encoder))

    def configure_motion_fields(self):
        mode = MOTOR_MODE_LABELS[dpg.get_value("motion_mode")]
        for index, tag in enumerate(("motion_torque", "motion_speed", "motion_position"), 1):
            dpg.configure_item(tag, show=index == mode)
        dpg.configure_item("motion_direction", show=mode == 2)
        self.update_motor_dial()
        self.configure_settings_buttons()

    def read_motion_command(self):
        if self.active_settings is None:
            raise ValueError("Aguarde os ajustes da placa.")
        mode = MOTOR_MODE_LABELS[dpg.get_value("motion_mode")]
        values = []
        for index, (tag, scale) in enumerate((("torque", 1e6), ("speed", 1000), ("position", 1000),
                           ("torque_limit", 1e6), ("speed_limit", 1000),
                           ("velocity_kp", 1e6), ("velocity_ki", 1e6), ("position_kp", 1000))):
            if index < 3 and index + 1 != mode:
                values.append(0)
                continue
            value = dpg.get_value("motion_" + tag)
            if not math.isfinite(value):
                raise ValueError("Use valores finitos para referências, limites e ganhos")
            values.append(int(round(value * scale)))
        if mode == 2:
            values[1] = abs(values[1]) * (-1 if dpg.get_value("motion_direction") == "Horário" else 1)
        command = MotorCommand(mode, *values)
        validate_motor_command(command, self.active_settings)
        return command

    def send_motion(self):
        if self.active_settings is None:
            return False
        reason = self.arm_block_reason()
        if reason is not None:
            dpg.set_value("command_status", reason)
            return False
        try:
            mode = MOTOR_MODE_LABELS[dpg.get_value("motion_mode")]
            if (mode == 3 and self.dial_target_angle_rad is not None
                    and not self.set_dial_target(self.dial_target_angle_rad)):
                raise ValueError("Aguarde uma leitura válida do motor para aplicar a posição do dial")
            return self.send_request("MOTOR", motor=self.read_motion_command())
        except (ValueError, KeyError) as error:
            dpg.set_value("command_status", str(error))
            return False

    def local_control_routine(self):
        """Rotina local que ainda bloqueia comandos novos, fora do BenchState.

        A calibração do LQR entra aqui só entre o pedido e o primeiro estado
        publicado pela sessão; a medição dos batentes, o centro pela vertical e
        a calibração do encoder são medições locais da GUI.
        """
        if self.lqr_calibrating:
            return ROUTINE_LQR_CALIBRATION
        if self.center_capture_start_us is not None:
            return ROUTINE_CENTER_STOPS
        if self.vertical_center_calibration is not None:
            return ROUTINE_VERTICAL_CENTER
        if self.calibration_busy:
            return ROUTINE_ENCODER_CALIBRATION
        return None

    def control_block_reason(self, action):
        """Decisão de ARM/ENABLE/DISABLE, a mesma usada pela ponte do agente."""
        return self.session.control_block_reason(
            action, local_routine=self.local_control_routine())

    def request_control(self, action):
        """Decisão e envio únicos de ARM/ENABLE/DISABLE para botões e ponte.

        Devolve ao chamador o ControlRequest com o request_id ou o motivo da
        recusa, sem ele repetir guards. O DISABLE cancela antes as rotinas
        locais de centro e batentes; a sessão preserva a prioridade da parada
        sobre o pedido pendente e a calibração do LQR.
        """
        if action == "DISABLE":
            if self.center_capture_start_us is not None:
                self.end_center_calibration("Medição dos batentes interrompida por Parar motor.")
            if self.vertical_center_calibration is not None:
                self.cancel_vertical_center("Calibração do centro interrompida por Parar motor.")
        requested = self.session.request_control(
            action, local_routine=self.local_control_routine())
        if not requested.sent:
            dpg.set_value("command_status", requested.reason)
            if action == "DISABLE" and self.lqr_calibrating:
                dpg.set_value("lqr_calibration_status", requested.reason)
            self.configure_settings_buttons()
            return requested
        self.sync_pending_request()
        if action == "DISABLE" and self.lqr_calibrating:
            dpg.set_value("lqr_calibration_status", "Parada solicitada; aguardando a placa.")
        self.configure_settings_buttons()
        dpg.set_value("command_status", {
            "ARM": "Armar enviado à sessão; aguardando a placa.",
            "ENABLE": "Ativação enviada à sessão; aguardando a placa.",
            "DISABLE": "Parada enviada à sessão; aguardando a placa.",
        }[action])
        return requested

    def send_request(self, action, settings=None, motor=None, calibration=None):
        """Envia um pedido e devolve o request_id da sessão, ou None se recusado.

        ARM/ENABLE/DISABLE passam por request_control; o chamador recebe o id
        do pedido ou o motivo da recusa. As demais ações mantêm o fluxo da GUI.
        """
        if action in CONTROL_ACTIONS:
            return self.request_control(action).request_id
        if (self.lqr_calibrating or self.center_capture_start_us is not None
                or self.vertical_center_calibration is not None):
            return None
        if not self.connected or (action != "CALIBRATION" and (
                self.request_action is not None or self.calibration_busy)):
            return None
        if action in ("MEASURE_RL", "MEASURE_KV"):
            reason = self.motor_test_block_reason(action)
            if reason is not None:
                dpg.set_value("command_status", reason)
                return None
        try:
            request_id = self.session.send_request(action, settings=settings, motor=motor,
                                                   calibration=calibration)
        except (ValueError, RuntimeError) as error:
            dpg.set_value("command_status", f"Pedido não enviado: {error}")
            return None
        self.sync_pending_request()
        tag = MOTOR_TEST_BUTTONS.get(action)
        if tag is not None:
            self.active_test_tag = tag
            self.active_test_seen = False
            self.active_test_since = time.monotonic()
        self.configure_settings_buttons()
        dpg.set_value("command_status", "Pedido enviado à sessão; aguardando transmissão e confirmação.")
        return request_id

    def sync_pending_request(self):
        request = self.session.state.pending_request
        self.request_action = request.action if request is not None else None

    # ---- Ponte local do agente -------------------------------------------------
    def start_agent_bridge(self, port=None):
        """Sobe a ponte local; porta ocupada só desabilita o agente, sem fechar a GUI."""
        if self.agent_bridge is not None:
            return self.agent_bridge
        port = DEFAULT_AGENT_PORT if port is None else port
        bridge = AgentBridge(self.handle_agent_request, port=port)
        try:
            bridge.start()
        except (OSError, ValueError) as error:
            print(f"Ponte do agente indisponível em {DEFAULT_AGENT_HOST}:{port}: {error}. "
                  "A GUI continua sem agente.", file=sys.stderr, flush=True)
            return None
        self.agent_bridge = bridge
        return bridge

    def close_agent_bridge(self):
        bridge, self.agent_bridge = self.agent_bridge, None
        if bridge is not None:
            bridge.close()

    @property
    def agent_port(self):
        return self.agent_bridge.port if self.agent_bridge is not None else None

    def drain_agent_requests(self):
        """Executa os pedidos pendentes na thread da GUI; a ponte nunca derruba o laço."""
        bridge = self.agent_bridge
        if bridge is None:
            return
        try:
            bridge.handle_pending(AGENT_PENDING_LIMIT)
        except Exception as error:  # noqa: BLE001 - falha da ponte não pode encerrar a GUI
            print(f"Ponte do agente encerrada após falha: {error}", file=sys.stderr, flush=True)
            self.close_agent_bridge()

    def handle_agent_request(self, method, params=None):
        """Atende um pedido do agente na thread da GUI; ValueError vira erro na resposta."""
        if params is None:
            params = {}
        if not isinstance(params, dict):
            raise ValueError("params precisa ser um objeto JSON")
        handlers = {
            "ping": self._agent_ping,
            "status": self._agent_status,
            "samples": self._agent_samples,
            "settings": self._agent_settings,
            "apply": self._agent_apply,
            "save": self._agent_save,
            "arm": self._agent_arm,
            "stop": self._agent_stop,
            "enable": self._agent_enable,
            "disable": self._agent_disable,
            "lqr.start": self._agent_lqr_start,
            "lqr.cancel": self._agent_lqr_cancel,
            "center.start": self._agent_center_start,
            "center.finish": self._agent_center_finish,
            "center.cancel": self._agent_center_cancel,
        }
        handler = handlers.get(method)
        if handler is None:
            raise ValueError(f"Método desconhecido: {method!r}")
        return handler(params)

    def _agent_ping(self, params):
        bridge = self.agent_bridge
        return {"pong": True,
                "host": bridge.host if bridge is not None else DEFAULT_AGENT_HOST,
                "port": self.agent_port, "protocol_version": AGENT_PROTOCOL_VERSION}

    def _agent_status(self, params):
        state = self.session.state
        sample, stats = self.latest if self.latest is not None else (None, None)
        now_s = time.monotonic()
        return {
            "connected": self.connected,
            "connection": state.connection,
            "serial_port": state.port,
            "link_error": state.link_error,
            "agent": {"host": self.agent_bridge.host if self.agent_bridge is not None
                               else DEFAULT_AGENT_HOST,
                      "port": self.agent_port, "protocol_version": AGENT_PROTOCOL_VERSION},
            "active_settings": _agent_value(self.active_settings),
            "saved_settings": _agent_value(state.saved_settings),
            "latest_sample": _agent_sample(sample),
            "latest_sample_age_s": now_s - self.last_received_s if sample is not None else None,
            "stats": _agent_value(stats),
            "control_status": _agent_value(self.control_status),
            "motor_drive": _agent_value(self.motor_drive_diagnostic),
            "motor_diagnostic": _agent_value(self.motor_diagnostic),
            "current_sense": _agent_value(state.current_sense),
            "last_reply": _agent_value(state.last_reply),
            "balance": _agent_value(self.balance_status),
            "motion": _agent_value(self.motion_status),
            "calibration": _agent_value(state.calibration_status),
            "encoder_calibration_active": self.calibration_busy,
            "diagnostics": _agent_value(self.diagnostics),
            "lqr_calibrating": self.lqr_calibrating,
            "lqr_calibration": _agent_calibration_update(state.lqr_calibration),
            "center_capture": self.center_capture_start_us is not None,
            "center_capture_start_us": self.center_capture_start_us,
            "pending_request": _agent_value(state.pending_request),
            "request_action": self.request_action,
        }

    def _agent_samples(self, params):
        count = params.get("count", 100)
        if isinstance(count, bool) or not isinstance(count, int) or not 1 <= count <= AGENT_SAMPLE_LIMIT:
            raise ValueError(f"samples: count precisa ser um inteiro entre 1 e {AGENT_SAMPLE_LIMIT}")
        samples = list(self.history)[-count:]
        return {"count": len(samples), "samples": [_agent_sample(sample) for sample in samples]}

    def _agent_settings(self, params):
        return _agent_value(self.active_settings)

    def _agent_merged_settings(self, params):
        overrides = params.get("settings")
        if not isinstance(overrides, dict) or not overrides:
            raise ValueError("settings precisa ser um objeto JSON com os ajustes")
        current = self.active_settings
        if current is None:
            raise ValueError("Ajustes ativos ainda não foram confirmados pela placa")
        known = {field.name for field in fields(current)}
        unknown = sorted(set(overrides) - known)
        if unknown:
            raise ValueError("Ajustes desconhecidos: " + ", ".join(unknown))
        values = {}
        for name, value in overrides.items():
            if isinstance(getattr(current, name), tuple) and isinstance(value, list):
                value = tuple(value)
            values[name] = value
        try:
            merged = replace(current, **values)
        except TypeError as error:
            raise ValueError(f"Ajustes inválidos: {error}") from None
        validate_settings(merged)
        return merged

    def _agent_apply(self, params):
        settings = self._agent_merged_settings(params)
        reason = self.settings_block_reason()
        if reason is not None:
            raise ValueError(reason)
        request_id = self._agent_send("SET", settings=settings)
        return {"request_id": request_id, "settings": _agent_value(settings)}

    def _agent_save(self, params):
        settings = None
        if params.get("settings") is not None:
            settings = self._agent_merged_settings(params)
        reason = self.settings_block_reason()
        if reason is not None:
            raise ValueError(reason)
        request_id = self._agent_send("SAVE", settings=settings)
        # SAVE é persistência; com settings novos a sessão envia SET antes, e a
        # resposta deixa claro que os valores só valem na NVS após o SAVE.
        return {"request_id": request_id, "applies_before_save": settings is not None}

    def _agent_arm(self, params):
        return self._agent_control("ARM")

    def _agent_enable(self, params):
        return self._agent_control("ENABLE")

    def _agent_stop(self, params):
        return self._agent_control("DISABLE")

    def _agent_disable(self, params):
        return self._agent_control("DISABLE")

    def _agent_control(self, action):
        """Envia ARM/ENABLE/DISABLE pela mesma decisão e envio dos botões.

        O motivo da recusa vem direto do ControlRequest (não do texto da tela)
        e vira a mensagem de erro JSON da ponte; o id do pedido volta no result.
        """
        requested = self.request_control(action)
        if not requested.sent:
            raise ValueError(requested.reason or f"Pedido {action} recusado pela GUI")
        return {"request_id": requested.request_id}

    def _agent_lqr_start(self, params):
        if not self.connected:
            raise ValueError("Placa desconectada; conecte a placa pela GUI antes de calibrar")
        if self.lqr_calibrating:
            raise ValueError("A calibração automática do LQR já está em andamento")
        # Mesmo caminho do botão: valida os pré-requisitos e enfileira START na sessão.
        if not self.start_lqr_calibration():
            message = dpg.get_value("lqr_calibration_status") or "Calibração do LQR não iniciada"
            raise ValueError(message)
        return {"started": True, "lqr_calibrating": self.lqr_calibrating}

    def _agent_lqr_cancel(self, params):
        if not self.connected:
            raise ValueError("Placa desconectada; conecte a placa pela GUI antes de cancelar")
        if not self.lqr_calibrating:
            raise ValueError("A calibração automática do LQR não está em andamento")
        try:
            queued = self.session.cancel_lqr_calibration()
        except RuntimeError as error:
            raise ValueError(str(error)) from None
        if queued:
            dpg.set_value("lqr_calibration_status", "Cancelamento solicitado; aguardando a placa.")
            self.configure_settings_buttons()
            return {"cancel_requested": True, "command": "CANCEL"}
        # A rotina ainda não publicou o primeiro estado: o DISABLE do botão
        # Cancelar interrompe a mesma rotina sem esperar essa atualização.
        if not self.cancel_lqr_calibration():
            message = dpg.get_value("lqr_calibration_status") or "Calibração não cancelada"
            raise ValueError(message)
        return {"cancel_requested": True, "command": "DISABLE"}

    def _agent_center_start(self, params):
        if self.center_capture_start_us is not None:
            raise ValueError("A medição dos batentes já está em andamento")
        self.start_center_calibration()
        if self.center_capture_start_us is None:
            message = dpg.get_value("center_calibration_status") or "Medição dos batentes não iniciada"
            raise ValueError(message)
        return {"started": True, "start_time_us": self.center_capture_start_us}

    def _agent_center_finish(self, params):
        if self.center_capture_start_us is None:
            raise ValueError("A medição dos batentes não está em andamento")
        result = self.finish_center_calibration()
        if result is None:
            message = dpg.get_value("center_calibration_status") or "Medição dos batentes não concluída"
            raise ValueError(message)
        # A medição só altera o formulário; SET e SAVE continuam explícitos.
        return {
            "finished": True,
            "stroke_mdeg": result["stroke_mdeg"],
            "stop_lower_mdeg": result["stop_lower_mdeg"],
            "stop_upper_mdeg": result["stop_upper_mdeg"],
            "pendulum_zero_mdeg": result["pendulum_zero_mdeg"],
            "message": dpg.get_value("center_calibration_status"),
            "applied": False,
            "saved": False,
        }

    def _agent_center_cancel(self, params):
        if self.center_capture_start_us is None:
            raise ValueError("A medição dos batentes não está em andamento")
        self.end_center_calibration("Medição cancelada.")
        return {"cancelled": True}

    def _agent_send(self, action, settings=None):
        """Envia SET/SAVE pelos mesmos guards dos botões; devolve o request_id."""
        if not self.connected:
            raise ValueError("Placa desconectada; conecte a placa pela GUI antes de enviar comandos")
        if self.request_action is not None:
            raise ValueError("Aguarde a confirmação do pedido pendente na placa")
        if self.lqr_calibrating:
            raise ValueError("Calibração automática do LQR em andamento; use stop antes")
        request_id = self.send_request(action, settings=settings)
        if request_id is None:
            message = dpg.get_value("command_status") or f"Pedido {action} recusado pela GUI"
            raise ValueError(message)
        return request_id

    def get_settings(self):
        self.discarded_changes = self.form_has_pending_edits()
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
            settings = self.read_settings_form()
        except ValueError as error:
            dpg.set_value("command_status", f"Ajustes inválidos: {error}")
            return
        if settings == self.active_settings:
            self.send_request("SAVE")
            return
        # A placa grava o conjunto aplicado. Aplicar o formulário antes evita que
        # valores recém-medidos fiquem só na tela e pareçam salvos.
        self.send_request("SAVE", settings)

    def finish_request(self, message):
        self.request_action = None
        self.discarded_changes = False
        dpg.set_value("command_status", message)
        self.configure_settings_buttons()

    def receive_settings(self, settings, show_form):
        if self.active_settings is not None and settings != self.active_settings:
            if self.center_capture_start_us is not None:
                self.end_center_calibration("Ajustes mudaram; repita a medição dos batentes.")
            self.clear_diagnostics()
            if self.calibration_busy:
                dpg.set_value("command_status",
                              "Ajustes da placa mudaram; a calibração em andamento será ignorada.")
            self.history.clear()
            self.control_history.clear()
            self.latest = None
            self.update_sensor_summary()
            self.dirty = True
        self.active_settings = settings
        torque_nm = available_torque_unm(settings) / 1e6
        dpg.configure_item("motion_torque_limit", max_value=torque_nm,
                           min_value=min(0.000001, torque_nm), enabled=torque_nm > 0)
        current_torque = dpg.get_value("motion_torque_limit")
        if not self.motion_torque_initialized and torque_nm > 0:
            dpg.set_value("motion_torque_limit", torque_nm)
            self.motion_torque_initialized = True
        elif math.isfinite(current_torque) and (current_torque > torque_nm
                                                or (current_torque <= 0 and torque_nm > 0)):
            dpg.set_value("motion_torque_limit", torque_nm)
        dpg.configure_item("motion_speed_limit", max_value=(settings.wheel_limit_mrad_s - 1) / 1000,
                           max_clamped=True)
        dpg.set_value("motion_available_torque", f"Torque disponível pelos ajustes: até {torque_nm:.5f} N·m")
        if show_form:
            self.write_settings_form(settings)
        self.update_motor_parameters_hint()
        mode = "analógica" if settings.read_mode == "ANALOG" else "I2C"
        filter_label = {0: "IIR", 1: "FIR", 2: "sem filtro"}.get(settings.filter_type, "?")
        active_filter = (
            ("sem filtro analógico (bypass)" if settings.filter_type == 2 else
             f"{filter_label} ordem {settings.filter_order} · motor {settings.motor_filter_cutoff_hz} Hz · "
             f"haste {settings.pendulum_filter_cutoff_hz} Hz")
            if settings.read_mode == "ANALOG"
            else "sem filtro"
        )
        # Uma linha só com o que a placa executa: modo, filtro, fonte e períodos.
        dpg.set_value(
            "active_mode",
            f"Leitura: {mode} · {active_filter} · {settings.motor_supply_mv / 1000:g} V · "
            f"{settings.motor_period_us / 1000:g}/{settings.pendulum_period_us / 1000:g} ms",
        )
        if not settings.telemetry_enabled:
            dpg.set_value(
                "monitor_notice",
                "Envio de leituras desativado na placa. Reative em Aquisição e filtros, "
                "Ajustes avançados."
            )
        elif not self.paused:
            dpg.set_value("monitor_notice", "")
        self.configure_settings_buttons()

    def clear_diagnostics(self):
        self.motion_status = None
        self.motion_origin_angle_rad = None
        self.dial_target_angle_rad = None
        self.dial_dragging = False
        dpg.set_value("motion_status", "Aguardando estado do controle manual.")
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
            self.session.choose_port(device)
            dpg.delete_item("ports", children_only=True)

    def reconnect(self, sender=None, app_data=None):
        """Retoma a sessão depois de uma queda; a busca continua se não houver porta."""
        if self.session.state.connection != CONNECTION_DISCONNECTED:
            return False
        try:
            self.session.start()
        except (OSError, ValueError, RuntimeError) as error:
            dpg.set_value("command_status", f"Não foi possível reconectar: {link_error_text(str(error))}")
            return False
        dpg.set_value("connection_status", "Reconectando à placa...")
        dpg.set_value("command_status", "Reconectando à placa...")
        self.configure_settings_buttons()
        return True

    @staticmethod
    def confirmed_control_text(state, action):
        """Estado que a placa já confirmou no mesmo instantâneo da resposta.

        A resposta confirma o pedido; a linha de estado continua vindo dos
        quadros da placa. Só acrescenta algo quando o mesmo BenchState usado na
        decisão já mostra a transição correspondente; assim a confirmação não
        antecipa um estado que a placa ainda não informou.
        """
        control = state.control_status
        drive = state.motor_drive
        if action == "ARM":
            if drive is not None and drive.enable_requested:
                return " A placa confirma a ponte energizada."
            return ""
        if action == "ENABLE":
            if control is not None and control.enabled:
                return " A placa confirma o controle ativado."
            return ""
        if action == "DISABLE":
            if control is None and drive is None:
                return ""
            if control is not None and control.enabled:
                return ""
            if drive is not None and drive.enable_requested:
                return ""
            return " A placa confirma o motor desabilitado."
        return ""

    def present_request_outcome(self, outcome, state):
        action = outcome.action
        if outcome.status == "OK":
            messages = {
                "GET": "Ajustes lidos da placa.", "SET": "Ajustes confirmados pela placa.",
                "SAVE": "Ajustes gravados na placa.", "ARM": "Motor armado: ponte ligada com torque zero.",
                "ENABLE": "Controle ativado pela placa.", "DISABLE": "Motor parado.",
                "MOTOR": "Comando manual confirmado pela placa; acompanhe o movimento.",
                "CALIBRATE": "Identificação iniciada; acompanhe o progresso.",
                "MEASURE_RL": "Ensaio de R/L iniciado; acompanhe o progresso.",
                "MEASURE_KV": "Ensaio de KV iniciado; acompanhe o progresso.",
                "TEST_DRIVE": "Teste de acionamento iniciado; depois refaça o alinhamento.",
                "CALIBRATION": "Calibração confirmada pela placa; acompanhe o estado.",
            }
            message = messages.get(action, outcome.message)
            if action in CONTROL_ACTIONS:
                message += self.confirmed_control_text(state, action)
            if action == "CALIBRATE":
                self.alignment_calibration_pending = True
            elif action in ("MEASURE_RL", "MEASURE_KV", "TEST_DRIVE"):
                self.alignment_calibration_pending = False
            if action == "GET":
                if self.session.state.active_settings is not None:
                    self.write_settings_form(self.session.state.active_settings)
                if self.discarded_changes:
                    message = "Ajustes lidos da placa; alterações não aplicadas foram descartadas."
            dpg.set_value("command_status", message)
            if action == "ENABLE":
                self.lqr_enable_confirmed = True
        else:
            messages = {
                "BUSY": "Placa ocupada. Tente novamente.",
                "INVALID": "A placa rejeitou os ajustes; confira faixas e tensões mínima/máxima.",
                "ERROR": "A placa rejeitou a operação; confira o diagnóstico.",
                "error": f"Falha na comunicação: {link_error_text(outcome.message)}. Use Reconectar.",
                "timeout": "Sem confirmação da placa. Confira a conexão e o firmware.",
            }
            message = messages.get(outcome.status, outcome.message)
            if outcome.action == "CALIBRATE":
                self.alignment_calibration_pending = False
            if outcome.action == "CALIBRATION":
                self.encoder_calibration_active = False
                self.calibration_tag = None
                name = CALIBRATION_NAMES[self.calibration_encoder]
                dpg.set_value(f"{name}_calibration_status",
                              f"Calibração não iniciada: {message}")
            dpg.set_value("command_status", message)
        self.discarded_changes = False

    def update_settings_state(self, state):
        edited = self.form_has_pending_edits(state.active_settings)
        if state.pending_request is not None:
            phase = "enviado; aguardando confirmação" if state.pending_request.transmitted else "aguardando transmissão"
            text = f"{state.pending_request.action}: {phase}."
        elif edited:
            text = "Editado no formulário; ainda não enviado à placa."
        elif state.active_settings is None:
            text = "Aguardando ajustes confirmados da placa."
        elif state.saved_settings == state.active_settings:
            text = "Confirmado e gravado na placa nesta sessão."
        else:
            text = "Confirmado na placa; ainda não gravado na NVS nesta sessão."
        dpg.set_value("save_hint", text)

    def present_connection(self, state, previous):
        changed = state.connection != previous.connection or state.port != previous.port
        if changed and state.connected:
            dpg.set_value("connection_status", f"Conectado: {state.port}")
            dpg.delete_item("ports", children_only=True)
        elif changed and state.connection == CONNECTION_DISCONNECTED:
            message = f"Conexão encerrada: {link_error_text(state.link_error)}. Use Reconectar."
            dpg.set_value("connection_status", message)
            dpg.set_value("command_status", message)
        elif changed:
            dpg.set_value("connection_status", state.search_message or "Aguardando conexão.")
        if state.ports != previous.ports:
            self.show_ports(state.ports)
        if state.search_message != previous.search_message and not state.connected:
            dpg.set_value("connection_status", state.search_message or "Procurando a placa...")

    def present_board_reset(self):
        self.history.clear()
        self.control_history.clear()
        self.latest = None
        if self.center_capture_start_us is not None:
            self.end_center_calibration("Placa reiniciada; medição dos batentes descartada.")
        if self.vertical_center_calibration is not None:
            self.cancel_vertical_center("Placa reiniciada; calibração do centro descartada.")
        if self.calibration_busy:
            name = CALIBRATION_NAMES[self.calibration_encoder]
            dpg.set_value(f"{name}_calibration_status",
                          "Placa reiniciada; calibração interrompida.")
        self.encoder_calibration_active = False
        self.calibration_tag = None
        self.calibration_status = None
        self.clear_diagnostics()
        self.control_status = self.motion_status = self.motor_result = None
        self.motor_diagnostic = self.motor_drive_diagnostic = self.balance_status = None
        self.lqr_enable_confirmed = False
        self.alignment_calibration_pending = False
        if self.lqr_calibrating:
            self.reset_lqr_calibration_display("Placa reiniciada; calibração do LQR interrompida.")
        self.active_test_tag = None
        self.active_test_seen = False
        dpg.set_value("motor_drive_diagnostic", "A placa reiniciou; a ponte volta desligada.")

    def present_settings(self, state):
        if state.active_settings is not None:
            reply = state.last_reply
            # A calibração já levou ao formulário só o que ela alterou;
            # reescrever tudo aqui apagaria as edições ainda pendentes.
            show_form = (self.active_settings is None
                         or state.active_settings != self.active_settings
                         or (reply is not None and reply.action == "GET"))
            self.receive_settings(state.active_settings, show_form)
        else:
            self.active_settings = None
        self.twin_panel.reset_live()

    def present_lqr_calibration(self, update, previous_update):
        self.lqr_calibrating = update.active
        self.lock_lqr_calibration_form(update.active)
        dpg.set_value("lqr_calibration_progress", update.progress)
        dpg.set_value("lqr_calibration_status", update.message)
        # A barra global expõe o resultado mesmo com a aba Bancada aberta.
        ended = previous_update is not None and previous_update.active and not update.active
        if ended:
            dpg.set_value("command_status", update.message)
        if update.model is None or update.settings is None:
            return
        validation = update.model.get("validation")
        if validation is None:
            return
        gains = update.settings
        saturated_percent = (100 * validation["voltage_saturated_samples"]
                             / max(1, validation["voltage_samples"]))
        dpg.set_value("lqr_calibration_result",
                      f"Zero: {gains.pendulum_zero_mdeg / 1000:.3f}° · "
                      f"K: {gains.lqr_angle_gain_micro / 1e6:.6f}, "
                      f"{gains.lqr_pendulum_rate_gain_micro / 1e6:.6f}, "
                      f"{gains.lqr_wheel_rate_gain_micro / 1e6:.6f}\n"
                      f"Validação: {validation['duration_s']:.1f} s · "
                      f"ângulo médio {validation['mean_angle_deg']:.3f}° · "
                      f"desvio {validation['standard_deviation_deg']:.3f}°\n"
                      f"Pico de corrente: {validation['current_peak_a']:.3f} A · "
                      f"tensão saturada em {saturated_percent:.1f}% das leituras de validação")

    def present_disconnect(self, state):
        if self.calibration_busy:
            name = CALIBRATION_NAMES[self.calibration_encoder]
            dpg.set_value(f"{name}_calibration_status",
                          "Calibração interrompida: conexão encerrada.")
        self.encoder_calibration_active = False
        self.calibration_tag = None
        self.calibration_status = None
        if self.center_capture_start_us is not None:
            self.end_center_calibration("Conexão encerrada; medição descartada.")
        if self.vertical_center_calibration is not None:
            self.cancel_vertical_center("Conexão encerrada; calibração do centro descartada.")
        self.latest = None
        self.alignment_calibration_pending = False
        if self.lqr_calibrating:
            self.reset_lqr_calibration_display("Conexão encerrada; calibração do LQR interrompida.")
        else:
            self.lock_lqr_calibration_form(False)
        self.active_test_tag = None
        self.active_test_seen = False
        self.control_status = self.motion_status = self.motor_result = None
        self.motor_diagnostic = self.motor_drive_diagnostic = self.balance_status = None
        self.clear_diagnostics()
        dpg.set_value("active_mode", "Leitura: desconectada")
        dpg.set_value("command_status",
                      f"Conexão encerrada: {link_error_text(state.link_error)}. Use Reconectar.")

    def present_status_updates(self, state, previous, now_s):
        # O movimento usa a leitura da ponte deste lote quando os tempos batem.
        for kind, field in (("diagnostic", "motor_encoder_diagnostic"),
                            ("diagnostic", "pendulum_encoder_diagnostic"),
                            ("motor_drive", "motor_drive"), ("motion", "motion_status"),
                            ("control", "control_status"), ("balance", "balance_status"),
                            ("motor", "motor_result"), ("motor_diagnostic", "motor_diagnostic"),
                            ("inductance", "inductance"), ("current_sense", "current_sense"),
                            ("system_diagnostic", "system_diagnostic")):
            value = getattr(state, field)
            if value is None or value == getattr(previous, field):
                continue
            if kind == "diagnostic" and (self.active_settings is None
                                         or value.read_mode == self.active_settings.read_mode):
                self.last_diagnostic_s = now_s
                self.diagnostics[value.sensor.lower()] = value
                dpg.set_value(f"{value.sensor.lower()}_diagnostic", diagnostic_text(value))
                self.update_sensor_summary(self.latest[0] if self.latest else None)
            elif kind == "motion":
                self.motion_status = value
                drive = self.motor_drive_diagnostic
                if not value.mode:
                    self.motion_origin_angle_rad = None
                elif drive is not None and drive.sample_valid and abs(drive.time_us - value.time_us) <= 2000:
                    # Fixar a origem com quadros do mesmo lote evita misturar posição
                    # acumulada a 20 Hz com um ângulo de aquisição mais recente.
                    self.motion_origin_angle_rad = (drive.sample_angle_urad / 1e6 -
                                                    value.actual_position_mrad / 1000) % math.tau
                dpg.set_value("motion_status", motion_text(value))
                state_text = self.control_status_text()
                if state_text is not None:
                    dpg.set_value("control_status", state_text)
                self.configure_settings_buttons()
            elif kind == "inductance":
                dpg.set_value("inductance", inductance_text(value))
            elif kind == "current_sense":
                dpg.set_value("current_sense", current_sense_text(value))
            elif kind == "system_diagnostic":
                dpg.set_value("system_diagnostic", system_diagnostic_text(value))
            elif kind == "motor_diagnostic":
                self.motor_diagnostic = value
                text = motor_diagnostic_text(value)
                if value.fault:
                    dpg.set_value("motor_diagnostics_panel", True)
                    text += "\nUse Parar motor para limpar a falha antes de iniciar outro ensaio."
                dpg.set_value("motor_driver_diagnostic", text)
                self.configure_settings_buttons()
            elif kind == "motor_drive":
                self.motor_drive_diagnostic = value
                self.last_motor_drive_s = now_s
                if value.enable_requested and self.center_capture_start_us is not None:
                    self.end_center_calibration("Motor acionado; medição dos batentes descartada.")
                dpg.set_value("motor_drive_diagnostic", motor_drive_text(value))
                # A ponte muda de estado antes do próximo quadro de controle.
                state_text = self.control_status_text()
                if state_text is not None:
                    dpg.set_value("control_status", state_text)
                self.configure_settings_buttons()
            elif kind == "balance":
                self.balance_status = value
                phases = ("desligado", "medindo rotação inicial", "ajustando", "validado",
                          "limite do ajuste", "pausado")
                saves = ("sem referência validada", "salvo na NVS", "salvará ao parar",
                         "gravando na NVS", "falha ao salvar")
                text = (f"Referência {math.degrees(value.reference_urad / 1e6):+.3f}° · {phases[value.phase]}\n"
                        f"Melhor referência confirmada: {math.degrees(value.validated_reference_urad / 1e6):+.3f}°\n"
                        f"Roda: média {value.wheel_mean_urad_s / 1e6:+.2f} rad/s · "
                        f"RMS {value.wheel_rms_urad_s / 1e6:.2f} rad/s · {saves[value.save_state]}")
                if value.save_state == 4:
                    text += f" (erro 0x{value.save_error:x}); use Gravar ajustes na placa com o motor parado."
                dpg.set_value("balance_status", text)
                self.configure_settings_buttons()
            elif kind == "control":
                was_enabled = self.control_status is not None and self.control_status.enabled
                self.control_status = value
                self.control_history.append(value)
                if ((was_enabled or self.lqr_enable_confirmed) and not value.enabled
                        and not self.lqr_calibrating):
                    message = ("Controle interrompido: " + FAULT_LABELS[value.fault] + "."
                               if value.fault else "Controle desativado pela placa.")
                    dpg.set_value("command_status", message)
                self.lqr_enable_confirmed = bool(value.enabled)
                if (value.enabled or value.calibrating) and self.center_capture_start_us is not None:
                    self.end_center_calibration("Controle acionado; medição dos batentes descartada.")
                dpg.set_value("control_status", self.control_status_text())
                if value.driver_error and self.motor_diagnostic is None:
                    dpg.set_value("motor_driver_diagnostic", "A placa enviou apenas o código genérico. "
                                  "Atualize o firmware para receber a causa, os tempos e as correntes da falha.")
                self.configure_settings_buttons()
            elif kind == "motor":
                self.present_motor_result(value)

    def present_motor_result(self, value):
        previous_result = self.motor_result
        stage = value.stage
        stage_changed = previous_result is None or previous_result.stage != stage
        self.motor_result = value
        self.update_motor_parameters_hint()
        if stage == 11 and stage_changed and self.request_action is None:
            dpg.set_value("command_status", "Ensaio interrompido pela placa. Confira o diagnóstico do driver.")
        if (stage in (5, 10, 14) and stage_changed
                and self.request_action is None and not self.lqr_calibrating):
            # Ao concluir, os valores medidos seguem para o formulário. Aplicar continua explícito.
            copied = previous_result is not None and self.copy_identified_values()
            if stage == 14:
                message = "Teste sem encoder concluído. Refaça o alinhamento antes de medir R/L ou KV."
            elif stage == 5:
                message = ("Alinhamento concluído. Polos copiados para o formulário; revise, "
                           "use Aplicar alterações e depois Gravar ajustes na placa." if copied else
                           "Alinhamento concluído. Os próximos ensaios exigem as condições indicadas abaixo.")
            elif copied:
                message = ("Ensaio concluído. Valores medidos copiados para o formulário; revise, "
                           "use Aplicar alterações e depois Gravar ajustes na placa.")
            else:
                message = "Ensaio concluído. Confira os resultados antes de aplicar ou gravar."
            dpg.set_value("command_status", message)
        if stage == 5 and stage_changed and self.alignment_calibration_pending:
            self.alignment_calibration_pending = False
            dpg.set_value(
                "command_status",
                "Alinhamento concluído. Revise os valores, use Aplicar alterações e "
                "Gravar ajustes na placa para persistir.",
            )
        elif stage == 14:
            self.alignment_calibration_pending = False
        dpg.set_value("motor_test_status", (
            f"{STAGE_LABELS[stage]} · {value.progress}% · erro 0x{value.error:x}\n"
            f"pares de polos {value.pole_pairs} · R {value.resistance_mohm / 1000:.3f} Ω · "
            f"Ld/Lq {value.inductance_d_uh / 1000:.3f} / {value.inductance_q_uh / 1000:.3f} mH\n"
            f"KV {value.kv_milli / 1000:.2f} rpm/Vq · "
            f"Kt estimado {value.torque_constant_unm_a / 1e6:.5f} N·m/A"
        ))
        self.configure_settings_buttons()

    def present_samples(self, state, now_s):
        # Somente a geração atual entra nos gráficos. O contexto do gêmeo acompanha
        # cada amostra para nunca correlacionar um controle que veio do futuro.
        for record in state.samples:
            if record.settings_generation != state.settings_generation:
                continue
            sample = record.sample
            if self.latest and sample.time_us < self.latest[0].time_us:
                self.history.clear()
                self.control_history.clear()
                self.encoder_calibration_active = False
                self.calibration_tag = None
            self.latest = (sample, record.stats)
            self.history.append(sample)
            self.twin_panel.feed(record, now_s)
            self.last_received_s = now_s
            self.dirty = True
        if state.samples and self.latest is not None:
            self.update_sensor_summary(self.latest[0])
            dpg.set_value("sample_status", status_text(*self.latest))
        dpg.set_value("dropped_samples",
                      f"Descartes da apresentação: {state.dropped_samples}")

    def redraw_plots(self, now_s):
        if self.dirty and not self.paused and now_s - self.last_plot_s >= 1 / 60:
            self.refresh_curves(dpg.get_value("follow"))
            self.last_plot_s = now_s
            self.dirty = False
        if dpg.is_item_visible("pendulum_plot"):
            # O eixo em graus apenas espelha o eixo em rad; pode atrasar um quadro.
            lower, upper = dpg.get_axis_limits("pendulum_y")
            dpg.set_axis_limits("pendulum_deg_y", math.degrees(lower), math.degrees(upper))

    def update(self):
        self.resize_layout()
        self.scroll_to_search_hit()
        self.drain_agent_requests()
        now_s = time.monotonic()
        self.poll_system_theme(now_s)
        previous = self.presented_state
        state = self.session.poll(now_s)
        self.connected = state.connected
        self.sync_pending_request()

        self.present_connection(state, previous)
        if state.board_reset_count != previous.board_reset_count:
            self.present_board_reset()
        if state.settings_generation != previous.settings_generation:
            self.present_settings(state)
        outcome = state.request_outcome
        if outcome is not None and outcome != previous.request_outcome:
            self.present_request_outcome(outcome, state)
        calibration = state.lqr_calibration
        if calibration is not None and calibration != previous.lqr_calibration:
            self.present_lqr_calibration(calibration, previous.lqr_calibration)
        if not state.connected and previous.connected:
            self.present_disconnect(state)

        # Apresente as transições do motor antes das amostras e preserve o
        # contexto de cada amostra para o gêmeo.
        self.present_status_updates(state, previous, now_s)
        self.present_samples(state, now_s)
        self.update_motor_dial()
        if (state.calibration_status is not None
                and state.calibration_status != previous.calibration_status):
            self.present_calibration_status(state.calibration_status)
        if self.last_diagnostic_s and now_s - self.last_diagnostic_s > 3:
            self.clear_diagnostics()
        if self.active_settings is not None and not self.active_settings.telemetry_enabled:
            dpg.set_value("sample_status", "Transmissão de ângulos desativada. Aquisição e comandos continuam ativos.")
        elif self.connected and now_s - self.last_received_s > 2:
            dpg.set_value("sample_status", "Sem telemetria recente; verifique a placa e a conexão.")
            self.update_sensor_summary()
        self.configure_settings_buttons()
        self.update_settings_state(state)
        self.twin_panel.update(now_s, state)
        self.control_status = state.control_status
        self.motion_status = state.motion_status
        self.motor_result = state.motor_result
        self.motor_diagnostic = state.motor_diagnostic
        self.motor_drive_diagnostic = state.motor_drive
        self.balance_status = state.balance_status
        self.update_vertical_center(now_s)
        self.presented_state = state
        self.redraw_plots(now_s)


def watch_gui(args):
    dpg.create_context()
    bench = BenchWindow(args)
    try:
        # Callbacks e histórico usam a mesma thread.
        dpg.configure_app(manual_callback_management=True)
        dpg.create_viewport(
            title=APP_TITLE,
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
        if getattr(args, "no_agent", False):
            print("Agente local desativado (--no-agent).", flush=True)
        else:
            bridge = bench.start_agent_bridge(getattr(args, "agent_port", DEFAULT_AGENT_PORT))
            if bridge is not None:
                print(f"Agente local: {bridge.host}:{bridge.port} (somente esta máquina)",
                      flush=True)
        bench.session.start()
        while dpg.is_dearpygui_running():
            dpg.run_callbacks(dpg.get_callback_queue())
            bench.update()
            dpg.render_dearpygui_frame()
            bench.after_render()
            time.sleep(0.001)
    finally:
        bench.close_agent_bridge()
        bench.twin_panel.close()
        bench.session.close()
        dpg.destroy_context()


if __name__ == "__main__":
    options = json.loads(sys.argv[1])
    for name in ("csv", "raw_log"):
        if options.get(name):
            options[name] = Path(options[name])
    watch_gui(SimpleNamespace(**options))
