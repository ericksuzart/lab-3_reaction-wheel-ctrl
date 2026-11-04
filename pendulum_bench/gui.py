"""Janela da bancada: conexão, comandos dos encoders e gráficos interativos."""

import json
import math
import sys
import threading
import time
from collections import deque
from dataclasses import replace
from pathlib import Path
from queue import Empty, Full, Queue
from types import SimpleNamespace

import dearpygui.dearpygui as dpg

from .control import FAULT_LABELS, STAGE_LABELS, motor_diagnostic_text, motor_drive_text, current_sense_text, inductance_text
from .calibration import EncoderCalibration
from .lqr import calibrate_stops
from .lqr_calibration import CANCEL_LQR_CALIBRATION, START_LQR_CALIBRATION
from .diagnostics import diagnostic_summary, diagnostic_text, magnet_warning, system_diagnostic_text
from .settings import SETTING_LIMITS, SETTINGS_FIELDS, BenchSettings, settings_command, validate_settings
from .stream import run_session, status_text
from .motion import (MODE_LABELS as MOTOR_MODE_LABELS, MotorCommand, motor_command, motion_text,
                     dial_point, dial_angle, dial_target_position, available_torque_unm, validate_motor_command)

MODE_LABELS = {"Analógico": "ANALOG", "I2C": "I2C"}
FILTER_LABELS = {"IIR · Butterworth": 0, "FIR · Hamming": 1}
CURVE_LABELS = {"raw_curve": "Antes do filtro", "curve": "Após o filtro", "i2c_curve": "I2C"}
COMMAND_TIMEOUT_S = 3.0
SETTING_LABELS = {
    "balance_adaptation_enabled": "Ajustar equilíbrio para reduzir a rotação da roda",
    "balance_adaptation_time_ms": "Tempo de compensação do giro (s)",
    "balance_max_offset_mdeg": "Deslocamento máximo do equilíbrio (°)",
    "balance_max_rate_mdeg_s": "Velocidade máxima do ajuste (°/s)",
    "motor_period_us": "Intervalo do motor (ms)",
    "pendulum_period_us": "Intervalo da haste (ms)",
    "i2c_hz": "Velocidade I2C (kHz)",
    "i2c_timeout_ms": "I2C: timeout (ms)",
    "oversampling": "Conversões ADC por amostra",
    "motor_filter_cutoff_hz": "Corte do motor (Hz)",
    "pendulum_filter_cutoff_hz": "Corte da haste (Hz)",
    "filter_type": "Tipo de filtro",
    "filter_order": "Ordem",
    "motor_rate_cutoff_hz": "Filtro de velocidade do motor (Hz)",
    "pendulum_rate_cutoff_hz": "Filtro de velocidade da haste (Hz)",
    "adc_vref_mv": "Referência ADC de reserva (V)",
    "motor_min_mv": "ADC a 0° (V)",
    "motor_max_mv": "ADC a 360° (V)",
    "motor_zero_mdeg": "Zero do ângulo (°)",
    "motor_reverse": "Inverter sentido",
    "pendulum_min_mv": "ADC a 0° (V)",
    "pendulum_max_mv": "ADC a 360° (V)",
    "pendulum_zero_mdeg": "Zero do ângulo (°)",
    "pendulum_reverse": "Inverter sentido",
    "telemetry_enabled": "Enviar leituras pela serial",
    "telemetry_period_ms": "Intervalo de envio (ms)",
    "motor_supply_mv": "Tensão da fonte do motor (V)",
    "control_period_us": "Período do LQR (ms)",
    "sample_timeout_us": "Idade máxima da amostra (ms)",
    "sample_skew_us": "Diferença máxima entre sensores (ms)",
    "pendulum_limit_mdeg": "Ângulo máximo da haste (°)",
    "wheel_limit_mrad_s": "Velocidade máxima da roda (rad/s)",
    "lqr_angle_gain_micro": "Ganho do ângulo (N·m/rad)",
    "lqr_pendulum_rate_gain_micro": "Ganho da velocidade da haste (N·m·s/rad)",
    "lqr_wheel_rate_gain_micro": "Ganho da velocidade da roda (N·m·s/rad)",
    "torque_limit_unm": "Teto de torque do motor (N·m)",
    "torque_constant_unm_a": "Constante de torque Kt (N·m/A)",
    "current_limit_ma": "Limite de corrente de fase (A)",
    "motor_voltage_limit_mv": "Limite de tensão de fase (V de pico)",
    "alignment_voltage_mv": "Tensão de alinhamento (V)",
    "current_kp_milli": "PI de corrente: Kp (V/A)",
    "current_ki_milli": "PI de corrente: Ki (V/A/s)",
    "command_timeout_ms": "Timeout da conexão (ms)",
    "motor_pole_pairs": "Pares de polos identificados",
    "motor_resistance_mohm": "Resistência de fase (Ω)",
    "motor_inductance_d_uh": "Indutância d (mH)",
    "motor_inductance_q_uh": "Indutância q (mH)",
    "motor_kv_milli": "KV em relação a Vq (rpm/V)",
}
# A interface usa ms, V e graus; o protocolo conserva us, mV e milésimos de grau.
SETTING_SCALES = {name: 1000 for name in SETTINGS_FIELDS if name.endswith(("_us", "_mv", "_mdeg")) or name == "i2c_hz"}

SETTING_SCALES.update({'control_period_us': 1000, 'sample_timeout_us': 1000, 'sample_skew_us': 1000, 'pendulum_limit_mdeg': 1000, 'wheel_limit_mrad_s': 1000, 'lqr_angle_gain_micro': 1000000, 'lqr_pendulum_rate_gain_micro': 1000000, 'lqr_wheel_rate_gain_micro': 1000000, 'torque_limit_unm': 1000000, 'torque_constant_unm_a': 1000000, 'current_limit_ma': 1000, 'motor_voltage_limit_mv': 1000, 'alignment_voltage_mv': 1000, 'current_kp_milli': 1000, 'current_ki_milli': 1000, 'command_timeout_ms': 1})
SETTING_SCALES.update(balance_adaptation_time_ms=1000, balance_max_rate_mdeg_s=1000)
SETTING_SCALES.update({"motor_resistance_mohm": 1000, "motor_inductance_d_uh": 1000, "motor_inductance_q_uh": 1000, "motor_kv_milli": 1000})
# A aba Motor reúne os limites compartilhados; o LQR conserva seus ganhos e limites da haste.
DRIVER_SETTINGS = ('sample_timeout_us', 'current_limit_ma', 'motor_voltage_limit_mv',
                   'alignment_voltage_mv', 'current_kp_milli', 'current_ki_milli',
                   'torque_constant_unm_a', 'torque_limit_unm')
LQR_SETTINGS = ('control_period_us', 'lqr_angle_gain_micro', 'lqr_pendulum_rate_gain_micro',
                'lqr_wheel_rate_gain_micro', 'pendulum_limit_mdeg',
                'wheel_limit_mrad_s', 'sample_skew_us', 'command_timeout_ms')

MOTOR_SETTINGS = ('motor_pole_pairs', 'motor_resistance_mohm', 'motor_inductance_d_uh', 'motor_inductance_q_uh', 'motor_kv_milli')


def curve_data(history, name, source="filtered"):
    """Quebra a curva em falhas, mudanças de modo e passagens por uma volta."""
    times, angles = [], []
    previous_time_us = None
    previous_angle_rad = None
    previous_mode = None
    prefix = f"{name}_i2c" if source == "i2c" else name
    angle_field = "raw_angle" if source == "raw" else "angle"
    for point in history:
        time_us = getattr(point, f"{prefix}_time_us")
        if source == "i2c" and time_us == 0:
            continue
        if time_us == previous_time_us and point.read_mode == previous_mode:
            continue
        angle_rad = getattr(point, f"{prefix}_{angle_field}_rad")
        valid = getattr(point, f"{prefix}_valid") and angle_rad is not None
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
    """Controles e histórico da bancada."""

    def __init__(self, args):
        self.args = args
        self.pending = Queue(maxsize=256)
        self.commands = Queue(maxsize=1)
        self.messages = Queue()
        self.selected_port = Queue()
        self.stop = threading.Event()
        self.history = deque(maxlen=60000)  # 300 s com envio a cada 5 ms.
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
        self.calibration = None
        self.calibration_stage = None
        self.calibration_deadline_s = 0.0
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
        self.pending_save = False
        self.discarded_changes = False
        self.spin_calibration = False
        self.spin_finished = False
        self.center_capture_start_us = None
        self.lqr_calibrating = False
        self.lqr_enable_confirmed = False
        self.balance_status = None

    def build(self):
        # A fonte inclui acentos e símbolos usados nos rótulos em português.
        font_path = Path("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf")
        if font_path.exists():
            with dpg.font_registry():
                font = dpg.add_font(str(font_path), 16)
            dpg.bind_font(font)
        with dpg.window(tag="bench", label="pendulum_bench"):
            # Ações que leem e gravam na placa ficam no topo, fora das abas.
            with dpg.group(horizontal=True, tag="top_bar"):
                with dpg.group(horizontal=True, tag="top_status"):
                    dpg.add_text("Procurando a placa...", tag="connection_status", wrap=1050)
                    dpg.add_text("Leitura: aguardando", tag="active_mode", color=(170, 180, 195))
                dpg.add_spacer(tag="toolbar_spacer", width=0)
                with dpg.group(horizontal=True, tag="board_toolbar"):
                    dpg.add_button(label="Aplicar alterações", tag="apply_settings",
                                   callback=self.apply_settings, enabled=False)
                    dpg.add_button(label="Salvar na placa", tag="save_settings",
                                   callback=self.save_settings, enabled=False)
                    dpg.add_button(label="Recarregar da placa", tag="get_settings",
                                   callback=self.get_settings, enabled=False)
            with dpg.group(tag="ports"):
                pass
            with dpg.group(horizontal=True, tag="command_bar"):
                dpg.add_button(label="Parar motor", tag="stop_motor", width=120, enabled=False,
                               callback=lambda: self.send_request("DISABLE"))
                dpg.add_text("Aguardando a placa.", tag="command_status", wrap=900, color=(170, 180, 195))
            dpg.add_text(
                "Aplicar vale nesta sessão e não grava na placa. Salvar aplica o formulário "
                "e mantém os ajustes após reiniciar a placa.",
                tag="save_hint",
                color=(170, 180, 195),
                wrap=1050,
            )
            dpg.add_separator()
            with dpg.tab_bar(tag="bench_tabs"):
                with dpg.tab(label="Monitor", tag="monitor_tab"):
                    self.build_monitor_tab()
                with dpg.tab(label="Encoders", tag="encoders_tab"):
                    self.build_encoders_tab()
                with dpg.tab(label="Motor", tag="motor_tab"):
                    self.build_motor_tab()
                with dpg.tab(label="LQR", tag="lqr_tab"):
                    self.build_lqr_tab()
                with dpg.tab(label="Diagnóstico", tag="diagnostics_tab"):
                    self.build_diagnostics_tab()
        with dpg.handler_registry(tag="bench_handlers"):
            dpg.add_mouse_wheel_handler(callback=self.manual_view)
            dpg.add_mouse_down_handler(callback=self.manual_view)
            dpg.add_mouse_click_handler(button=dpg.mvMouseButton_Left, callback=self.begin_motor_dial_drag)
            dpg.add_mouse_drag_handler(button=dpg.mvMouseButton_Left, threshold=0,
                                       callback=self.drag_motor_dial)
            dpg.add_mouse_release_handler(button=dpg.mvMouseButton_Left, callback=self.end_motor_dial_drag)
        with dpg.theme() as stop_theme:
            with dpg.theme_component(dpg.mvButton):
                dpg.add_theme_color(dpg.mvThemeCol_Button, (150, 45, 45))
                dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered, (185, 55, 55))
                dpg.add_theme_color(dpg.mvThemeCol_ButtonActive, (120, 35, 35))
        dpg.bind_item_theme("stop_motor", stop_theme)
        for suffix, color in (
            ("curve", (70, 170, 255, 255)),
            ("raw_curve", (255, 170, 70, 180)),
            ("i2c_curve", (100, 220, 135, 255)),
        ):
            with dpg.theme() as theme:
                with dpg.theme_component(dpg.mvLineSeries):
                    dpg.add_theme_color(dpg.mvPlotCol_Line, color, category=dpg.mvThemeCat_Plots)
            for name in ("pendulum", "motor"):
                dpg.bind_item_theme(f"{name}_{suffix}", theme)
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
                            dpg.add_text("I2C: aguardando leitura", tag=f"{name}_i2c_state", color=(170, 180, 195))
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
                    dpg.add_checkbox(label="Y automático: haste", tag="pendulum_auto_y", default_value=False,
                                     callback=self.change_y_scale)
                    dpg.add_checkbox(label="Y automático: motor", tag="motor_auto_y", default_value=True,
                                     callback=self.change_y_scale)
                with dpg.group(horizontal=True):
                    dpg.add_input_float(label="Mín. (rad)", tag="y_min", default_value=-0.15, width=110)
                    dpg.add_input_float(label="Máx. (rad)", tag="y_max", default_value=math.tau + 0.15, width=110)
                    dpg.add_button(label="Aplicar aos dois", callback=self.apply_y_range)
                    dpg.add_button(label="Zoom +", callback=self.zoom, user_data=0.5)
                    dpg.add_button(label="Zoom -", callback=self.zoom, user_data=2.0)
            dpg.add_text(
                "Pausar congela o gráfico; a aquisição e o registro continuam.",
                tag="monitor_notice",
                color=(170, 180, 195),
                wrap=1050,
            )
            for name, label in (("pendulum", "Haste"), ("motor", "Motor")):
                with dpg.group(horizontal=True):
                    dpg.add_text(f"{label} · exibir:")
                    for suffix, curve_label in CURVE_LABELS.items():
                        dpg.add_checkbox(
                            label=curve_label,
                            tag=f"{name}_show_{suffix}",
                            default_value=True,
                            callback=self.toggle_curve,
                            user_data=f"{name}_{suffix}",
                        )
                with dpg.plot(label=label, tag=f"{name}_plot", height=230, width=-1):
                    dpg.add_plot_legend(no_buttons=True)
                    dpg.add_plot_axis(dpg.mvXAxis, label="Tempo (s)", tag=f"{name}_x", no_initial_fit=True)
                    dpg.add_plot_axis(dpg.mvYAxis, label="Ângulo (rad)", tag=f"{name}_y", no_initial_fit=True)
                    for suffix, curve_label in CURVE_LABELS.items():
                        dpg.add_line_series([], [], label=curve_label, tag=f"{name}_{suffix}", parent=f"{name}_y")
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
        if name.endswith("_reverse") or name in ("telemetry_enabled", "balance_adaptation_enabled"):
            dpg.add_checkbox(label=label, tag=tag, default_value=bool(default))
            return
        lower, upper = SETTING_LIMITS[name]
        if name == "filter_order":
            upper = 3
        scale = SETTING_SCALES.get(name, 1)
        if scale != 1:
            step = 0.0001 if scale == 1000000 else (0.01 if name.endswith(("_mv", "_ma")) else 1)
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
        with dpg.child_window(border=False, width=-1, height=-1):
            dpg.add_text("Ajustes ativos ainda não recebidos.", tag="settings_status", wrap=1050)
            dpg.add_separator()
            self.build_setting("motor_supply_mv")
            dpg.add_text(
                "Informe a tensão da fonte da MKS (12–24 V). O driver usa esse valor para calcular o PWM.",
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
                    "Tipo e ordem comuns aos encoders; cortes independentes.",
                    tag="filter_hint",
                    wrap=1050,
                    color=(170, 180, 195),
                )
                dpg.add_text("", tag="filter_validation", wrap=1050)
            with dpg.collapsing_header(label="Estimativa de velocidade"):
                for name in ("motor_rate_cutoff_hz", "pendulum_rate_cutoff_hz"):
                    self.build_setting(name)
                dpg.add_text("Cortes independentes do filtro angular. Valem para analógico e I2C.", wrap=1050)
            dpg.add_spacer(height=8)
            with dpg.collapsing_header(label="Calibração", tag="calibration_panel"):
                dpg.add_text(
                    "No motor, a calibração gira o rotor pelo próprio acionamento. "
                    "Na haste, percorra devagar os 180°. "
                    "A calibração corrige a curva do ADC e salva na placa.",
                    tag="calibration_hint", wrap=1050
                )
                with dpg.table(header_row=True, policy=dpg.mvTable_SizingStretchSame, borders_innerV=True):
                    dpg.add_table_column(label="Motor · REDUCED (10–90% VCC)")
                    dpg.add_table_column(label="Haste · FULL (0–100% VCC)")
                    with dpg.table_row():
                        for name in ("motor", "pendulum"):
                            with dpg.group():
                                with dpg.group(horizontal=True):
                                    if name == "motor":
                                        dpg.add_button(label="Calibrar com o motor e salvar",
                                                       tag=f"{name}_calibrate",
                                                       callback=self.start_motor_spin_calibration,
                                                       enabled=False)
                                    else:
                                        dpg.add_button(label="Calibrar e salvar", tag=f"{name}_calibrate",
                                                       callback=self.start_calibration, user_data=name,
                                                       enabled=False)
                                    dpg.add_button(label="Cancelar coleta", tag=f"{name}_cancel_calibration",
                                                   callback=self.cancel_calibration, enabled=False)
                                dpg.add_text("Aguardando calibração.", tag=f"{name}_calibration_status", wrap=500)
                                dpg.add_text("", tag=f"{name}_adc_correction_status", wrap=500)
                                if name == "pendulum":
                                    dpg.add_button(label="Refinar perto do centro e salvar", tag="pendulum_calibrate_center",
                                                   callback=self.start_center_adc_calibration, enabled=False)
                                    dpg.add_text("Motor desligado: percorra devagar de −16° a +16°, nos dois sentidos. "
                                                 "Refina a curva ADC sem alterar o zero ou os extremos.", wrap=500)
                                if name == "motor":
                                    dpg.add_text("Gira 1,25 volta em malha aberta e coleta a curva do ADC. "
                                                 "Mantenha a haste presa e a roda livre; exige leitura "
                                                 "analógica e telemetria.",
                                                 wrap=500, color=(170, 180, 195))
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
                            dpg.add_text("Mais conversões exigem mais tempo. Se houver períodos perdidos, "
                                         "reduza as conversões ou aumente os intervalos de aquisição. "
                                         "Lacunas reiniciam o filtro.", wrap=500, color=(170, 180, 195))
                        with dpg.group():
                            for name in ("i2c_hz", "i2c_timeout_ms", "telemetry_period_ms", "telemetry_enabled"):
                                self.build_setting(name)

    def build_motor_tab(self):
        with dpg.group(horizontal=True):
            self.build_motor_parameters()
            with dpg.child_window(tag="motor_dial_panel", width=332, height=-1, border=True):
                dpg.add_text("Motor em tempo real", color=(170, 200, 235))
                self.build_motor_dial()
                dpg.add_text("Azul · ângulo medido", color=(70, 170, 255))
                dpg.add_text("Laranja · posição alvo", tag="motor_dial_target_legend", color=(255, 180, 70))
                dpg.add_separator()
                dpg.add_text("Arraste o marcador para escolher a posição.\nConfirme no botão à esquerda.", wrap=300)
                dpg.add_text("Aguardando leitura.", tag="motor_dial_summary", wrap=300)

    def build_motor_parameters(self):
        with dpg.child_window(tag="motor_parameters_panel", border=False, width=-344, height=-1):
            dpg.add_text("Controle manual", color=(170, 200, 235))
            dpg.add_combo(list(MOTOR_MODE_LABELS), label="Modo", default_value="Posição", tag="motion_mode", width=180,
                          callback=self.configure_motion_fields)
            dpg.add_input_double(label="Limite de torque (N·m)", tag="motion_torque_limit",
                                 default_value=0, width=180, format="%.5f", step=0.0001, step_fast=0.001,
                                 min_value=0.000001, min_clamped=True, max_value=0.001, max_clamped=True,
                                 callback=self.configure_settings_buttons)
            dpg.add_text("", tag="motion_available_torque", color=(170, 180, 195), wrap=520)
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
            with dpg.collapsing_header(label="Ganhos do controle manual"):
                dpg.add_input_double(label="Kp velocidade (N·m por rad/s)", tag="motion_velocity_kp",
                                     default_value=0.005, width=180, format="%.6f", callback=self.configure_settings_buttons)
                dpg.add_input_double(label="Ki velocidade (N·m por rad)", tag="motion_velocity_ki",
                                     default_value=0.01, width=180, format="%.6f", callback=self.configure_settings_buttons)
                dpg.add_input_double(label="Kp posição (1/s)", tag="motion_position_kp",
                                     default_value=2, width=180, format="%.3f", callback=self.configure_settings_buttons)
            dpg.add_text("Aguardando ajustes da placa.", tag="motion_input_hint", wrap=520)
            dpg.add_button(label="Aplicar comando", tag="motion_start", enabled=False,
                           callback=self.send_motion)
            dpg.add_text("Aguardando estado do controle manual.", tag="motion_status", wrap=520)
            dpg.add_text("Referências e ganhos manuais valem nesta sessão.", color=(170, 180, 195), wrap=520)
            dpg.add_separator()
            dpg.add_text("Preparação e calibração", color=(170, 200, 235))
            dpg.add_button(label="Armar com torque zero", tag="arm_control", enabled=False,
                           callback=lambda: self.send_request("ARM"))
            dpg.add_text("Aplicar comando arma automaticamente após o alinhamento.", wrap=520)
            dpg.add_separator()
            dpg.add_text("Identificação pelo ESP32")
            dpg.add_text("Haste presa. Polos/KV: roda livre. R/L: rotor travado mecanicamente.", wrap=520)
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
            dpg.add_text("O teste sem encoder para em 3 s e exige novo alinhamento.", wrap=520)
            dpg.add_text("Aguardando estado do alinhamento.", tag="motor_test_hint", wrap=520)
            dpg.add_text("Aguardando ensaio.", tag="motor_test_status", wrap=520)
            dpg.add_button(label="Copiar resultados para os ajustes", tag="adopt_motor_result",
                           enabled=False, callback=self.adopt_motor_result)
            dpg.add_text("Revise, aplique e salve no topo. O alinhamento compatível também é conservado.", wrap=520)
            with dpg.collapsing_header(label="Diagnóstico do acionamento", tag="motor_diagnostics_panel"):
                dpg.add_text("Aguardando diagnóstico do driver.", tag="motor_driver_diagnostic", wrap=520)
                dpg.add_text("Aguardando EN, PWM e ângulos do acionamento.", tag="motor_drive_diagnostic", wrap=520)
                dpg.add_text("Aguardando ADC e offsets de corrente.", tag="current_sense", wrap=520)
                dpg.add_text("Aguardando pulsos do ensaio de indutância.", tag="inductance", wrap=520)
            with dpg.collapsing_header(label="Parâmetros identificados"):
                dpg.add_text("", tag="motor_parameters_hint", wrap=520, color=(170, 180, 195))
                for name in MOTOR_SETTINGS:
                    self.build_setting(name)
            with dpg.collapsing_header(label="Ajustes do acionamento"):
                dpg.add_text("Corrente, tensão e tempos do FOC, do alinhamento e da aquisição de ângulo.",
                             wrap=520)
                for name in DRIVER_SETTINGS:
                    self.build_setting(name)
                    if name == "motor_voltage_limit_mv":
                        with dpg.tooltip("setting_motor_voltage_limit_mv"):
                            dpg.add_text("Na componente senoidal entre fases, o pico equivale a √3 vezes este valor.\n"
                                         "Para 12 V entre fases, use 6,928 V. O limite de fase não supera fonte/2.")

    def build_motor_dial(self):
        with dpg.drawlist(width=300, height=300, tag="motor_dial"):
            dpg.draw_circle((150, 150), 112, color=(90, 110, 140), fill=(24, 32, 46), thickness=2)
            for index in range(24):
                angle = index * math.tau / 24
                dpg.draw_line(dial_point(angle, 100 if index % 6 == 0 else 106), dial_point(angle, 112),
                              color=(160, 175, 195), thickness=2 if index % 6 == 0 else 1)
            for angle, label in ((0, "0°"), (math.pi / 2, "90°"), (math.pi, "180°"), (3 * math.pi / 2, "270°")):
                x, y = dial_point(angle, 126)
                dpg.draw_text((x - 14, y - 8), label, size=16, color=(170, 180, 195))
            dpg.draw_line((150, 150), dial_point(0, 88), tag="motor_dial_needle",
                          color=(70, 170, 255), thickness=4, show=False)
            dpg.draw_circle((150, 150), 5, color=(70, 170, 255), fill=(70, 170, 255))
            dpg.draw_circle(dial_point(0, 112), 8, tag="motor_dial_target",
                            color=(255, 180, 70), fill=(255, 180, 70), thickness=2, show=False)
            dpg.draw_text((104, 187), "Sem leitura", tag="motor_dial_reading", size=17, color=(170, 180, 195))
            dpg.draw_text((94, 213), "", tag="motor_dial_target_reading", size=15, color=(255, 180, 70))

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
                           color=(70, 170, 255) if valid else (170, 180, 195))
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

    def build_lqr_tab(self):
        with dpg.child_window(border=False, width=-1, height=-1):
            dpg.add_text("Aguardando estado do controle.", tag="control_status", wrap=1050)
            with dpg.group(horizontal=True):
                dpg.add_button(label="Habilitar LQR", tag="enable_control", enabled=False,
                               callback=lambda: self.send_request("ENABLE"))
            dpg.add_text("Aguardando estado da placa.", tag="lqr_ready_hint", wrap=1050)
            dpg.add_text("Habilitar fecha a malha sobre o motor alinhado e exige Kt e ganhos diferentes de zero; "
                         "sem armar antes, a placa liga a ponte junto. Parar desarma e interrompe ensaios.",
                         wrap=1050)
            dpg.add_text("Habilitar LQR mantém o equilíbrio continuamente, sem limite de duração. "
                         "A validação de 25 s pertence somente à calibração.", wrap=1050)
            dpg.add_separator()
            with dpg.collapsing_header(label="Equilíbrio adaptativo", default_open=True):
                for name in ("balance_adaptation_enabled", "balance_adaptation_time_ms",
                             "balance_max_offset_mdeg", "balance_max_rate_mdeg_s"):
                    self.build_setting(name)
                dpg.add_text("Ajusta a referência para reduzir o giro sustentado da roda, preservando o zero geométrico. "
                             "A referência validada é salva ao parar o motor.", wrap=1050)
                dpg.add_text("Aguardando estado do equilíbrio.", tag="balance_status", wrap=1050)
            with dpg.collapsing_header(label="Calibração automática do LQR", default_open=True):
                dpg.add_text("Inicie com a haste apoiada no batente e a roda livre.", wrap=1050)
                dpg.add_text("Quando indicado, leve a haste perto da vertical e solte: uma vez para identificar "
                             "e outra para validar. O motor atual não consegue fazer essa subida sozinho.", wrap=1050)
                dpg.add_text("Usa a fonte selecionada em Encoders e ajusta os filtros e períodos de aquisição. "
                             "Conserva os limites de corrente, tensão e torque. Parar motor cancela a rotina.", wrap=1050)
                with dpg.group(horizontal=True):
                    dpg.add_button(label="Calibrar e salvar LQR", tag="start_lqr_calibration", enabled=False,
                                   callback=self.start_lqr_calibration)
                    dpg.add_button(label="Cancelar calibração", tag="cancel_lqr_calibration", enabled=False,
                                   callback=self.cancel_lqr_calibration)
                dpg.add_progress_bar(tag="lqr_calibration_progress", default_value=0, width=-1)
                dpg.add_text("Aguardando início. A calibração só é salva na NVS após passar na validação de 25 s.",
                             tag="lqr_calibration_status", wrap=1050)
                dpg.add_text("", tag="lqr_calibration_result", wrap=1050)
            with dpg.collapsing_header(label="Centro pelos batentes", default_open=False):
                dpg.add_text("Com o motor parado, percorra lentamente o curso de 180° e permaneça "
                             "2 s em cada batente. O ponto médio vai para o zero da haste.", wrap=1050)
                with dpg.group(horizontal=True):
                    dpg.add_button(label="Iniciar medição dos batentes", tag="start_center_calibration",
                                   enabled=False, callback=self.start_center_calibration)
                    dpg.add_button(label="Concluir medição", tag="finish_center_calibration",
                                   enabled=False, callback=self.finish_center_calibration)
                    dpg.add_button(label="Cancelar", tag="cancel_center_calibration", enabled=False,
                                   callback=lambda: self.end_center_calibration("Medição cancelada."))
                dpg.add_text("A medição usa a referência I2C e altera somente o formulário. "
                             "Aplicar e Salvar na placa continuam explícitos.", tag="center_calibration_status",
                             wrap=1050)
            with dpg.collapsing_header(label="Ganhos e limites do LQR", default_open=False):
                dpg.add_text("Zero da haste = vertical superior. Estado: ângulo da haste, velocidade "
                             "da haste e velocidade da roda relativa à haste. u = −Kx, em N·m.", wrap=1050)
                for name in LQR_SETTINGS:
                    self.build_setting(name)

    def start_lqr_calibration(self):
        if (not self.connected or self.active_settings is None or self.request_action is not None
                or self.calibration is not None or self.center_capture_start_us is not None
                or self.lqr_calibrating or self.motor_powered
                or self.control_status is None or self.control_status.calibrating
                or self.motor_drive_diagnostic is None
                or time.monotonic() - self.last_motor_drive_s > 1):
            dpg.set_value("lqr_calibration_status", "Conecte a placa, pare o motor e aguarde o diagnóstico.")
            return False
        if self.active_settings.torque_constant_unm_a <= 0 or self.active_settings.motor_resistance_mohm <= 0:
            dpg.set_value("lqr_calibration_status", "Identifique Kt e resistência na aba Motor antes de iniciar.")
            return False
        try:
            if self.read_settings_form() != self.active_settings:
                raise ValueError("Aplique ou recarregue os campos editados antes de iniciar a calibração")
        except ValueError as error:
            dpg.set_value("lqr_calibration_status", str(error))
            return False
        try:
            self.commands.put_nowait(START_LQR_CALIBRATION)
        except Full:
            dpg.set_value("lqr_calibration_status", "Aguarde o comando pendente antes de iniciar.")
            return False
        self.lqr_calibrating = True
        self.lock_lqr_calibration_form(True)
        dpg.set_value("lqr_calibration_result", "")
        dpg.set_value("lqr_calibration_status", "Preparando a calibração automática...")
        self.configure_settings_buttons()
        return True

    def lock_lqr_calibration_form(self, locked):
        for name in SETTING_LABELS:
            dpg.configure_item(f"setting_{name}", enabled=not locked)
        dpg.configure_item("mode", enabled=not locked)

    def cancel_lqr_calibration(self):
        if not self.lqr_calibrating:
            return False
        try:
            self.commands.get_nowait()
        except Empty:
            pass
        self.commands.put_nowait(CANCEL_LQR_CALIBRATION)
        dpg.set_value("lqr_calibration_status", "Parada solicitada; aguardando a placa.")
        return True

    def start_center_calibration(self):
        if (not self.connected or self.active_settings is None or self.latest is None
                or self.motor_drive_diagnostic is None or self.motor_powered
                or self.control_status is None or self.control_status.calibrating
                or self.request_action is not None or self.calibration is not None
                or self.lqr_calibrating
                or time.monotonic() - self.last_received_s > 1
                or time.monotonic() - self.last_motor_drive_s > 1):
            dpg.set_value("center_calibration_status", "Aguarde leituras recentes com o motor desarmado.")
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
        if self.center_capture_start_us is None or self.active_settings is None:
            return
        points = [sample for sample in self.history if sample.time_us >= self.center_capture_start_us]
        try:
            if (not self.connected or time.monotonic() - self.last_received_s > 1
                    or time.monotonic() - self.last_motor_drive_s > 1 or self.motor_powered):
                raise ValueError("Aguarde leituras recentes com o motor desarmado; repita a medição")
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
            return
        dpg.set_value("setting_pendulum_zero_mdeg", result["pendulum_zero_mdeg"] / 1000)
        self.end_center_calibration(
            f"Curso medido: {result['stroke_mdeg'] / 1000:.3f}° · "
            f"zero no formulário: {result['pendulum_zero_mdeg'] / 1000:.3f}°. "
            "Revise e use Aplicar alterações; Salvar na placa grava na NVS.")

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
            dpg.set_value("command_status", "Resultados copiados. Revise e aplique; nada foi salvo na placa.")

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
                      "Medido e ainda não aplicado: " + " · ".join(pending) + ". Use Aplicar ou Salvar."
                      if pending else "Os valores medidos já estão nos ajustes aplicados.")

    def build_diagnostics_tab(self):
        with dpg.child_window(border=False, width=-1, height=-1):
            dpg.add_text("ESP32: aguardando motivo do reset e margens de memória.", tag="system_diagnostic", wrap=1050)
            dpg.add_separator()
            dpg.add_text("Saúde dos sensores")
            dpg.add_text("Motor: aguardando diagnóstico da placa.", tag="motor_diagnostic", wrap=1050)
            dpg.add_text("Haste: aguardando diagnóstico da placa.", tag="pendulum_diagnostic", wrap=1050)
            dpg.add_separator()
            dpg.add_text("Aquisição e conexão")
            dpg.add_text("Aguardando leituras...", tag="sample_status", wrap=1050)
            dpg.add_separator()
            dpg.add_text(f"Registro CSV: {self.args.csv or 'desativado'}", tag="csv_status", wrap=1050)

    def place_toolbar(self, viewport_width):
        # A barra de gravação fica à direita; as larguras só existem após a renderização.
        toolbar_width = dpg.get_item_rect_size("board_toolbar")[0]
        status_width = dpg.get_item_rect_size("top_status")[0]
        if toolbar_width > 0:
            spacer = max(0, viewport_width - 32 - status_width - toolbar_width)
            if dpg.get_item_configuration("toolbar_spacer")["width"] != spacer:
                dpg.configure_item("toolbar_spacer", width=spacer)
        return (toolbar_width, status_width)

    def resize_layout(self):
        viewport_width, viewport_height = dpg.get_viewport_client_width(), dpg.get_viewport_client_height()
        size = (viewport_width, viewport_height, dpg.get_value("plot_options"))
        measured = self.place_toolbar(viewport_width)
        if size + measured == self.layout_size:
            return
        self.layout_size = size + measured
        width = max(350, size[0] - 48)
        for tag in (
            "connection_status",
            "settings_status",
            "monitor_notice",
            "save_hint",
            "calibration_hint",
            "filter_hint",
            "filter_validation",
            "supply_hint",
            "system_diagnostic",
            "motor_diagnostic",
            "pendulum_diagnostic",
            "sample_status",
            "csv_status",
        ):
            dpg.configure_item(tag, wrap=width)
        dpg.configure_item("command_status", wrap=max(250, viewport_width - 200))
        motor_width = max(300, viewport_width - 400)
        for tag in ("current_sense", "inductance", "motor_driver_diagnostic", "motor_drive_diagnostic",
                    "motor_test_hint", "motor_test_status", "motion_status", "motion_available_torque",
                    "motor_parameters_hint", "motion_input_hint"):
            dpg.configure_item(tag, wrap=motor_width)
        for name in ("motor", "pendulum"):
            dpg.configure_item(f"{name}_calibration_status", wrap=max(300, width // 2))
        # Reserva espaço para as leituras ADC/I2C e os controles acima dos gráficos.
        controls_height = 425 if size[2] else 375
        plot_height = max(160, (size[1] - controls_height) // 2)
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
            warning = magnet_warning(getattr(sample, f"{name}_i2c_magnet_status")) if sample else ""
            if valid and sample.read_mode == "I2C" and warning:
                state = f"Leitura com aviso · {warning.lower()}"
                color = (245, 180, 105)
            dpg.set_value(f"{name}_reading", reading)
            dpg.set_value(f"{name}_state", state)
            dpg.configure_item(f"{name}_state", color=color)
            i2c_valid = sample is not None and getattr(sample, f"{name}_i2c_valid")
            if i2c_valid:
                i2c_state = f"I2C: {getattr(sample, f'{name}_i2c_angle_rad'):.3f} rad"
                if warning:
                    i2c_state += f" · aviso: {warning.lower()}"
            elif sample is None or getattr(sample, f"{name}_i2c_time_us") == 0:
                i2c_state = "I2C: aguardando leitura"
            else:
                i2c_state = f"I2C: indisponível (erro 0x{getattr(sample, f'{name}_i2c_error'):x})"
            dpg.set_value(f"{name}_i2c_state", i2c_state)
            i2c_color = (245, 180, 105) if warning and i2c_valid else (100, 220, 135) if i2c_valid else (170, 180, 195)
            dpg.configure_item(f"{name}_i2c_state", color=i2c_color)

    def change_follow(self, sender=None, app_data=None):
        if not dpg.get_value("follow"):
            for name in ("pendulum", "motor"):
                dpg.set_axis_limits_auto(f"{name}_x")
        self.dirty = True

    def manual_view(self, sender=None, app_data=None):
        hovered = [name for name in ("pendulum", "motor") if dpg.is_item_hovered(f"{name}_plot")]
        if hovered:
            for name in hovered:
                dpg.set_value(f"{name}_auto_y", False)
            dpg.set_value("follow", False)
            self.change_follow()

    def toggle_pause(self):
        self.paused = not self.paused
        dpg.configure_item("pause", label="Retomar gráfico" if self.paused else "Pausar gráfico")
        message = "Gráfico pausado; recepção e CSV continuam." if self.paused else "Gráfico retomado."
        dpg.set_value("monitor_notice", message)
        self.dirty = True

    def toggle_curve(self, sender, app_data, curve_tag):
        dpg.configure_item(curve_tag, show=app_data)
        self.dirty = True

    def change_window(self):
        dpg.set_value("follow", True)
        self.dirty = True

    def reset_view(self):
        dpg.set_value("follow", True)
        dpg.set_value("y_min", -0.15)
        dpg.set_value("y_max", math.tau + 0.15)
        self.apply_y_range()
        dpg.set_value("motor_auto_y", True)
        self.dirty = True

    def change_y_scale(self):
        self.dirty = True

    def apply_y_range(self):
        lower, upper = dpg.get_value("y_min"), dpg.get_value("y_max")
        if not math.isfinite(lower) or not math.isfinite(upper) or lower >= upper:
            dpg.set_value("command_status", "Escala inválida: mínimo e máximo devem ser finitos e mínimo < máximo.")
            return
        for name in ("pendulum", "motor"):
            dpg.set_value(f"{name}_auto_y", False)
            dpg.set_axis_limits(f"{name}_y", lower, upper)
            # Libera os limites para a interação do mouse após aplicar a escala.
            self.axes_to_release[f"{name}_y"] = 2
        self.dirty = True

    def zoom(self, sender, app_data, factor):
        dpg.set_value("follow", False)
        for name in ("pendulum", "motor"):
            dpg.set_value(f"{name}_auto_y", False)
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

    def start_calibration(self, sender, app_data, name):
        try:
            if (not self.connected or self.active_settings is None or self.request_action is not None
                    or self.calibration is not None or self.lqr_calibrating):
                raise ValueError("Aguarde a conexão e a confirmação dos ajustes")
            if self.active_settings.read_mode != "ANALOG" or not self.active_settings.telemetry_enabled:
                raise ValueError("Ative a leitura analógica e o envio de telemetria antes de calibrar")
            if self.read_settings_form() != self.active_settings:
                raise ValueError("Aplique os campos editados antes de calibrar")
        except ValueError as error:
            dpg.set_value(f"{name}_calibration_status", str(error))
            return
        self.calibration = EncoderCalibration(name, self.active_settings)
        self.calibration_stage = "collect"
        self.calibration_deadline_s = time.monotonic() + 90
        dpg.set_value(f"{name}_calibration_status", "Coletando. Gire o encoder devagar.")
        self.configure_settings_buttons()

    def start_center_adc_calibration(self, sender=None, app_data=None):
        if self.calibration is not None:
            return
        if self.motor_powered:
            dpg.set_value("pendulum_calibration_status", "Desarme o motor antes de refinar a curva ADC.")
            return
        self.start_calibration(sender, app_data, "pendulum")
        if self.calibration is not None:
            self.calibration = EncoderCalibration("pendulum", self.active_settings, near_center=True)
            dpg.set_value("pendulum_calibration_status", "Coletando perto do centro. Percorra lentamente −16° a +16°.")

    def start_motor_spin_calibration(self, sender=None, app_data=None, user_data=None):
        """Calibra o encoder do motor girando-o pelo próprio acionamento."""
        name = "motor"
        try:
            if (not self.connected or self.active_settings is None or self.request_action is not None
                    or self.calibration is not None or self.lqr_calibrating):
                raise ValueError("Aguarde a conexão e a confirmação dos ajustes")
            if self.motor_powered:
                raise ValueError("Desarme o motor antes de girar para calibrar")
            if self.control_status is not None and self.control_status.calibrating:
                raise ValueError("Aguarde o ensaio em andamento terminar ou use Parar motor")
            settings = self.read_settings_form()
            if settings.read_mode != "ANALOG" or not settings.telemetry_enabled:
                raise ValueError("Ative a leitura analógica e o envio de telemetria antes de calibrar")
            if settings != self.active_settings:
                raise ValueError("Aplique os campos editados antes de calibrar")
        except ValueError as error:
            dpg.set_value(f"{name}_calibration_status", str(error))
            return
        self.calibration = EncoderCalibration(name, settings)
        self.calibration_deadline_s = time.monotonic() + 45
        self.spin_calibration = True
        self.spin_finished = False
        if not self.send_request("SPIN"):
            self.calibration = None
            self.spin_calibration = False
            dpg.set_value(f"{name}_calibration_status", "Não foi possível iniciar o giro do motor.")
            return
        self.calibration_stage = "collect"
        dpg.set_value(f"{name}_calibration_status",
                      "Girando com o motor. Mantenha a haste presa e a roda livre.")
        self.configure_settings_buttons()

    def end_calibration(self, message):
        if self.calibration is None:
            return
        dpg.set_value(f"{self.calibration.name}_calibration_status", message)
        self.calibration = None
        self.calibration_stage = None
        self.spin_calibration = False
        self.spin_finished = False
        self.configure_settings_buttons()

    def cancel_calibration(self, sender=None, app_data=None):
        if self.calibration_stage != "collect":
            return
        if self.spin_calibration:
            self.send_request("DISABLE")
            self.end_calibration("Giro cancelado; nenhum ajuste enviado à placa.")
            return
        self.end_calibration("Coleta cancelada; nenhum ajuste enviado à placa.")

    def update_calibration(self, now_s):
        if self.calibration is None or self.calibration_stage != "collect":
            return
        if now_s >= self.calibration_deadline_s:
            if self.spin_calibration:
                self.send_request("DISABLE")
            self.end_calibration("Tempo esgotado. Confira ADC/I2C e o giro do motor.")
            return
        name = self.calibration.name
        positions, coverage_deg, ready = self.calibration.progress()
        guide = ("Percorra −16° a +16°." if self.calibration.near_center else
                 "Gire devagar." if not self.spin_calibration else "Giro com o motor.")
        message = (f"Coletando: {positions} posições · {coverage_deg:.0f}° · "
                   f"{self.calibration.samples} amostras. {guide}")
        if self.calibration.warning:
            message += " I2C com aviso de campo magnético."
        dpg.set_value(f"{name}_calibration_status", message)
        if self.spin_calibration and not self.spin_finished:
            # A volta só termina na etapa 16; calcular antes usaria meia volta.
            return
        if not ready:
            if self.spin_calibration:
                self.end_calibration("Giro concluído sem cobertura suficiente; confira o encoder do motor.")
            return
        try:
            minimum_mv, maximum_mv, _ = self.calibration.calculate()
            proposed = replace(self.active_settings, **{
                f"{name}_min_mv": minimum_mv, f"{name}_max_mv": maximum_mv,
                f"{name}_adc_correction_mv": self.calibration.correction_mv})
            validate_settings(proposed)
        except ValueError as error:
            self.end_calibration(f"Calibração não aplicada: {error}")
            return
        self.calibration_stage = "SET"
        self.write_settings_form(proposed)
        dpg.set_value(f"{name}_calibration_status", "Aplicando calibração na placa...")
        if not self.send_request("SET", proposed):
            self.end_calibration("Não foi possível enviar a calibração à placa.")

    def write_settings_form(self, settings):
        self.form_settings = settings
        for name in ("motor", "pendulum"):
            nonlinear = any(getattr(settings, f"{name}_adc_correction_mv"))
            dpg.set_value(f"{name}_adc_correction_status",
                          "ADC: correção por 32 faixas." if nonlinear else "ADC: conversão linear.")
        label = next(label for label, mode in MODE_LABELS.items() if mode == settings.read_mode)
        dpg.set_value("mode", label)
        for name in SETTING_LABELS:
            value = getattr(settings, name)
            if name == "filter_type":
                value = next(label for label, kind in FILTER_LABELS.items() if kind == value)
            elif name.endswith("_reverse") or name in ("telemetry_enabled", "balance_adaptation_enabled"):
                value = bool(value)
            elif name in SETTING_SCALES:
                value /= SETTING_SCALES[name]
            dpg.set_value(f"setting_{name}", value)
        fir = settings.filter_type == 1
        dpg.configure_item("setting_filter_order", min_value=2 if fir else 1, max_value=64 if fir else 3)
        self.update_filter_hint()

    def read_settings_form(self):
        values = {}
        for name in SETTING_LABELS:
            value = dpg.get_value(f"setting_{name}")
            if name == "filter_type":
                values[name] = FILTER_LABELS[value]
                continue
            if not math.isfinite(value):
                raise ValueError(f"{SETTING_LABELS[name]}: informe um valor finito")
            values[name] = int(round(value * SETTING_SCALES.get(name, 1)))
        settings = replace(self.form_settings,
                           read_mode=MODE_LABELS[dpg.get_value("mode")], **values)
        validate_settings(settings)
        return settings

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
            return "LQR habilitado"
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
        if self.balance_status is not None and self.balance_status.save_state == 3:
            return "Aguarde a gravação da referência de equilíbrio na NVS."
        if self.control_status is None:
            return "Aguarde a placa informar o estado do alinhamento."
        if self.control_status.calibrating:
            return "Aguarde o ensaio em andamento terminar ou use Parar motor."
        if (self.control_status.driver_error
                or (self.motor_diagnostic is not None and self.motor_diagnostic.fault)):
            return "Use Parar motor para limpar a falha antes de armar."
        if not self.control_status.calibrated:
            return ("Para armar, clique em 1. Identificar polos e alinhar com a roda livre. "
                    "Sem o zero elétrico a placa não energiza a ponte.")
        return None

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
                    "Salvar na placa conserva o alinhamento compatível após reiniciar. "
                    "Sem zero elétrico nos parâmetros salvos, essa etapa ainda é necessária. "
                    "Alterar a referência do encoder ou testar sem encoder exige novo alinhamento.")
        resistance = self.motor_result.resistance_mohm if self.motor_result is not None else 0
        if self.active_settings is not None:
            resistance = max(resistance, self.active_settings.motor_resistance_mohm)
        if action == "MEASURE_KV" and resistance <= 0:
            return "Para medir KV, meça R/L ou aplique uma resistência de fase conhecida."
        return None

    def lqr_block_reason(self):
        reason = self.arm_block_reason()
        if reason is not None:
            return reason
        if self.active_settings is None or not self.control_status.state_ready:
            return "Aguardando leituras válidas dos dois encoders para habilitar o LQR."
        limit_deg = self.active_settings.pendulum_limit_mdeg / 1000
        angle_deg = math.degrees(self.control_status.pendulum_angle_urad / 1e6)
        if abs(angle_deg) > limit_deg:
            return (f"Leve a haste perto da vertical para habilitar o LQR. "
                    f"Ângulo atual {angle_deg:.1f}°; limite ±{limit_deg:g}°. "
                    "O motor pode ser armado com a haste no batente.")
        return None

    def configure_settings_buttons(self):
        center_collecting = self.center_capture_start_us is not None
        idle = (self.connected and self.request_action is None and self.calibration is None
                and not center_collecting and not self.lqr_calibrating)
        dpg.configure_item("get_settings", enabled=idle)
        dpg.configure_item("stop_motor", enabled=self.connected)
        active_test = self.control_status is not None and self.control_status.calibrating
        dpg.configure_item("start_lqr_calibration", enabled=idle and not self.motor_powered
                           and not active_test and self.active_settings is not None)
        dpg.configure_item("cancel_lqr_calibration", enabled=self.connected and self.lqr_calibrating)
        dpg.configure_item("start_center_calibration", enabled=idle and not self.motor_powered
                           and not active_test and self.active_settings is not None)
        for tag in ("finish_center_calibration", "cancel_center_calibration"):
            dpg.configure_item(tag, enabled=self.connected and center_collecting)
        driver_fault = ((self.control_status is not None and self.control_status.driver_error != 0)
                        or (self.motor_diagnostic is not None and self.motor_diagnostic.fault != 0))
        available = (idle and self.active_settings is not None and not active_test and not driver_fault
                     and (self.balance_status is None or self.balance_status.save_state != 3))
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
        if not hint and command is not None:
            if command.mode == 2 and command.speed_mrad_s == 0:
                hint = "Velocidade zero mantém o motor parado. Informe um valor maior que zero para girar."
            elif command.mode == 1 and command.torque_unm == 0:
                hint = "Torque zero não acelera o motor."
            elif command.mode == 3 and command.position_mrad == 0 and not self.motor_powered:
                hint = "Posição zero mantém o ponto inicial. Arraste o dial ou informe um deslocamento para mover."
        dpg.set_value("motion_input_hint", hint)
        dpg.configure_item("motion_input_hint", show=bool(hint),
                           color=(245, 140, 120) if reason else (235, 190, 100))
        label = ("Manter velocidade zero" if command is not None and command.mode == 2
                 and command.speed_mrad_s == 0 else "Aplicar comando")
        dpg.configure_item("motion_start", enabled=available and reason is None, label=label)
        powered = self.motor_powered
        dpg.configure_item("test_drive",
                           enabled=available and not powered and self.motor_drive_diagnostic is not None)
        calibrated = self.control_status is not None and bool(self.control_status.calibrated)
        # Armar só depende do alinhamento; o LQR tem o próprio botão e exige Kt e ganhos.
        dpg.configure_item("arm_control", enabled=available and not powered and self.arm_block_reason() is None)
        lqr_reason = self.lqr_block_reason()
        dpg.configure_item("enable_control", enabled=available and calibrated and lqr_reason is None)
        dpg.set_value("lqr_ready_hint", lqr_reason or "Pronto para habilitar o LQR perto do centro.")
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
            hint = self.motor_test_block_reason("MEASURE_KV") or "Pronto para KV: mantenha a haste presa e a roda livre."
        dpg.set_value("motor_test_hint", hint)
        dpg.configure_item("adopt_motor_result", enabled=available and self.motor_result is not None and self.motor_result.stage in (5, 10))
        for tag in ("apply_settings", "save_settings"):
            dpg.configure_item(tag, enabled=idle and self.active_settings is not None and not powered)
        dpg.configure_item("motor_calibrate", enabled=available and not powered)
        dpg.configure_item("pendulum_calibrate", enabled=idle and self.active_settings is not None)
        dpg.configure_item("pendulum_calibrate_center", enabled=available and not powered)
        for name in ("motor", "pendulum"):
            collecting = (self.calibration is not None and self.calibration.name == name
                          and self.calibration_stage == "collect")
            dpg.configure_item(f"{name}_cancel_calibration", enabled=collecting)

    def configure_motion_fields(self):
        mode = MOTOR_MODE_LABELS[dpg.get_value("motion_mode")]
        for index, tag in enumerate(("motion_torque", "motion_speed", "motion_position"), 1):
            dpg.configure_item(tag, show=index == mode)
        dpg.configure_item("motion_direction", show=mode == 2)
        dpg.configure_item("motor_dial_target_legend", show=mode == 3)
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
            if mode == 3 and self.dial_target_angle_rad is not None:
                if not self.set_dial_target(self.dial_target_angle_rad):
                    raise ValueError("Aguarde uma leitura válida do motor para aplicar a posição do dial")
            return self.send_request("MOTOR", motor=self.read_motion_command())
        except (ValueError, KeyError) as error:
            dpg.set_value("command_status", str(error))
            return False

    def send_request(self, action, settings=None, motor=None):
        if self.lqr_calibrating:
            return self.cancel_lqr_calibration() if action == "DISABLE" else False
        if self.center_capture_start_us is not None:
            if action != "DISABLE":
                return False
            self.end_center_calibration("Medição dos batentes interrompida por Parar motor.")
        if not self.connected or (action != "DISABLE" and (self.request_action is not None or self.calibration_stage == "collect")):
            return False
        if action in ("MEASURE_RL", "MEASURE_KV"):
            reason = self.motor_test_block_reason(action)
            if reason is not None:
                dpg.set_value("command_status", reason)
                return False
        if action in ("ARM", "ENABLE"):
            reason = self.arm_block_reason() if action == "ARM" else self.lqr_block_reason()
            if reason is not None:
                dpg.set_value("command_status", reason)
                return False
        # O bit alto pertence aos comandos internos da calibração automática.
        request_id = (self.request_id + 1) & 0x7FFFFFFF
        try:
            if action == "DISABLE":
                # A fila tem um item: a parada substitui um pedido ainda não transmitido.
                try:
                    self.commands.get_nowait()
                except Empty:
                    pass
            packet = (motor_command(request_id, motor, self.active_settings) if action == "MOTOR"
                      else settings_command(request_id, action, settings))
            self.commands.put_nowait(packet)
        except (Full, ValueError) as error:
            dpg.set_value("command_status", f"Pedido não enviado: {error}")
            return False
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
        return True

    def get_settings(self):
        try:
            self.discarded_changes = (self.active_settings is not None
                                      and self.read_settings_form() != self.active_settings)
        except ValueError:
            self.discarded_changes = True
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
        if self.send_request("SET", settings):
            self.pending_save = True

    def finish_request(self, message):
        self.request_action = None
        self.pending_save = False
        self.discarded_changes = False
        dpg.set_value("command_status", message)
        self.configure_settings_buttons()

    def receive_settings(self, settings, show_form):
        if self.active_settings is not None and settings != self.active_settings:
            if self.center_capture_start_us is not None:
                self.end_center_calibration("Ajustes mudaram; repita a medição dos batentes.")
            self.clear_diagnostics()
            if self.calibration_stage == "collect":
                self.end_calibration("Ajustes da placa mudaram; inicie uma nova calibração.")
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
        torque_nm = available_torque_unm(settings) / 1e6
        dpg.configure_item("motion_torque_limit", max_value=torque_nm,
                           min_value=min(0.000001, torque_nm), enabled=torque_nm > 0)
        current_torque = dpg.get_value("motion_torque_limit")
        if not self.motion_torque_initialized and torque_nm > 0:
            dpg.set_value("motion_torque_limit", torque_nm)
            self.motion_torque_initialized = True
        elif math.isfinite(current_torque):
            if current_torque > torque_nm:
                dpg.set_value("motion_torque_limit", torque_nm)
            elif current_torque <= 0 and torque_nm > 0:
                dpg.set_value("motion_torque_limit", torque_nm)
        dpg.configure_item("motion_speed_limit", max_value=(settings.wheel_limit_mrad_s - 1) / 1000,
                           max_clamped=True)
        dpg.set_value("motion_available_torque", f"Torque disponível pelos ajustes: até {torque_nm:.5f} N·m")
        if show_form:
            self.write_settings_form(settings)
        self.update_motor_parameters_hint()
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
                self.balance_status = None
                self.lqr_enable_confirmed = False
                self.lqr_calibrating = False
                self.motion_status = None
                self.control_status = None
                self.motor_result = None
                self.motor_diagnostic = None
                self.motor_drive_diagnostic = None
                dpg.set_value("current_sense", "Aguardando ADC e offsets de corrente.")
                dpg.set_value("inductance", "Aguardando pulsos do ensaio de indutância.")
                dpg.set_value("motor_drive_diagnostic", "Aguardando EN, PWM e ângulos do acionamento.")
                dpg.set_value("motor_driver_diagnostic", "Aguardando diagnóstico do driver.")
                self.clear_diagnostics()
                self.last_received_s = now_s
                dpg.delete_item("ports", children_only=True)
                dpg.set_value("connection_status", f"Conectado: {value}")
                self.get_settings()
            elif kind == "lqr_calibration":
                self.lqr_calibrating = value["active"]
                dpg.set_value("lqr_calibration_progress", value["progress"])
                dpg.set_value("lqr_calibration_status", value["message"])
                if not value["active"]:
                    self.lock_lqr_calibration_form(False)
                    model = value.get("model")
                    if model is not None:
                        validation = model["validation"]
                        gains = value["settings"]
                        dpg.set_value("lqr_calibration_result",
                                      f"Zero: {gains.pendulum_zero_mdeg / 1000:.3f}° · "
                                      f"K: {gains.lqr_angle_gain_micro / 1e6:.6f}, "
                                      f"{gains.lqr_pendulum_rate_gain_micro / 1e6:.6f}, "
                                      f"{gains.lqr_wheel_rate_gain_micro / 1e6:.6f}\n"
                                      f"Validação: {validation['duration_s']:.1f} s · "
                                      f"ângulo médio {validation['mean_angle_deg']:.3f}° · "
                                      f"desvio {validation['standard_deviation_deg']:.3f}°\n"
                                      f"Pico de corrente: {validation['current_peak_a']:.3f} A · "
                                      f"tensão saturada em "
                                      f"{100 * validation['voltage_saturated_samples'] / max(1, validation['voltage_samples']):.1f}% "
                                      "das leituras de validação")
                self.configure_settings_buttons()
            elif kind == "diagnostic":
                if self.active_settings is None or value.read_mode == self.active_settings.read_mode:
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
                phases = ("desligado", "medindo rotação inicial", "ajustando", "validado", "limite do ajuste", "pausado")
                saves = ("sem referência validada", "salvo na NVS", "salvará ao parar", "gravando na NVS", "falha ao salvar")
                text = (f"Referência {math.degrees(value.reference_urad / 1e6):+.3f}° · {phases[value.phase]}\n"
                        f"Melhor referência confirmada: {math.degrees(value.validated_reference_urad / 1e6):+.3f}°\n"
                        f"Roda: média {value.wheel_mean_urad_s / 1e6:+.2f} rad/s · "
                        f"RMS {value.wheel_rms_urad_s / 1e6:.2f} rad/s · {saves[value.save_state]}")
                if value.save_state == 4:
                    text += f" (erro 0x{value.save_error:x}); use Salvar na placa com o motor parado."
                dpg.set_value("balance_status", text)
                self.configure_settings_buttons()
            elif kind == "control":
                was_enabled = self.control_status is not None and self.control_status.enabled
                self.control_status = value
                if ((was_enabled or self.lqr_enable_confirmed) and not value.enabled
                        and not self.lqr_calibrating):
                    message = ("LQR interrompido: " + FAULT_LABELS[value.fault] + "."
                               if value.fault else "LQR desabilitado pela placa.")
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
                previous_motor_result = self.motor_result
                self.motor_result = value
                self.update_motor_parameters_hint()
                if self.calibration_stage == "collect" and self.spin_calibration:
                    if value.stage == 16:
                        self.spin_finished = True
                    elif value.stage in (11, 12):
                        self.end_calibration("Giro de calibração interrompido; confira o diagnóstico do driver.")
                if (value.stage == 11
                        and (previous_motor_result is None or previous_motor_result.stage != 11)
                        and self.request_action is None):
                    dpg.set_value("command_status", "Ensaio interrompido pela placa. Confira o diagnóstico do driver.")
                if (value.stage in (5, 10, 14)
                        and (previous_motor_result is None or previous_motor_result.stage != value.stage)
                        and self.request_action is None and not self.lqr_calibrating):
                    # Ao concluir, os valores medidos seguem para o formulário. Aplicar continua explícito.
                    copied = previous_motor_result is not None and self.copy_identified_values()
                    if value.stage == 14:
                        message = "Teste sem encoder concluído. Refaça o alinhamento antes de medir R/L ou KV."
                    elif value.stage == 5:
                        message = ("Alinhamento concluído. Polos copiados para o formulário; revise, "
                                   "use Aplicar alterações e depois Salvar na placa." if copied else
                                   "Alinhamento concluído. Os próximos ensaios exigem as condições indicadas abaixo.")
                    elif copied:
                        message = ("Ensaio concluído. Valores medidos copiados para o formulário; revise, "
                                   "use Aplicar alterações e depois Salvar na placa.")
                    else:
                        message = "Ensaio concluído. Confira os resultados antes de aplicar ou salvar."
                    dpg.set_value("command_status", message)
                dpg.set_value("motor_test_status", (
                    f"{STAGE_LABELS[value.stage]} · {value.progress}% · erro 0x{value.error:x}\n"
                    f"pares de polos {value.pole_pairs} · R {value.resistance_mohm / 1000:.3f} Ω · "
                    f"Ld/Lq {value.inductance_d_uh / 1000:.3f} / {value.inductance_q_uh / 1000:.3f} mH\n"
                    f"KV {value.kv_milli / 1000:.2f} rpm/Vq · "
                    f"Kt estimado {value.torque_constant_unm_a / 1e6:.5f} N·m/A"
                ))
                self.configure_settings_buttons()
            elif kind == "reply":
                if value.action == "STATUS":
                    if self.request_action is None or self.active_settings is None:
                        show_form = self.active_settings is None or value.settings != self.active_settings
                        self.receive_settings(value.settings, show_form)
                elif value.request_id == self.request_id and value.action == self.request_action:
                    calibration_reply = self.calibration is not None and self.calibration_stage == value.action
                    save_after_apply = value.action == "SET" and self.pending_save
                    discarded_changes = value.action == "GET" and self.discarded_changes
                    if value.status == "OK":
                        if value.action == "ENABLE":
                            self.lqr_enable_confirmed = True
                        if value.action in ("SET", "CALIBRATE", "TEST_DRIVE") and self.control_status is not None:
                            self.control_status = replace(self.control_status, calibrated=0)
                        if value.action == "SET":
                            self.motor_result = None
                        if value.action in ("CALIBRATE", "MEASURE_RL", "MEASURE_KV", "TEST_DRIVE"):
                            self.motor_result = None
                        self.receive_settings(value.settings, True)
                        message = {
                            "GET": "Ajustes lidos da placa.",
                            "SET": "Ajustes confirmados pela placa.",
                            "SAVE": "Ajustes salvos na placa.",
                            "ENABLE": "LQR habilitado pela placa.",
                            "ARM": "Motor armado: ponte ligada com torque zero. O LQR continua desligado.",
                            "DISABLE": "Motor parado.",
                            "CALIBRATE": "Identificação de polos iniciada; acompanhe o progresso.",
                            "MEASURE_RL": "Ensaio de R/L iniciado; acompanhe o progresso.",
                            "MEASURE_KV": "Ensaio de KV iniciado; acompanhe o progresso.",
                            "TEST_DRIVE": "Teste de acionamento iniciado; parada automática em 3 s. Depois, refaça o alinhamento.",
                            "SPIN": "Giro de calibração do encoder iniciado.",
                            "MOTOR": "Comando manual confirmado pela placa; acompanhe posição, velocidade e torque.",
                        }[value.action]
                        if discarded_changes:
                            message = ("Ajustes lidos da placa; as alterações não aplicadas do "
                                       "formulário foram descartadas.")
                        self.finish_request(message)
                        if save_after_apply:
                            if self.send_request("SAVE"):
                                dpg.set_value("command_status", "Ajustes aplicados; gravando na placa...")
                            else:
                                dpg.set_value("command_status", "Ajustes aplicados, mas a gravação não foi "
                                                               "enviada. Use Salvar na placa.")
                        if calibration_reply:
                            if value.action == "SET":
                                self.calibration_stage = "SAVE"
                                dpg.set_value(f"{self.calibration.name}_calibration_status",
                                              "Limites aplicados; aguardando gravação na NVS...")
                                if not self.send_request("SAVE"):
                                    self.end_calibration(
                                        "Limites aplicados; salvamento não enviado. Use Salvar na placa.")
                            elif value.action == "SAVE":
                                minimum_mv, maximum_mv, residual_rad = self.calibration.calculate()
                                result = (f"Salvo na NVS: {minimum_mv / 1000:.3f}–{maximum_mv / 1000:.3f} V · "
                                          f"resíduo do ajuste {residual_rad:.4f} rad.")
                                if self.calibration.validation is not None:
                                    metrics = self.calibration.validation
                                    result += (f" Erro RMS local {metrics['before_rmse_deg']:.3f}° → "
                                               f"{metrics['after_rmse_deg']:.3f}°. Zero conservado.")
                                if self.calibration.warning:
                                    result += " Referência I2C com aviso magnético."
                                self.end_calibration(result)
                    else:
                        message = {
                            "BUSY": "Placa ocupada. Tente novamente.",
                            "INVALID": "A placa rejeitou os ajustes; confira faixas e tensões mínima/máxima.",
                            "ERROR": "A placa rejeitou a operação. Confira o estado do motor, os sensores e os parâmetros.",
                        }
                        self.finish_request(message[value.status])
                        if value.action == "SPIN" and self.spin_calibration:
                            self.end_calibration("Giro não iniciado: " + message[value.status])
                        elif calibration_reply:
                            prefix = ("Limites aplicados; falha ao salvar: "
                                      if value.action == "SAVE" else "Falha ao aplicar: ")
                            self.end_calibration(prefix + message[value.status])
        previous_latest = self.latest
        while True:
            try:
                item = self.pending.get_nowait()
            except Empty:
                break
            if isinstance(item, Exception):
                self.connected = False
                if self.lqr_calibrating:
                    self.lqr_calibrating = False
                    self.lock_lqr_calibration_form(False)
                    dpg.set_value("lqr_calibration_status", "Conexão encerrada; calibração interrompida.")
                if self.center_capture_start_us is not None:
                    self.end_center_calibration("Conexão encerrada; medição dos batentes descartada.")
                self.control_status = None
                self.motor_result = None
                self.latest = None
                self.lqr_enable_confirmed = False
                self.motor_diagnostic = None
                self.motor_drive_diagnostic = None
                dpg.set_value("motor_drive_diagnostic", "Acionamento indisponível: conexão encerrada.")
                dpg.set_value("current_sense", "ADC de corrente indisponível: conexão encerrada.")
                dpg.set_value("inductance", "Indutância indisponível: conexão encerrada.")
                dpg.set_value("motor_driver_diagnostic", "Diagnóstico do driver indisponível: conexão encerrada.")
                self.clear_diagnostics()
                self.end_calibration("Calibração interrompida: conexão encerrada.")
                self.finish_request(f"Falha na bancada: {item}")
                dpg.set_value("connection_status", "Conexão encerrada.")
                dpg.set_value("active_mode", "Leitura: desconectada")
                dpg.set_value("monitor_notice", "Conexão encerrada. Reabra a bancada para conectar novamente.")
                continue
            sample, stats = item
            if self.latest and sample.time_us < self.latest[0].time_us:
                if self.center_capture_start_us is not None:
                    self.end_center_calibration("Placa reiniciada; medição dos batentes descartada.")
                self.history.clear()
                self.clear_diagnostics()
                self.end_calibration("Calibração interrompida: placa reiniciada.")
                self.active_settings = None
                self.control_status = None
                self.lqr_enable_confirmed = False
                self.motor_result = None
                # No boot o firmware mantém EN baixo; não exibir ponte armada antiga.
                self.motor_drive_diagnostic = None
                dpg.set_value("motor_drive_diagnostic", "A placa reiniciou; a ponte volta desligada.")
                self.finish_request("A placa reiniciou. Relendo os ajustes salvos...")
                self.get_settings()
            self.latest = item
            self.history.append(sample)
            if self.calibration_stage == "collect":
                self.calibration.add(sample)
            self.last_received_s = now_s
            self.dirty = True
        if self.latest is not None and self.latest is not previous_latest:
            sample, stats = self.latest
            self.update_sensor_summary(sample)
            dpg.set_value("sample_status", status_text(sample, stats))
        if self.request_action is not None and now_s >= self.request_deadline_s:
            self.finish_request("Sem confirmação da placa. Confira a conexão e a versão do firmware.")
            self.end_calibration(
                "Calibração sem confirmação da placa; confira os ajustes ativos antes de tentar novamente.")
        self.update_motor_dial()
        self.update_calibration(now_s)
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
        if self.dirty and not self.paused and now_s - self.last_plot_s >= 1 / 60:
            following = self.latest is not None and dpg.get_value("follow")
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
                visible = []
                for point in reversed(self.history):
                    if point.time_us / 1e6 < start_s:
                        break
                    if point.time_us / 1e6 <= end_s:
                        visible.append(point)
                visible.reverse()
                curves = []
                for suffix, source in (("curve", "filtered"), ("raw_curve", "raw"), ("i2c_curve", "i2c")):
                    if not dpg.get_value(f"{name}_show_{suffix}"):
                        continue
                    data = curve_data(visible, name, source=source)
                    dpg.set_value(f"{name}_{suffix}", data)
                    curves.append(data)
                if dpg.get_value(f"{name}_auto_y"):
                    angles = [angle for data in curves for angle in data[1] if math.isfinite(angle)]
                    if angles:
                        lower, upper = min(angles), max(angles)
                        margin = max((upper - lower) * 0.1, 0.005)
                        dpg.set_axis_limits(f"{name}_y", lower - margin, upper + margin)
                        self.axes_to_release.pop(f"{name}_y", None)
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
        # Callbacks e histórico usam a mesma thread.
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
            bench.stop.wait(0.001)
    finally:
        bench.stop.set()
        if worker.ident is not None:
            worker.join(timeout=2)
        dpg.destroy_context()


if __name__ == "__main__":
    options = json.loads(sys.argv[1])
    for name in ("csv", "raw_log"):
        if options.get(name):
            options[name] = Path(options[name])
    watch_gui(SimpleNamespace(**options))
