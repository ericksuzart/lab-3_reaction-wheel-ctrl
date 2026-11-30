"""Controles do gêmeo e tarefas offline, sem acesso à conexão serial.

A thread auxiliar carrega arquivos e calcula simulações. Somente a thread da
janela toca em widgets; trocar de modo ou cancelar invalida a entrega pendente.
"""

from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
import json
import math
from pathlib import Path

import dearpygui.dearpygui as dpg

from .model import ActuatorModel, PlantModel
from .recording import load_recording
from .settings import SettingsReply
from .twin import (QUALITY_GAP, QUALITY_RESET, QUALITY_STALE, SOURCE_ESTIMATED,
                    SOURCE_MEASURED, TwinLive, TwinReplay, compare_trajectories,
                    simulate)
from .twin_view import TwinView


MODE_LIVE = "Ao vivo"
MODE_REPLAY = "Reprodução"
MODE_SIMULATION = "Simulação"

# A comparação reaplica o torque gravado em malha aberta sobre a planta
# invertida; o erro cresce de forma exponencial. O horizonte padrão cobre o
# trecho em que a trajetória ainda acompanha o modelo na bancada atual.
DEFAULT_COMPARISON_HORIZON_S = 0.5


def _join_note(*notes):
    """Junta notas sem deixar separador quando a primeira está vazia."""
    return "; ".join(note for note in notes if note)


def _curve_source(measured):
    """Diz se a trajetória comparada é medida (telemetria) ou estimada.

    Registro só com quadros de controle tem uma amostra de ativação medida;
    vale a origem dominante das amostras válidas, não a primeira delas.
    """
    measured_count = sum(frame.sources.angle == SOURCE_MEASURED
                         for frame in measured if frame.valid)
    estimated_count = sum(frame.sources.angle == SOURCE_ESTIMATED
                          for frame in measured if frame.valid)
    return SOURCE_MEASURED if measured_count > estimated_count else SOURCE_ESTIMATED


def _source_text(source):
    return "medido (telemetria)" if source == SOURCE_MEASURED else (
        "estimado (quadros de controle)")


class TwinPanel:
    """Coordena desenho, reprodução e cálculo offline em uma área da bancada."""

    def __init__(self):
        self.view = None
        self.plant = None
        self.model_path = None
        self.recording = None
        self.replay = None
        self.simulation = None
        self.simulation_replay = None
        self.live = TwinLive()
        self.live_frame = None
        self.live_received_s = None
        self.last_draw_s = 0.0
        self.last_update_s = None
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="bench-offline")
        self.future = None
        self.job = None
        self.mode = MODE_LIVE
        self.settings = None
        # Batentes medidos e o zero em que foram medidos. Só valem enquanto esse
        # zero e o sentido continuarem aplicados; sem isso, viram hipótese.
        self.measured_stops = None
        self.measured_stops_key = None

    def build(self):
        # Modo, desenho e status ocupam a faixa de cima; o resumo do modelo fica
        # dentro do cabeçalho recolhível para não disputar altura com a vista.
        with dpg.group(tag="twin_panel"):
            with dpg.group(tag="twin_header", horizontal=True):
                dpg.add_text("Gêmeo digital", tag="twin_title", color=(170, 180, 195))
                dpg.add_radio_button([MODE_LIVE, MODE_REPLAY, MODE_SIMULATION], tag="twin_mode",
                                     default_value=MODE_LIVE, horizontal=True,
                                     callback=self.change_mode)
            # Aviso de estado: a linha é reservada (um espaço) para o texto de
            # erro e de processamento, e não desloca o desenho quando aparece.
            dpg.add_text(" ", tag="twin_notice", wrap=0)
            # O desenho fica sozinho na coluna e o status vai abaixo dele: a
            # coluna fica estreita e os gráficos ganham a largura restante.
            with dpg.group(tag="twin_content"):
                with dpg.group(tag="twin_drawing"):
                    self.view = TwinView(parent="twin_drawing", width=280, height=220, tag="twin_draw")
                    self.view.build()
                with dpg.child_window(tag="twin_status_box", border=False, width=-1, height=220,
                                      no_scrollbar=True, no_scroll_with_mouse=True):
                    pass
            dpg.move_item(self.view.status_tag, parent="twin_status_box")
            dpg.move_item(self.view.warning_tag, parent="twin_status_box")
            with dpg.collapsing_header(label="Modelo e limites da simulação",
                                       tag="twin_model_section", default_open=False):
                dpg.add_text("", tag="twin_model_status", wrap=0)
                dpg.add_input_text(label="Modelo JSON", tag="twin_model_path", width=260,
                                   default_value="docs/measurements/lqr_model_2026-11-03.json")
                dpg.add_button(label="Carregar modelo", tag="twin_load_model", callback=self.load_model)
                dpg.add_text("Atrito viscoso da roda incluído. Atrito do pivô e Coulomb não identificados; "
                             "sem dinâmica L/R. Kt e FEM são aproximações. Contato é parada inelástica.",
                             tag="twin_approximations", wrap=650)
                dpg.add_checkbox(label="Usar batentes assumidos abaixo (não medidos)", tag="twin_use_stops")
                dpg.add_input_float(label="Batente inferior (°)", tag="twin_stop_lower",
                                    default_value=-90, width=100)
                dpg.add_input_float(label="Batente superior (°)", tag="twin_stop_upper",
                                    default_value=90, width=100)
            # Cada faixa cabe na coluna do gêmeo; campos largos ficam sozinhos
            # ou com o botão que os usa.
            with dpg.group(tag="twin_replay_controls", show=False):
                with dpg.group(horizontal=True):
                    dpg.add_input_text(label="Registro CSV / JSON / JSON.GZ",
                                       tag="twin_record_path", width=210)
                with dpg.group(horizontal=True):
                    dpg.add_input_int(label="Trial JSON", tag="twin_trial",
                                      default_value=-1, width=80)
                    dpg.add_button(label="Abrir registro", tag="twin_load_recording",
                                   callback=self.load_recording)
                with dpg.group(horizontal=True):
                    dpg.add_button(label="Reproduzir / pausar", callback=self.toggle_play)
                    dpg.add_button(label="Avançar amostra", callback=self.step)
                with dpg.group(horizontal=True):
                    dpg.add_slider_float(label="Velocidade (×)", tag="twin_speed", default_value=1,
                                         min_value=.1, max_value=4, width=100,
                                         callback=self.change_speed)
                    dpg.add_slider_float(label="Posição (s)", tag="twin_seek", default_value=0,
                                         min_value=0, max_value=1, width=100, callback=self.seek)
                with dpg.group(horizontal=True):
                    dpg.add_input_float(label="Horizonte da comparação (s)",
                                        tag="twin_comparison_horizon",
                                        default_value=DEFAULT_COMPARISON_HORIZON_S,
                                        width=110, format="%.2f")
                    dpg.add_button(label="Comparar com modelo", tag="twin_compare",
                                   callback=self.compare)
            with dpg.group(tag="twin_simulation_controls", show=False):
                dpg.add_text("Cálculo offline. Usa limites confirmados da sessão "
                             "ou do registro aberto.", tag="twin_simulation_notice", wrap=0)
                with dpg.group(horizontal=True):
                    dpg.add_input_float(label="Desvio inicial (°)", tag="twin_initial_angle",
                                        default_value=3, width=90)
                    dpg.add_input_float(label="Torque (N·m)", tag="twin_torque",
                                        default_value=0, width=130, format="%.5f")
                with dpg.group(horizontal=True):
                    dpg.add_input_float(label="Duração (s)", tag="twin_duration",
                                        default_value=2, width=90)
                    dpg.add_button(label="Calcular simulação", tag="twin_simulate",
                                   callback=self.run_simulation)
                with dpg.group(horizontal=True):
                    dpg.add_button(label="Reproduzir / pausar", callback=self.toggle_play)
                    dpg.add_button(label="Avançar amostra", callback=self.step)
            dpg.add_button(label="Cancelar cálculo / abertura", tag="twin_cancel",
                           callback=self.cancel, enabled=False, show=False)
            with dpg.child_window(tag="twin_comparison_box", border=False, width=-1,
                                  height=136, no_scrollbar=True,
                                  no_scroll_with_mouse=True, show=False):
                dpg.add_text("", tag="twin_comparison_status", wrap=0)
            with dpg.collapsing_header(label="Trajetórias e erro angular",
                                       tag="twin_trajectory_section", show=False):
                with dpg.plot(label="Medição × simulação", height=160, width=-1):
                    dpg.add_plot_legend()
                    dpg.add_plot_axis(dpg.mvXAxis, label="Tempo do registro (s)")
                    y = dpg.add_plot_axis(dpg.mvYAxis, label="Ângulo (rad)", tag="twin_trajectory_y")
                    dpg.add_line_series([], [], label="Medido / estimado no registro",
                                        tag="twin_measured_curve", parent=y)
                    dpg.add_line_series([], [], label="Simulado", tag="twin_simulated_curve", parent=y)
                with dpg.plot(label="Erro: medição − simulação", height=130, width=-1):
                    dpg.add_plot_axis(dpg.mvXAxis, label="Tempo do registro (s)")
                    y = dpg.add_plot_axis(dpg.mvYAxis, label="Erro (rad)", tag="twin_error_y")
                    dpg.add_line_series([], [], tag="twin_error_curve", parent=y)
            # O conteúdo dos toggles acompanha o nível da tag, como na aba 2.
            for header in ("twin_model_section", "twin_trajectory_section"):
                for child in dpg.get_item_children(header, 1) or ():
                    if "indent" in dpg.get_item_configuration(child):
                        dpg.configure_item(child, indent=18)

    def resize(self, width, height):
        """Ajusta desenho, status e quebras de texto à coluna disponível."""
        dpg.configure_item("twin_content", horizontal=False)
        # Em coluna estreita o título some para os três modos caberem; o painel
        # continua identificado pela aba.
        dpg.configure_item("twin_title", show=width >= 420)
        drawing_width = 280 if width >= 300 else 240
        # Cabeçalho do modo, aviso, status (7 linhas) e cabeçalho do modelo
        # ocupam ~196 px. O aviso, quando aparece, pode quebrar em duas linhas:
        # a altura medida dele sai do desenho em vez de criar rolagem.
        notice_height = dpg.get_item_rect_size("twin_notice")[1]
        drawing_height = max(180, min(440, height - 196 - notice_height))
        self.view.width = drawing_width
        self.view.height = drawing_height
        dpg.configure_item(self.view.drawlist, width=drawing_width, height=drawing_height)
        # O status tem 5 grandezas + o aviso e ocupa a largura da coluna.
        # Antes do primeiro quadro a fonte ainda não tem métrica.
        line_size = dpg.get_text_size("x")
        status_height = max(120, 7 * line_size[1] if line_size else 0)
        dpg.configure_item("twin_status_box", height=status_height)
        text_width = max(200, width - 20)
        for tag in (self.view.status_tag, self.view.warning_tag):
            dpg.configure_item(tag, wrap=text_width)
        for tag in ("twin_model_status", "twin_notice"):
            dpg.configure_item(tag, wrap=max(200, width - 32))
        dpg.configure_item("twin_simulation_notice", wrap=max(200, width - 40))
        dpg.configure_item("twin_approximations", wrap=max(200, width - 48))
        dpg.configure_item("twin_comparison_status", wrap=max(200, width - 40))

    def set_measured_stops(self, stops_rad, zero_mdeg, reverse):
        """Guarda os batentes medidos no referencial do zero informado."""
        self.measured_stops = None if stops_rad is None else tuple(stops_rad)
        self.measured_stops_key = (None if stops_rad is None
                                   else (int(zero_mdeg), int(reverse)))

    def measured_stops_for(self, settings):
        """Batentes medidos, se os ajustes em uso têm o mesmo zero e sentido."""
        if (self.measured_stops is None or settings is None
                or self.measured_stops_key != (settings.pendulum_zero_mdeg,
                                               settings.pendulum_reverse)):
            return None
        return self.measured_stops

    def reset_live(self):
        self.live = TwinLive(self.plant)
        self.live_frame = None
        self.live_received_s = None
        self._clear_view()

    def _clear_view(self):
        if self.view is None or self.view.drawlist is None:
            return
        dpg.delete_item(self.view.drawlist, children_only=True)
        dpg.set_value(self.view.status_tag, "")
        self.view.reset_text()
        self.last_draw_s = 0

    def feed(self, record, now_s):
        if record.active_settings is not None and record.active_settings != self.live.settings:
            self.live.feed(SettingsReply("STATUS", None, "OK", record.active_settings))
        if record.control_status is not None:
            self.live.feed(record.control_status)
        if record.balance_status is not None:
            self.live.feed(record.balance_status)
        self.live_frame = self.live.feed(record.sample)
        self.live_received_s = now_s

    def change_mode(self, sender=None, app_data=None):
        self.mode = dpg.get_value("twin_mode")
        self.cancel()
        if self.replay is not None:
            self.replay.pause()
        if self.simulation_replay is not None:
            self.simulation_replay.pause()
        offline = self.mode != MODE_LIVE
        dpg.configure_item("twin_replay_controls", show=self.mode == MODE_REPLAY)
        dpg.configure_item("twin_simulation_controls", show=self.mode == MODE_SIMULATION)
        dpg.configure_item("twin_cancel", show=offline)
        dpg.configure_item("twin_trajectory_section", show=offline)
        self._clear_comparison()
        # Ao vivo o aviso fica limpo; só a análise offline precisa declarar que
        # não envia comandos.
        dpg.set_value("twin_notice", " " if self.mode == MODE_LIVE else
                      "Análise offline; nenhum comando é enviado à placa.")
        self.last_draw_s = 0

    def _submit(self, job, function, *args):
        if self.future is not None:
            dpg.set_value("twin_notice", "Aguarde ou cancele o cálculo atual.")
            return
        self.job = job
        self.future = self.executor.submit(function, *args)
        dpg.configure_item("twin_cancel", enabled=True, show=True)
        dpg.set_value("twin_notice", "Processando " + job + " em segundo plano...")

    def load_model(self):
        self._submit("modelo", _read_model, dpg.get_value("twin_model_path"))

    def load_recording(self):
        trial = dpg.get_value("twin_trial")
        self._submit("registro", _read_replay, dpg.get_value("twin_record_path"),
                     self.plant, None if trial < 0 else trial)

    def _simulation_inputs(self):
        if self.plant is None:
            raise ValueError("Carregue um modelo identificado antes de simular.")
        settings = self.recording.settings if self.recording is not None else self.settings
        if settings is None:
            raise ValueError("Sem limites confirmados: conecte a placa ou abra um registro com ajustes.")
        required = {"torque_constant_unm_a", "motor_resistance_mohm", "motor_voltage_limit_mv",
                    "current_limit_ma", "torque_limit_unm", "control_period_us",
                    "pendulum_limit_mdeg"}
        if self.recording is not None and required.intersection(self.recording.settings_missing_fields):
            raise ValueError("Registro não contém todos os parâmetros necessários "
                             "(atuador, proteção angular e período).")
        actuator = ActuatorModel.from_settings(settings)
        stops = self.measured_stops_for(settings)
        if stops is None and dpg.get_value("twin_use_stops"):
            stops = (math.radians(dpg.get_value("twin_stop_lower")), math.radians(dpg.get_value("twin_stop_upper")))
        return settings, actuator, stops

    def run_simulation(self):
        try:
            settings, actuator, stops = self._simulation_inputs()
            duration = dpg.get_value("twin_duration")
            if not math.isfinite(duration) or not .01 <= duration <= 10:
                raise ValueError("Informe duração entre 0,01 e 10 s.")
            options = dict(torque_nm=dpg.get_value("twin_torque"), stops_rad=stops,
                           lqr_limit_rad=math.radians(settings.pendulum_limit_mdeg / 1000),
                           control_period_us=settings.control_period_us)
            self._submit("simulação", _calculate, self.plant, actuator,
                         math.radians(dpg.get_value("twin_initial_angle")), duration, options)
        except (ValueError, TypeError) as error:
            dpg.set_value("twin_notice", str(error))

    def compare(self):
        try:
            settings, actuator, stops = self._simulation_inputs()
            if self.replay is None or not self.replay.frames:
                raise ValueError("Abra um registro com amostras para comparar.")
            frames = self.replay.frames
            first = next((index for index, frame in enumerate(frames)
                          if frame.valid and not frame.stale and frame.pendulum_speed_rad_s is not None
                          and frame.wheel_speed_relative_rad_s is not None), None)
            if first is None:
                raise ValueError("Registro sem estado inicial válido com as duas velocidades.")
            frames = frames[first:]
            if (self.plant.geometric_zero_mdeg is not None
                    and self.plant.geometric_zero_mdeg != settings.pendulum_zero_mdeg):
                raise ValueError("Zero geométrico do modelo difere do registro; use um modelo compatível.")
            if any(b.time_us <= a.time_us for a, b in zip(frames, frames[1:])):
                raise ValueError("Escolha um registro sem reinícios para comparar com uma simulação.")
            commands = [(event.time_us, event.value.torque_unm / 1e6)
                        for event in self.recording.events if event.kind == "control"]
            if not commands:
                raise ValueError("Registro sem torque comandado; comparação exige quadros de controle.")
            horizon_s = dpg.get_value("twin_comparison_horizon")
            if not math.isfinite(horizon_s) or not .1 <= horizon_s <= 10:
                raise ValueError("Informe horizonte de comparação entre 0,1 e 10 s.")
            end_us = frames[0].time_us + int(round(horizon_s * 1e6))
            frames = tuple(frame for frame in frames if frame.time_us <= end_us)
            if len(frames) < 2:
                raise ValueError("Horizonte curto demais para o registro selecionado.")
            self._submit("comparação", _compare, self.plant, actuator, frames,
                         commands, settings.control_period_us, stops)
        except (ValueError, TypeError) as error:
            dpg.set_value("twin_notice", str(error))

    def cancel(self):
        if self.future is not None:
            self.future.cancel()
            self.future = None
            self.job = None
            dpg.set_value("twin_notice", "Resultado offline descartado. "
                                        "Cálculo já iniciado pode terminar em segundo plano.")
        dpg.configure_item("twin_cancel", enabled=False,
                           show=self.mode != MODE_LIVE)

    def _player(self):
        return self.replay if self.mode == MODE_REPLAY else self.simulation_replay

    def toggle_play(self):
        player = self._player()
        if player is not None:
            player.play() if player.paused else player.pause()

    def step(self):
        player = self._player()
        if player is not None:
            player.pause()
            player.step()
            self.last_draw_s = 0

    def change_speed(self, sender=None, app_data=None):
        player = self._player()
        if player is not None:
            player.set_speed(dpg.get_value("twin_speed"))

    def seek(self, sender=None, app_data=None):
        if self.replay is not None:
            self.replay.seek_elapsed(round(dpg.get_value("twin_seek") * 1e6))
            self.last_draw_s = 0

    def _clear_comparison(self):
        for tag in ("twin_measured_curve", "twin_simulated_curve", "twin_error_curve"):
            dpg.set_value(tag, [[], []])
        dpg.configure_item("twin_measured_curve", label="Medido / estimado no registro")
        dpg.set_value("twin_comparison_status", "")
        dpg.configure_item("twin_comparison_box", show=False)

    def _adopt_result(self, job, result):
        if job == "modelo":
            self.plant, self.model_path = result
            self.reset_live()
            self.simulation = self.simulation_replay = None
            self._clear_comparison()
            self.replay = None
            dpg.set_value("twin_notice", "Modelo carregado; parâmetros e aproximações disponíveis abaixo.")
            if self.recording is not None:
                self._submit("registro", _rebuild_replay, self.recording, self.plant)
            p = self.plant
            dpg.set_value("twin_model_status",
                          f"Modelo: {self.model_path}\n"
                          f"J haste {p.pendulum_inertia_kg_m2:.6g} kg·m² · "
                          f"J roda {p.wheel_inertia_kg_m2:.6g} kg·m² · gravidade {p.gravity_torque_nm:.5g} N·m · "
                          f"atrito roda {p.wheel_damping_nm_s:.5g} N·m·s · sentido {p.direction:+d}. "
                          f"Equilíbrio {math.degrees(p.equilibrium_offset_rad):+.3f}°. "
                          + ("Zero geométrico não identificado; a comparação "
                             "assume a referência do registro."
                             if p.geometric_zero_mdeg is None
                             else f"Zero geométrico {p.geometric_zero_mdeg / 1000:g}°."))
        elif job == "registro":
            self.recording, self.replay = result
            self.simulation = self.simulation_replay = None
            self._clear_comparison()
            self.replay.step()
            dpg.configure_item("twin_seek", max_value=max(.001, self.replay.duration_us / 1e6))
            dpg.set_value("twin_notice", f"Registro: {self.recording.path} · {len(self.replay.frames)} quadros · "
                          + " ".join(self.recording.warnings))
        elif job == "simulação":
            self._clear_comparison()
            self.simulation = result
            self.simulation_replay = TwinReplay.from_frames(result.frames)
            self.simulation_replay.step()
            self.simulation_replay.play()
            limit_source = (f"registro {self.recording.path}"
                            if self.recording is not None
                            else "ajustes confirmados da sessão")
            dpg.set_value("twin_notice", result.note + " Limites: " + limit_source + "." +
                          (" Encerrada: " + result.stopped_reason if result.stopped_reason else ""))
        elif job == "comparação":
            simulated, comparison, measured, source = result
            dpg.configure_item("twin_comparison_box", show=True)
            horizon_s = (measured[-1].time_us - measured[0].time_us) / 1e6
            dpg.set_value("twin_notice", f"Comparação em malha aberta concluída; horizonte "
                          f"{horizon_s:.2f} s. Limite LQR não aplicado.")
            dpg.configure_item("twin_measured_curve", label=_source_text(source).capitalize())
            dpg.set_value("twin_measured_curve", _curve(measured))
            dpg.set_value("twin_simulated_curve", _curve(simulated))
            dpg.set_value("twin_error_curve", _error_curve(comparison))
            coverage = (f"{comparison.compared_samples} amostras comparadas · "
                        f"{comparison.invalid_samples} inválidas · "
                        f"{comparison.stale_samples} antigas · "
                        f"{comparison.gaps} lacunas · {comparison.resets} reinícios · "
                        f"{comparison.out_of_range_samples} fora da simulação · "
                        f"{len(comparison.segments)} segmento(s)")
            if comparison.compared_samples:
                metrics = (f"RMSE {comparison.rmse_rad:.5f} rad · "
                           f"erro máximo {comparison.max_abs_rad:.5f} rad · "
                           f"viés {comparison.bias_rad:.5f} rad")
            else:
                metrics = "nenhuma amostra comparável no horizonte"
            dpg.set_value("twin_comparison_status",
                          f"Malha aberta: torque comandado gravado, sem realimentação; "
                          f"limite LQR não aplicado. Horizonte {horizon_s:.2f} s · "
                          f"origem {_source_text(source)} · {coverage}. {metrics}. "
                          "A fase inicial da roda sem medição usa zero arbitrário; "
                          "não afeta a dinâmica. "
                          + ("Zero geométrico do modelo não identificado: comparação "
                             "assume a referência do registro."
                             if self.plant.geometric_zero_mdeg is None else ""))

    def update(self, now_s, state):
        self.settings = state.active_settings
        if self.future is not None and self.future.done():
            job, future = self.job, self.future
            self.future = self.job = None
            dpg.configure_item("twin_cancel", enabled=False,
                               show=self.mode != MODE_LIVE)
            try:
                self._adopt_result(job, future.result())
            except (OSError, ValueError, TypeError, KeyError) as error:
                dpg.set_value("twin_notice", "Não foi possível concluir: " + str(error))
        elapsed_s = 0 if self.last_update_s is None else max(0, now_s - self.last_update_s)
        self.last_update_s = now_s
        if self.mode == MODE_LIVE:
            frame = self.live_frame
            if frame is not None:
                stale_after_s = self.live.builder.stale_after_us / 1e6
                age_us = frame.age_us + round(max(0, now_s - self.live_received_s) * 1e6)
                # Aviso só para o que exige ação; a idade normal da amostra já
                # aparece em Diagnóstico e não precisa ocupar a tela.
                if not state.connected:
                    notice = "Conexão encerrada; a vista mostra a última amostra."
                elif age_us / 1e6 > stale_after_s:
                    notice = f"Telemetria antiga: última amostra há {age_us / 1e6:.2f} s."
                else:
                    notice = " "
                dpg.set_value("twin_notice", notice)
                if not state.connected or age_us > self.live.builder.stale_after_us:
                    frame = replace(frame, stale=True, quality=QUALITY_STALE,
                                    note=_join_note(frame.note,
                                                    "telemetria antiga ou conexão encerrada"))
        else:
            player = self._player()
            frame = player.advance(elapsed_s) if player is not None else None
        if frame is not None and now_s - self.last_draw_s >= 1 / 30:
            settings = self.settings if self.mode == MODE_LIVE else (
                self.recording.settings if self.recording is not None else self.settings)
            limit = None if settings is None else math.radians(settings.pendulum_limit_mdeg / 1000)
            stops = self.measured_stops_for(settings)
            stops_source = "medidos"
            if stops is None:
                stops_source = "hipótese do usuário"
                if dpg.get_value("twin_use_stops"):
                    stops = (math.radians(dpg.get_value("twin_stop_lower")),
                             math.radians(dpg.get_value("twin_stop_upper")))
            self.view.update(frame, stops_rad=stops, stops_source=stops_source,
                             lqr_limit_rad=limit,
                             direction=None if self.plant is None else self.plant.direction,
                             now_s=now_s)
            self.last_draw_s = now_s

    def close(self):
        self.executor.shutdown(wait=False, cancel_futures=True)


def _read_model(path):
    path = Path(path)
    return PlantModel.from_mapping(json.loads(path.read_text(encoding="utf-8"))), path


def _read_replay(path, plant, trial):
    recording = load_recording(path, trial=trial)
    return recording, TwinReplay(recording, plant)


def _rebuild_replay(recording, plant):
    return recording, TwinReplay(recording, plant)


def _calculate(plant, actuator, angle_rad, duration_s, options):
    options = dict(options)
    if options.get("stops_rad") is not None:
        options["stops_rad"] = tuple(stop - plant.equilibrium_offset_rad for stop in options["stops_rad"])
    result = simulate(plant, actuator, angle_rad, duration_s, **options)
    return replace(result, frames=tuple(replace(frame,
                   pendulum_angle_rad=frame.pendulum_angle_rad + plant.equilibrium_offset_rad,
                   reference_rad=plant.equilibrium_offset_rad) for frame in result.frames))


def _compare(plant, actuator, measured, commands, control_period_us, stops):
    """Compara em malha aberta reaplicando o torque comandado gravado.

    A simulação não realimenta o estado medido e não aplica a proteção angular
    do LQR, que pertence ao controlador em execução. O horizonte curto limita a
    divergência exponencial natural da planta invertida; a origem da trajetória
    comparada (medida ou estimada) também é devolvida.
    """
    start = measured[0]
    if (not start.valid or start.stale or start.pendulum_speed_rad_s is None
            or start.wheel_speed_relative_rad_s is None):
        raise ValueError("Primeira amostra exige ângulo e velocidades válidos; não se assume repouso.")
    # O último comando anterior ao início precisa existir para não usar o futuro.
    previous = [value for timestamp, value in commands if timestamp <= start.time_us]
    if not previous:
        raise ValueError("Sem comando causal no início do trecho; selecione outro registro.")
    end_us = measured[-1].time_us
    sequence = [(0, previous[-1])]
    sequence.extend((timestamp - start.time_us, value) for timestamp, value in commands
                    if start.time_us < timestamp <= end_us)
    result = simulate(plant, actuator, start.pendulum_angle_rad - plant.equilibrium_offset_rad,
                      (end_us - start.time_us) / 1e6,
                      control_period_us=control_period_us, torque_sequence=sequence,
                      initial_pendulum_speed_rad_s=start.pendulum_speed_rad_s,
                      initial_wheel_speed_rad_s=start.wheel_speed_relative_rad_s,
                      wheel_angle_rad=start.wheel_angle_rad if start.wheel_angle_rad is not None else 0,
                      stops_rad=None if stops is None else tuple(
                          stop - plant.equilibrium_offset_rad for stop in stops))
    simulated = tuple(replace(frame, time_us=frame.time_us + start.time_us,
                              pendulum_angle_rad=frame.pendulum_angle_rad + plant.equilibrium_offset_rad,
                              reference_rad=plant.equilibrium_offset_rad) for frame in result.frames)
    return simulated, compare_trajectories(measured, simulated), measured, _curve_source(measured)


def _error_curve(comparison):
    """Erro por amostra com NaN entre segmentos; nunca liga trechos distintos."""
    segment_starts = {segment.start_time_us for segment in comparison.segments}
    times, errors = [], []
    previous = None
    for item in comparison.errors:
        if previous is not None and item.time_us in segment_starts:
            times.append(item.time_us / 1e6)
            errors.append(math.nan)
        times.append(item.time_us / 1e6)
        errors.append(item.error_rad)
        previous = item
    return [times, errors]


def _curve(frames):
    times, angles = [], []
    previous = None
    for frame in frames:
        if previous is not None and (frame.time_us <= previous.time_us
                or frame.quality in (QUALITY_GAP, QUALITY_RESET)
                or abs(frame.pendulum_angle_rad - previous.pendulum_angle_rad) > math.pi):
            times.append(frame.time_us / 1e6)
            angles.append(math.nan)
        times.append(frame.time_us / 1e6)
        angles.append(frame.pendulum_angle_rad if frame.valid and not frame.stale else math.nan)
        previous = frame
    return [times, angles]
