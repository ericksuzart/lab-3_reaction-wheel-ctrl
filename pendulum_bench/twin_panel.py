"""Controles do gêmeo e abertura de registros, sem acesso à conexão serial.

A thread auxiliar lê arquivos. Somente a thread da janela toca em widgets;
trocar de modo ou cancelar invalida a entrega pendente.
"""

from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
import math

import dearpygui.dearpygui as dpg

from .bench_theme import SECONDARY
from .recording import load_recording
from .settings import SettingsReply
from .twin import QUALITY_STALE, TwinLive, TwinReplay, direction_from_settings
from .twin_view import TwinView


MODE_LIVE = "Ao vivo"
MODE_REPLAY = "Reprodução"


def _join_note(*notes):
    """Junta notas sem deixar separador quando a primeira está vazia."""
    return "; ".join(note for note in notes if note)


class TwinPanel:
    """Coordena desenho, reprodução e abertura de registros em uma área da bancada."""

    def __init__(self):
        self.view = None
        self.recording = None
        self.replay = None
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
        # Modo, desenho e status ocupam a faixa de cima; os controles de
        # reprodução ficam abaixo do status.
        with dpg.group(tag="twin_panel"):
            with dpg.group(tag="twin_header", horizontal=True):
                dpg.add_text("Gêmeo digital", tag="twin_title", color=SECONDARY)
                dpg.add_radio_button([MODE_LIVE, MODE_REPLAY], tag="twin_mode",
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
            dpg.add_button(label="Cancelar abertura", tag="twin_cancel",
                           callback=self.cancel, enabled=False, show=False)

    def resize(self, width, height):
        """Ajusta desenho, status e quebras de texto à coluna disponível."""
        # Em coluna estreita o título some para os dois modos caberem; o painel
        # continua identificado pela aba.
        dpg.configure_item("twin_title", show=width >= 300)
        drawing_width = min(320, width - 8)
        # A faixa fixa reserva cinco leituras e até duas linhas de alerta.
        # Desconte também o aviso de estado acima do desenho.
        notice_height = dpg.get_item_rect_size("twin_notice")[1]
        drawing_height = max(128, min(368, height - 192 - notice_height))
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
        dpg.configure_item("twin_notice", wrap=max(200, width - 32))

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
        self.live = TwinLive(self.settings)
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
        offline = self.mode != MODE_LIVE
        dpg.configure_item("twin_replay_controls", show=self.mode == MODE_REPLAY)
        dpg.configure_item("twin_cancel", show=offline)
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

    def load_recording(self):
        trial = dpg.get_value("twin_trial")
        self._submit("registro", _read_replay, dpg.get_value("twin_record_path"),
                     None if trial < 0 else trial)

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
        return self.replay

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

    def _adopt_result(self, job, result):
        if job == "registro":
            self.recording, self.replay = result
            self.replay.step()
            dpg.configure_item("twin_seek", max_value=max(.001, self.replay.duration_us / 1e6))
            dpg.set_value("twin_notice", f"Registro: {self.recording.path} · {len(self.replay.frames)} quadros · "
                          + " ".join(self.recording.warnings))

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
            frame = self.replay.advance(elapsed_s) if self.replay is not None else None
        if frame is not None and now_s - self.last_draw_s >= 1 / 30:
            settings = self.settings if self.mode == MODE_LIVE else (
                self.recording.settings if self.recording is not None else self.settings)
            limit = None if settings is None else math.radians(settings.pendulum_limit_mdeg / 1000)
            self.view.update(frame, stops_rad=self.measured_stops_for(settings),
                             stops_source="medidos", lqr_limit_rad=limit,
                             direction=direction_from_settings(settings),
                             now_s=now_s)
            self.last_draw_s = now_s

    def close(self):
        self.executor.shutdown(wait=False, cancel_futures=True)


def _read_replay(path, trial):
    recording = load_recording(path, trial=trial)
    return recording, TwinReplay(recording)
