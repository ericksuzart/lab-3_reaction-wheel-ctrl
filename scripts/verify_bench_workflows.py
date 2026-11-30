"""Verifica fluxos, rolagem e texto da GUI com sessão real e placa sintética.

Não abre porta física. O registro usado na comparação tem cerca de 25 s; seus
quadros de controle são estimativas registradas, não nova validação mecânica.
As capturas cobrem 1920x1080 (Bancada sem rolagem) e 900x650. Use uma tela Xvfb
de pelo menos 1920x1080: xvfb-run -a -s "-screen 0 1920x1080x24".
"""

import argparse
from dataclasses import replace
import json
import math
from pathlib import Path
import time
from types import SimpleNamespace

import dearpygui.dearpygui as dpg

from pendulum_bench.gui import BenchWindow
from pendulum_bench.settings import minimum_fir_order
from pendulum_bench.session import BenchSession
from pendulum_bench.twin_panel import MODE_LIVE, MODE_REPLAY, MODE_SIMULATION
from scripts.benchmark_bench_gui import SyntheticBoard


SIZES = ((1920, 1080), (1366, 768), (1366, 700), (1280, 800), (900, 650))
BREAKPOINTS = {
    (1920, 1080): "wide",
    (1366, 768): "medium",
    (1366, 700): "medium",
    (1280, 800): "medium",
    (900, 650): "narrow",
}
TABS = ("monitor_tab", "config_tab", "diagnostics_tab")
CONFIG_SECTIONS = (
    ("config_sensors_section", "config_sensors"),
    ("motor_section", "config_motor"),
    ("lqr_section", "config_lqr"),
)


def broken_read(_size):
    raise OSError("Desconexão sintética para validação")


def run(output_dir):
    output_dir.mkdir(parents=True, exist_ok=True)
    board = SyntheticBoard(frames=20000, rate_hz=200)
    session = BenchSession(port="sintetica", open_connection=lambda *_args: board,
                           scan=lambda *_args, **_kwargs: [])
    dpg.create_context()
    dpg.configure_app(manual_callback_management=True)
    dpg.create_viewport(width=1920, height=1080, vsync=False)
    bench = BenchWindow(SimpleNamespace(window=10, csv=None), session=session)
    bench.build()
    dpg.setup_dearpygui()
    dpg.set_primary_window("bench", True)
    dpg.show_viewport()
    results = {"synthetic_only": True, "hardware_opened": False,
               "window_sizes": [f"{width}x{height}" for width, height in SIZES],
               "tabs": list(TABS), "checks": {}}

    def draw(count=1):
        for _ in range(count):
            bench.update()
            dpg.render_dearpygui_frame()
            time.sleep(.005)

    def wait(predicate, label, timeout_s=15):
        deadline_s = time.monotonic() + timeout_s
        while time.monotonic() < deadline_s:
            draw()
            if predicate():
                return
        raise AssertionError(f"Tempo esgotado: {label}; aviso={dpg.get_value('twin_notice')}")

    def resize(width, height):
        dpg.set_viewport_width(width)
        dpg.set_viewport_height(height)
        draw(8)
        client = (dpg.get_viewport_client_width(), dpg.get_viewport_client_height())
        assert client == (width, height), (
            f"Tela menor que {width}x{height} (cliente {client}); use "
            'xvfb-run -a -s "-screen 0 1920x1080x24"')

    def capture(name):
        # O desenho pode ter sido limpo por reset_live; renderize o estado atual
        # antes de copiar o framebuffer.
        draw(2)
        dpg.output_frame_buffer(file=str(output_dir / f"{name}.png"))
        draw(2)

    def mode(value):
        dpg.set_value("twin_mode", value)
        bench.twin_panel.change_mode()
        draw(3)

    QUICK_BUTTONS = (("quick_arm", "Armar motor"), ("quick_enable", "Ativar controle"))

    def assert_stop_motor(width, height, label):
        assert dpg.is_item_visible("stop_motor"), label
        x, y = dpg.get_item_rect_min("stop_motor")
        w, h = dpg.get_item_rect_size("stop_motor")
        assert 0 <= x < x + w <= width and 0 <= y < y + h <= height, (label, (x, y, w, h))
        assert dpg.get_item_configuration("stop_motor")["enabled"], label
        # Os botões rápidos acompanham as três abas e cabem na janela.
        for tag, text in QUICK_BUTTONS:
            assert dpg.is_item_visible(tag), (label, tag)
            assert dpg.get_item_parent(tag) == "command_bar", (label, tag)
            assert dpg.get_item_configuration(tag)["label"] == text, (label, tag)
            qx, qy = dpg.get_item_rect_min(tag)
            qw, qh = dpg.get_item_rect_size(tag)
            assert (0 <= qx < qx + qw <= width and 0 <= qy < qy + qh <= height), (
                label, tag, (qx, qy, qw, qh))
        return [x, y, w, h]

    FIXED_BOXES = ("twin_status_box", "sensor_summary")

    def fixed_box_heights():
        heights = {}
        for tag in FIXED_BOXES:
            state = dpg.get_item_state(tag)
            size = state.get("rect_size")
            heights[tag] = size[1] if size else None
        return heights

    def top_bar_anchors():
        return {"connection_status_y": dpg.get_item_rect_min("connection_status")[1],
                "stop_motor_y": dpg.get_item_rect_min("stop_motor")[1]}

    def assert_layout_stable(baseline, label):
        heights = fixed_box_heights()
        anchors = top_bar_anchors()
        assert heights == baseline["heights"], (label, baseline["heights"], heights)
        assert anchors == baseline["anchors"], (label, baseline["anchors"], anchors)

    def scroll_until_visible(item_tag, container_tag, target_y, attempts=5):
        """Rola o container até o item ficar perto de target_y na tela."""
        for _ in range(attempts):
            current = dpg.get_item_rect_min(item_tag)[1]
            delta = current - target_y
            if abs(delta) <= 2:
                return
            limit = dpg.get_y_scroll_max(container_tag)
            value = max(0, min(limit, dpg.get_y_scroll(container_tag) + delta))
            dpg.set_y_scroll(container_tag, value)
            draw(2)

    def check_text_overflow(width, height):
        """Nenhum mvText pode passar da largura útil da janela."""
        headers = [item for item in dpg.get_all_items()
                   if dpg.get_item_type(item) == "mvAppItemType::mvCollapsingHeader"]
        previous = [(item, dpg.get_value(item)) for item in headers]
        for item, _ in previous:
            dpg.set_value(item, True)
        checked = 0
        items = []
        for tab in TABS:
            dpg.set_value("bench_tabs", tab)
            draw(6)
            for item in dpg.get_all_items():
                if dpg.get_item_type(item) != "mvAppItemType::mvText":
                    continue
                if not dpg.is_item_visible(item):
                    continue
                state = dpg.get_item_state(item)
                position, size = state.get("rect_min"), state.get("rect_size")
                if not position or not size or size[0] <= 1:
                    continue
                checked += 1
                right = position[0] + size[0]
                if position[0] < -1 or right > width + 1:
                    label = dpg.get_item_configuration(item).get("label") or ""
                    items.append({"tab": tab, "tag": str(item), "label": label[:80],
                                  "right": right, "width": width})
        for item, value in previous:
            dpg.set_value(item, value)
        draw(4)
        return {"width": width, "height": height, "checked": checked, "items": items}

    def check_bancada(width, height):
        dpg.set_value("bench_tabs", "monitor_tab")
        draw(6)
        breakpoint = BREAKPOINTS[(width, height)]
        main_horizontal = dpg.get_item_configuration("monitor_main")["horizontal"]
        pair_horizontal = dpg.get_item_configuration("monitor_plot_pair")["horizontal"]
        assert main_horizontal == (breakpoint != "narrow"), (
            f"monitor_main em {width}x{height} ({breakpoint}): horizontal={main_horizontal}")
        assert pair_horizontal == (breakpoint == "wide"), (
            f"monitor_plot_pair em {width}x{height} ({breakpoint}): horizontal={pair_horizontal}")
        scroll_max_x = dpg.get_x_scroll_max("monitor_content")
        scroll_max_y = dpg.get_y_scroll_max("monitor_content")
        plot_scroll = (dpg.get_x_scroll_max("monitor_plot_column"),
                       dpg.get_y_scroll_max("monitor_plot_column"))
        twin_scroll = (dpg.get_x_scroll_max("monitor_twin_column"),
                       dpg.get_y_scroll_max("monitor_twin_column"))
        assert scroll_max_x == 0, (
            f"Bancada rola na horizontal em {width}x{height}: {scroll_max_x}")
        assert plot_scroll == (0, 0), (
            f"Coluna de plots rola em {width}x{height}: {plot_scroll}")
        stop_rect = assert_stop_motor(width, height, f"bancada {width}x{height}")
        assert dpg.get_item_configuration("enable_control")["label"] == "Ativar controle", (
            width, height, dpg.get_item_configuration("enable_control")["label"])
        assert not dpg.does_item_exist("twin_model_box"), (
            "o resumo do modelo deve ficar dentro do cabeçalho recolhível")
        data = {"breakpoint": breakpoint,
                "monitor_main_horizontal": main_horizontal,
                "monitor_plot_pair_horizontal": pair_horizontal,
                "scroll_max_x": scroll_max_x, "scroll_max_y": scroll_max_y,
                "plot_column_scroll_max": list(plot_scroll),
                "twin_column_scroll_max": list(twin_scroll), "stop_rect": stop_rect,
                "plot_heights": [dpg.get_item_rect_size(f"{name}_plot")[1]
                                 for name in ("pendulum", "motor")],
                "status_lines": len(panel.view.status_text.splitlines())}
        if breakpoint in ("wide", "medium"):
            # Gêmeo e gráficos preenchem a janela; nada fica abaixo da dobra.
            assert scroll_max_y == 0, f"Bancada rola em {width}x{height}: {scroll_max_y}"
            assert twin_scroll == (0, 0), (
                f"Coluna do gêmeo rola em {width}x{height}: {twin_scroll}")
            viewport_bottom = dpg.get_viewport_client_height()
            bottoms = {}
            for tag in ("pendulum_reading", "twin_notice", "pause", "pendulum_plot",
                        "motor_plot", "plot_options", "sensor_summary"):
                assert dpg.is_item_visible(tag), tag
                bottoms[tag] = (dpg.get_item_rect_min(tag)[1]
                                + dpg.get_item_rect_size(tag)[1])
                assert bottoms[tag] <= viewport_bottom + 1, (tag, bottoms[tag], viewport_bottom)
            data["item_bottoms"] = bottoms
        dpg.set_y_scroll("monitor_content", 0)
        draw(3)
        capture(f"bancada_{width}x{height}")
        if scroll_max_y > 0:
            dpg.set_y_scroll("monitor_content", scroll_max_y)
            draw(4)
            capture(f"bancada_rolagem_{width}x{height}")
            dpg.set_y_scroll("monitor_content", 0)
            draw(3)
        if breakpoint in ("wide", "medium"):
            # "Escala e zoom" aberta encolhe os gráficos em vez de rolar.
            dpg.set_value("plot_options", True)
            draw(6)
            options_scroll = (dpg.get_x_scroll_max("monitor_plot_column"),
                              dpg.get_y_scroll_max("monitor_plot_column"))
            assert options_scroll == (0, 0), (
                f"Escala e zoom cria rolagem em {width}x{height}: {options_scroll}")
            for tag in ("y_min", "y_max", "pendulum_auto_y", "motor_auto_y"):
                assert dpg.is_item_visible(tag), (width, height, tag)
            data["options_scroll"] = list(options_scroll)
            dpg.set_value("plot_options", False)
            draw(4)
        results["checks"][f"bancada_{width}x{height}"] = data

    def check_config(width, height):
        dpg.set_value("bench_tabs", "config_tab")
        draw(5)
        stop_rect = None
        # A seção de sensores é a única aberta por padrão.
        assert dpg.get_value("config_sensors_section") is True
        assert not dpg.get_value("motor_section")
        assert not dpg.get_value("lqr_section")
        for section, capture_name in CONFIG_SECTIONS:
            for other, _ in CONFIG_SECTIONS:
                dpg.set_value(other, other == section)
            dpg.set_y_scroll("config_content", 0)
            draw(6)
            stop_rect = assert_stop_motor(width, height, capture_name)
            capture(f"{capture_name}_{width}x{height}")
        # Filtros: IIR do 1º ao 3º grau e FIR com a menor ordem que atinge os
        # cortes, sem número livre.
        order_config = dpg.get_item_configuration("setting_filter_order")
        assert order_config["max_value"] == 3 and order_config["enabled"], order_config
        dpg.set_value("setting_filter_type", "FIR · Hamming")
        bench.change_filter_type()
        draw(4)
        order_config = dpg.get_item_configuration("setting_filter_order")
        assert not order_config["enabled"], order_config
        cutoff_hz = dpg.get_value("setting_motor_filter_cutoff_hz")
        period_us = dpg.get_value("setting_motor_period_us") * 1000
        assert dpg.get_value("setting_filter_order") >= minimum_fir_order(
            cutoff_hz * period_us / 1e6), dpg.get_value("setting_filter_order")
        assert "automático" in dpg.get_value("filter_hint"), dpg.get_value("filter_hint")
        dpg.set_value("setting_filter_type", "IIR · Butterworth")
        bench.change_filter_type()
        draw(4)
        # Busca de ajustes: abre a seção, destaca e rola até o campo.
        dpg.set_value("setting_search", "ganho")
        bench.search_settings()
        draw(8)
        assert bench.search_hit == "setting_lqr_angle_gain_micro", bench.search_hit
        assert dpg.get_value("search_result").startswith("1 de 3"), dpg.get_value("search_result")
        assert dpg.get_value("lqr_section") is True
        gain_rect = dpg.get_item_state("setting_lqr_angle_gain_micro")["rect_min"]
        content_height = dpg.get_item_state("config_content")["rect_size"][1]
        assert -1 <= gain_rect[1] <= content_height, (gain_rect, content_height)
        capture(f"busca_{width}x{height}")
        bench.search_settings()
        draw(6)
        assert dpg.get_value("search_result").startswith("2 de 3"), dpg.get_value("search_result")
        dpg.set_value("setting_search", "")
        bench.search_settings()
        draw(3)
        assert bench.search_hit is None
        dpg.set_y_scroll("config_content", 0)
        draw(3)
        results["checks"].setdefault(f"busca_{width}x{height}", {})["field"] = "setting_lqr_angle_gain_micro"
        labels = {
            "motor_adc_column": dpg.get_item_configuration("motor_adc_column")["label"],
            "pendulum_adc_column": dpg.get_item_configuration("pendulum_adc_column")["label"],
        }
        assert "REDUCED (10–90% VCC)" in labels["motor_adc_column"], labels
        assert "REDUCED (10–90% VCC)" in labels["pendulum_adc_column"], labels
        assert not dpg.does_item_exist("calibration_warning")
        defaults = {
            "pendulum_min_mv": dpg.get_value("setting_pendulum_min_mv"),
            "pendulum_max_mv": dpg.get_value("setting_pendulum_max_mv"),
            "motor_min_mv": dpg.get_value("setting_motor_min_mv"),
            "motor_max_mv": dpg.get_value("setting_motor_max_mv"),
        }
        assert abs(defaults["pendulum_min_mv"] - 0.330) < 1e-6, defaults
        assert abs(defaults["pendulum_max_mv"] - 2.970) < 1e-6, defaults
        results["checks"][f"config_{width}x{height}"] = {
            "sections": [section for section, _ in CONFIG_SECTIONS],
            "adc_column_labels": labels,
            "form_defaults_v": defaults,
            "stop_rect": stop_rect,
        }
        for section, _ in CONFIG_SECTIONS:
            dpg.set_value(section, section == "config_sensors_section")

    def check_diagnostics(width, height):
        dpg.set_value("bench_tabs", "diagnostics_tab")
        draw(5)
        content_tag = dpg.get_item_children("diagnostics_tab", 1)[0]
        dpg.set_y_scroll(content_tag, dpg.get_y_scroll_max(content_tag))
        draw(4)
        stop_rect = assert_stop_motor(width, height, f"diagnóstico {width}x{height}")
        capture(f"diagnostics_{width}x{height}")
        results["checks"][f"diagnostics_{width}x{height}"] = {"stop_rect": stop_rect}

    def check_tabs(width, height):
        check_bancada(width, height)
        check_config(width, height)
        check_diagnostics(width, height)
        overflow = check_text_overflow(width, height)
        results["checks"][f"text_overflow_{width}x{height}"] = overflow
        assert not overflow["items"], (
            f"Texto ultrapassa o container em {width}x{height}: {overflow['items'][:3]}")

    def twin_orientation_check(label, expect_rotation):
        view = panel.view
        for _ in range(40):
            if view.marker_model_angle_rad is not None:
                break
            panel.step()
            draw(1)
        assert view.pivot_point is not None and view.wheel_point is not None, label
        assert view.marker_model_angle_rad is not None, label
        assert view.marker_endpoint is not None, label
        # Vista espelhada: o ângulo de tela é o oposto do ângulo do modelo.
        assert abs(view.marker_angle_rad + view.marker_model_angle_rad) < 1e-9, label
        for _ in range(40):
            if view.rotation_screen_sign is not None:
                break
            panel.step()
            draw(1)
        data = {
            "pivot_point": [round(view.pivot_point[0], 2), round(view.pivot_point[1], 2)],
            "wheel_point": [round(view.wheel_point[0], 2), round(view.wheel_point[1], 2)],
            "marker_model_deg": round(math.degrees(view.marker_model_angle_rad), 3),
            "marker_screen_deg": round(math.degrees(view.marker_angle_rad), 3),
            "mirrored": True,
            "rotation_screen_sign": view.rotation_screen_sign,
            "status_lines": len(view.status_text.splitlines()),
        }
        # O status tem uma linha por grandeza; sentido, qualidade e referência
        # ficam no desenho e não voltam como texto.
        assert data["status_lines"] == 6, (label, view.status_text)
        for token in ("sentido", "marcador", "qualidade", "rotação"):
            assert token not in view.status_text, (label, token)
        if expect_rotation:
            assert data["rotation_screen_sign"] in (-1, 1), (label, data)
        results["checks"][label] = data
        return data

    session.start()
    try:
        wait(lambda: session.state.active_settings is not None, "GET inicial")
        board.started_s = time.monotonic()
        wait(lambda: bench.twin_panel.live_frame is not None, "gêmeo ao vivo")
        assert dpg.get_item_configuration("stop_motor")["enabled"]
        bench.send_request("DISABLE")
        wait(lambda: "DISABLE" in board.commands and session.state.pending_request is None,
             "parar motor")
        before_offline = list(board.commands)
        panel = bench.twin_panel
        panel.load_model()
        wait(lambda: panel.future is None, "carregar modelo")
        assert panel.plant is not None, dpg.get_value("twin_notice")
        for width, height in SIZES:
            resize(width, height)
            dpg.set_y_scroll("monitor_content", 0)
            draw(4)
            capture(f"live_{width}x{height}")
        twin_orientation_check("twin_live", expect_rotation=False)
        layout = {"heights": fixed_box_heights(), "anchors": top_bar_anchors()}
        results["checks"]["fixed_layout"] = layout

        resize(1920, 1080)
        mode(MODE_REPLAY)
        # Registro com telemetria: mostra o ponteiro e a seta de rotação da roda.
        dpg.set_value("twin_record_path", "docs/measurements/current_stop_lift_2026-11-04.json")
        dpg.set_value("twin_trial", -1)
        panel.load_recording()
        wait(lambda: panel.future is None, "abrir registro")
        assert panel.replay is not None and len(panel.replay.frames) > 100
        assert any(frame.wheel_angle_rad is not None for frame in panel.replay.frames)
        first_us = panel.replay.time_us
        panel.toggle_play()
        draw(6)
        panel.toggle_play()
        assert panel.replay.time_us > first_us
        paused_us = panel.replay.time_us
        draw(3)
        assert panel.replay.time_us == paused_us
        panel.step()
        assert panel.replay.time_us > paused_us
        dpg.set_value("twin_speed", 2)
        panel.change_speed()
        assert panel.replay.speed == 2
        dpg.set_value("twin_seek", .5)
        panel.seek()
        for width, height in SIZES:
            resize(width, height)
            dpg.set_y_scroll("monitor_twin_column",
                             dpg.get_y_scroll_max("monitor_twin_column"))
            dpg.set_y_scroll("monitor_content", 0)
            draw(4)
            scroll_until_visible("twin_compare", "monitor_twin_column", 470)
            capture(f"replay_{width}x{height}")
        twin_orientation_check("twin_replay", expect_rotation=True)
        assert_layout_stable(layout, "replay")
        # A comparação em malha aberta exige torque comandado; usa o registro de
        # alinhamento do motor, que só tem quadros de controle e sem reinícios.
        dpg.set_value("twin_record_path", "docs/measurements/lqr_after_motor_alignment_2026-11-03.json")
        dpg.set_value("twin_trial", 6)
        panel.load_recording()
        wait(lambda: panel.future is None, "abrir registro de comparação")
        assert panel.replay is not None and len(panel.replay.frames) > 100
        dpg.set_value("twin_seek", .5)
        panel.seek()
        panel.compare()
        wait(lambda: panel.future is None, "comparar trajetórias", timeout_s=30)
        comparison = dpg.get_value("twin_comparison_status")
        assert "RMSE" in comparison, dpg.get_value("twin_notice")
        assert dpg.get_value("twin_error_curve")[0]
        results["checks"]["real_recording_comparison"] = {
            "source": str(panel.recording.path), "trial": 6,
            "duration_s": panel.recording.duration_us / 1e6,
            "frames": len(panel.replay.frames), "summary": comparison,
            "error_points": len(dpg.get_value("twin_error_curve")[0]),
        }
        error_header = next(item for item in dpg.get_all_items()
                            if dpg.get_item_configuration(item).get("label") == "Trajetórias e erro angular")
        dpg.set_value(error_header, True)
        draw(4)
        for width, height in SIZES:
            resize(width, height)
            dpg.set_y_scroll("monitor_twin_column",
                             dpg.get_y_scroll_max("monitor_twin_column"))
            draw(4)
            scroll_until_visible(error_header, "monitor_twin_column", 300)
            capture(f"comparison_{width}x{height}")
        dpg.set_value(error_header, False)
        resize(1920, 1080)
        dpg.set_y_scroll("monitor_content", 0)
        draw(3)

        mode(MODE_SIMULATION)
        panel.run_simulation()
        wait(lambda: panel.future is None, "calcular simulação")
        assert panel.simulation is not None and len(panel.simulation.frames) > 1
        results["checks"]["simulation"] = {
            "frames": len(panel.simulation.frames), "stop": panel.simulation.stopped_reason,
            "note": panel.simulation.note,
        }
        for width, height in SIZES:
            resize(width, height)
            dpg.set_y_scroll("monitor_twin_column",
                             dpg.get_y_scroll_max("monitor_twin_column"))
            dpg.set_y_scroll("monitor_content", 0)
            draw(4)
            scroll_until_visible("twin_simulate", "monitor_twin_column", 470)
            capture(f"simulation_{width}x{height}")
        twin_orientation_check("twin_simulation", expect_rotation=True)
        assert_layout_stable(layout, "simulation")
        original_plant, original_recording = panel.plant, panel.recording
        panel.plant = None
        panel.run_simulation()
        assert "modelo identificado" in dpg.get_value("twin_notice")
        panel.plant = original_plant
        panel.recording = replace(original_recording, settings=None)
        panel.run_simulation()
        assert "Sem limites confirmados" in dpg.get_value("twin_notice")
        panel.recording = original_recording
        results["checks"]["missing_parameters_rejected"] = True
        panel._submit("cancelamento sintético", time.sleep, .2)
        panel.cancel()
        draw(10)
        assert panel.future is None and "descartado" in dpg.get_value("twin_notice")
        assert not dpg.get_item_configuration("twin_cancel")["enabled"]
        results["checks"]["offline_cancel"] = dpg.get_value("twin_notice")
        assert board.commands == before_offline, board.commands
        results["checks"]["offline_did_not_send_commands"] = list(board.commands)

        mode(MODE_LIVE)
        for width, height in SIZES:
            resize(width, height)
            check_tabs(width, height)

        board.read = broken_read
        wait(lambda: not session.state.connected, "desconexão")
        draw(4)
        assert not dpg.get_item_configuration("stop_motor")["enabled"]
        assert panel.live_frame is not None
        assert "encerrada" in dpg.get_value("twin_notice"), dpg.get_value("twin_notice")
        assert dpg.get_item_configuration("toolbar_hint")["show"]
        hint = dpg.get_value("toolbar_hint")
        assert hint, "toolbar_hint vazio na desconexão"
        assert dpg.get_item_configuration("reconnect")["enabled"]
        results["checks"]["disconnect"] = {
            "connection": session.state.connection,
            "message": dpg.get_value("connection_status"),
            "toolbar_hint": hint, "reconnect_enabled": True,
            "live_quality": panel.view.status_text,
        }
        dpg.set_value("bench_tabs", "monitor_tab")
        dpg.set_y_scroll("monitor_content", 0)
        draw(4)
        for width, height in SIZES:
            resize(width, height)
            assert dpg.is_item_visible("reconnect")
            assert "Reconectar" in dpg.get_value("connection_status")
            x, y = dpg.get_item_rect_min("reconnect")
            w, h = dpg.get_item_rect_size("reconnect")
            assert 0 <= x < x + w <= width and 0 <= y < y + h <= height
            capture(f"disconnected_{width}x{height}")
        assert_layout_stable(layout, "disconnected")
        results["passed"] = True
        (output_dir / "workflows.json").write_text(
            json.dumps(results, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        print(json.dumps(results, ensure_ascii=False))
    finally:
        bench.twin_panel.close()
        session.close()
        dpg.destroy_context()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    run(parser.parse_args().output_dir)


if __name__ == "__main__":
    main()
