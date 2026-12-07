"""Runner de sessão de bancada pós-flash: verifica, mede e relata em um comando.

Roda o roteiro do ensaio de controle com a placa, reutilizando a sessão e as
métricas do scripts/benchmark_control.py, e grava um relatório único. Não abre
a GUI e não grava a NVS: os ajustes comparados vão por SET e são restaurados no
final, junto com um DISABLE.

Passos (--steps, padrão all):
    verify      conecta, faz GET, confere o diagnóstico do sistema
                (control_work/foc_work, reset, heap/stack) e a telemetria,
                relatando avisos quando algum quadro esperado não chega.
    baseline    captura idle nos ajustes atuais; com --spin, também captura com
                a roda girando (MOTOR de velocidade conservador; exige Kt > 0).
    candidates  roda o preset candidatos (A atual, B/C 500 Hz/1 kHz, D/E
                aquisição 2 ms) e grava comparison.json/md.
    rates       compara a taxa do LQR (preset lqr-rates: 200/500 Hz, 1/2/4 kHz
                com os ganhos correspondentes) por SET, sem recompilar o
                firmware; captura curta por taxa e grava rates/table.md com
                jitter, intervalos do tick, períodos perdidos e trabalho no alvo.
    burst       rajada de 2 kHz por config escolhida (--burst-configs), com
                captura bruta em porta exclusiva (telemetria ligada) e análise
                por bandas (0-100/150-250/350-450/550-650 Hz) em um único
                trecho contínuo; lacunas ou saltos de timestamp dividem o
                trecho e nunca são concatenados na FFT.
    report      grava RELATORIO.md + results.json.

Uso na bancada (após gravar o firmware; GUI e outros monitores seriais fechados;
haste presa nos passos que acionam o motor):

    # Sessão completa (verify + baseline idle 30 s + candidatos + rajada + relatório)
    python3 -m scripts.bench_control_session --port /dev/ttyUSB0 \
        --output .cache/bench_control/sessao_pos_flash

    # Só a verificação de boot/protocolo/diagnóstico (rápido, motor parado)
    python3 -m scripts.bench_control_session --port /dev/ttyUSB0 --steps verify

    # Baseline idle + spin (precisa de Kt > 0; haste presa)
    python3 -m scripts.bench_control_session --port /dev/ttyUSB0 \
        --steps verify,baseline --spin

    # Rajada em configurações escolhidas (referência = A atual)
    python3 -m scripts.bench_control_session --port /dev/ttyUSB0 --steps burst,report \
        --burst-configs "A atual (NVS),B controle 500 Hz,C controle 1 kHz"

    # Compara a taxa do LQR (200/500 Hz/1/2/4 kHz) sem recompilar o firmware
    python3 -m scripts.bench_control_session --port /dev/ttyUSB0 --steps rates,report \
        --rates-duration 10 --output .cache/bench_control/taxa_lqr

    # Taxa do LQR com o controle ligado (haste perto da vertical)
    python3 -m scripts.bench_control_session --port /dev/ttyUSB0 --steps rates,report \
        --rates-scenario lqr --rates-duration 10 \
        --output .cache/bench_control/taxa_lqr_equilibrio

    # Sem hardware (CI/smoke): placa sintética, sem abrir serial
    python3 -m scripts.bench_control_session --synthetic \
        --steps verify,baseline,burst,report --baseline-duration 2 \
        --burst-configs "A atual (NVS)" --output .cache/bench_control/sessao_sintetica

Durações: --baseline-duration (padrão 30 s), --candidates-duration (20 s),
--rates-duration (10 s por taxa do LQR), --burst-duration (2 s, a janela do
firmware) e --settle (0,5 s). O relatório final tem as seções de verificação,
baseline, candidatos, rajada, taxa do LQR, trabalho no alvo e avisos de
segurança.
"""

import argparse
from dataclasses import asdict, replace
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import statistics
import sys
import time

from pendulum_bench.bench_metrics import comparison_table, markdown_tables, percentile
from pendulum_bench.control import parse_burst
from pendulum_bench.diagnostics import RESET_REASONS
from pendulum_bench.protocol import DEFAULT_BAUD, FrameDecoder, MSG_BURST
from pendulum_bench.serial_io import open_serial
from pendulum_bench.session import CONNECTION_CONNECTED
from pendulum_bench.settings import settings_command, validate_settings
from scripts.benchmark_control import (
    BURST_DURATION_S, Capture, POLL_INTERVAL_S, PRESETS, SCENARIOS,
    _build_payload, _capture_window, _comparison_markdown, _connect, _drain,
    _run_scenario, _send, _set_settings, _slug, _stop_motor, _wait_connected,
    _write_capture,
)


SCHEMA = "bench_control_session/1"
STEPS = ("verify", "baseline", "candidates", "rates", "burst", "report")
CANDIDATES_PRESET = "candidatos"
RATES_PRESET = "lqr-rates"
BURST_BANDS = ((0.0, 100.0), (150.0, 250.0), (350.0, 450.0), (550.0, 650.0))
BAND_KEYS = tuple(f"{low:g}-{high:g}" for low, high in BURST_BANDS)
# (campo do BurstSample, rótulo, unidade, escala para exibição)
BURST_SERIES = (
    ("current_q_ma", "Iq", "mA", 1.0),
    ("speed_mrad_s", "ω roda", "mrad/s", 1.0),
    ("torque_unm", "Torque", "mN·m", 0.001),
)
# Cadência da rajada do firmware: uma amostra a cada 500 us (2 kHz) durante a
# janela de 2 s, independente do tick do FOC. O time_us é o relógio de
# esp_timer truncado em 32 bits e a sequência avança mesmo quando a fila
# descarta a amostra, então lacunas aparecem na sequência e nos timestamps.
BURST_SAMPLE_PERIOD_US = 500.0
BURST_CLOCK_WRAP = 1 << 32
BURST_SEQUENCE_WRAP = 1 << 32
# Tolerância temporal para manter duas amostras no mesmo trecho contínuo: o
# intervalo precisa ficar dentro de 1,5 período do anterior.
BURST_CONTINUITY_FACTOR = 1.5
# Duração mínima de um trecho para a FFT: 0,25 s (500 amostras a 2 kHz) dá
# resolução de 4 Hz e 137 ciclos na banda mais alta analisada (650 Hz).
BURST_MIN_SEGMENT_S = 0.25
CONNECT_HINT = (
    "Confirme o firmware gravado, a porta serial e que a GUI ou outro monitor "
    "não estão abertos."
)


def _utc_now():
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def _get(mapping, *path, default=None):
    current = mapping
    for key in path:
        if not isinstance(current, dict):
            return default
        current = current.get(key)
        if current is None:
            return default
    return current


def _number(value, digits=3):
    if value is None:
        return "—"
    if isinstance(value, bool):
        return "sim" if value else "não"
    if isinstance(value, int):
        return str(value)
    return f"{value:.{digits}f}"


def _scaled(value, factor):
    return None if value is None else value * factor


def _table(headers, rows):
    lines = ["| " + " | ".join(headers) + " |",
             "| " + " | ".join("---" for _header in headers) + " |"]
    for row in rows:
        lines.append("| " + " | ".join(str(cell) for cell in row) + " |")
    return "\n".join(lines)


def _parse_steps(value):
    if value is None:
        return list(STEPS)
    if isinstance(value, (list, tuple)):
        requested = [str(item).strip().lower() for item in value if str(item).strip()]
    elif str(value).strip().lower() in ("", "all"):
        return list(STEPS)
    else:
        requested = [item.strip().lower() for item in str(value).split(",") if item.strip()]
    unknown = [item for item in requested if item not in STEPS]
    if unknown:
        raise ValueError(f"passo desconhecido: {', '.join(unknown)}; use {', '.join(STEPS)} ou all")
    return [step for step in STEPS if step in requested]


def _select_configs(configs, spec, what):
    if spec is None or str(spec).strip().lower() in ("", "all", "*"):
        return list(configs)
    if str(spec).strip().lower() == "none":
        return []
    selected = []
    for name in (item.strip() for item in str(spec).split(",") if item.strip()):
        matches = [config for config in configs if config["label"].lower() == name.lower()]
        if not matches:
            matches = [config for config in configs if name.lower() in config["label"].lower()]
        if len(matches) != 1:
            valid = "; ".join(config["label"] for config in configs)
            raise ValueError(f"configuração {name!r} não encontrada em {what}; opções: {valid}")
        if matches[0] not in selected:
            selected.append(matches[0])
    return selected


def _validate_session_args(*, baseline_duration_s, candidates_duration_s, rates_duration_s,
                           burst_duration_s, settle_s, spin_speed_rad_s):
    for label, value in (("--baseline-duration", baseline_duration_s),
                         ("--candidates-duration", candidates_duration_s),
                         ("--rates-duration", rates_duration_s),
                         ("--burst-duration", burst_duration_s)):
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{label} deve ser positivo")
    if not math.isfinite(settle_s) or settle_s < 0:
        raise ValueError("--settle não pode ser negativo")
    if not math.isfinite(spin_speed_rad_s) or spin_speed_rad_s <= 0:
        raise ValueError("--spin-speed deve ser positivo")


def _default_output():
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return Path(".cache") / "bench_control" / f"sessao_{stamp}"


def _connect_with_hint(port, baud, synthetic, board):
    try:
        return _connect(port, baud, synthetic, board)
    except (RuntimeError, OSError) as error:
        raise RuntimeError(f"{error}. {CONNECT_HINT}") from error


def _reset_reason(code):
    if code is None:
        return None
    if 0 <= code < len(RESET_REASONS):
        return RESET_REASONS[code]
    return f"código {code}"


def _i2c_cadence(samples, name):
    """Repetições da referência I2C por aquisição.

    No modo analógico com período >= 2 ms, a referência atualiza no passe a cada
    quatro amostras (fora da conferência de CONF); abaixo de 2 ms, segue a grade
    de 100 ms quando há folga.
    """
    seen, stamps = set(), []
    for sample in samples:
        stamp = getattr(sample, f"{name}_time_us")
        if stamp in seen:
            continue
        seen.add(stamp)
        if getattr(sample, f"{name}_i2c_valid"):
            stamps.append(getattr(sample, f"{name}_i2c_time_us"))
    if not stamps:
        return None
    runs, length = [], 1
    for previous, current in zip(stamps, stamps[1:]):
        if current == previous:
            length += 1
        else:
            runs.append(length)
            length = 1
    runs.append(length)
    return {
        "valid_fraction": len(stamps) / len(seen) if seen else 0.0,
        "median_repeats": statistics.median(runs),
        "max_repeats": max(runs),
        "unique_stamps": len(runs),
    }


def _i2c_cadence_all(samples):
    return {name: _i2c_cadence(samples, name) for name in ("pendulum", "motor")}


def run_verify(session, settings, *, port, synthetic, timeout_s=4.0):
    """Aguarda telemetria e diagnóstico do sistema e relata avisos de ausência."""
    deadline_s = time.monotonic() + timeout_s
    state = session.state
    while time.monotonic() < deadline_s:
        state = session.poll()
        if state.link_error is not None:
            raise RuntimeError(f"link serial caiu: {state.link_error}")
        if state.latest_sample is not None and state.system_diagnostic is not None:
            break
        time.sleep(POLL_INTERVAL_S)
    system = state.system_diagnostic
    sample = state.latest_sample
    warnings = []
    if sample is None:
        warnings.append("Nenhuma amostra de telemetria recebida; confira o envio de ângulos.")
    if system is None:
        warnings.append(
            "Diagnóstico do sistema não chegou; firmware incompatível.")
    else:
        if system.control_work_max_us == 0 or system.foc_work_max_us == 0:
            warnings.append(
                "control_work_max_us/foc_work_max_us zerados no diagnóstico do sistema.")
        if system.reset_reason not in (1,):
            warnings.append(
                f"Último reset: {_reset_reason(system.reset_reason)}; esperado energização após o flash.")
    if settings.telemetry_enabled != 1:
        warnings.append("Envio de telemetria desativado nos ajustes atuais; o baseline ficaria vazio.")
    if settings.torque_constant_unm_a <= 0:
        warnings.append(
            "torque_constant_unm_a = 0; cenários spin/rajada não podem acionar o motor.")
    return {
        "port": "sintetica" if synthetic else port,
        "connected": state.connection == CONNECTION_CONNECTED,
        "board_reset_count": state.board_reset_count,
        "settings": asdict(settings),
        "telemetry_ok": sample is not None,
        "telemetry_rate_hz_expected": 1000.0 / settings.telemetry_period_ms,
        "system_diagnostic": asdict(system) if system is not None else None,
        "reset_reason": _reset_reason(system.reset_reason) if system is not None else None,
        "warnings": warnings,
    }


def _capture_scenario(session, *, label, scenario, settings, duration_s, settle_s,
                      speed_rad_s, synthetic, port, overrides, output_dir):
    """Executa um cenário e captura a janela; grava CSV/JSON quando há pasta."""
    actions = _run_scenario(session, scenario, settings, speed_rad_s, 0.5)
    _drain(session, settle_s)
    stats_start = session.poll().stats
    capture = _capture_window(session, duration_s)
    stats_end = session.poll().stats
    payload = _build_payload(
        label=label, scenario=scenario, synthetic=synthetic, port=port,
        duration_s=duration_s, settle_s=settle_s, overrides=overrides,
        settings=settings, actions=actions, capture=capture,
        stats_start=stats_start, stats_end=stats_end,
    )
    if output_dir is not None:
        payload["output_dir"] = str(output_dir)
        _write_capture(output_dir, payload, capture)
    return payload, capture


def run_baseline(session, *, initial_settings, duration_s, settle_s, speed_rad_s, spin,
                 synthetic, port, output_dir, progress=None):
    """Captura idle nos ajustes atuais e, opcionalmente, com a roda girando."""
    entries = []
    scenarios = ["idle"] + (["spin"] if spin else [])
    for scenario in scenarios:
        directory = (Path(output_dir) / "baseline" / scenario
                     if output_dir is not None else None)
        if progress:
            progress(f"baseline {scenario}: capturando {duration_s:g} s")
        try:
            payload, capture = _capture_scenario(
                session, label=f"baseline {scenario}", scenario=scenario,
                settings=initial_settings, duration_s=duration_s, settle_s=settle_s,
                speed_rad_s=speed_rad_s, synthetic=synthetic, port=port,
                overrides={}, output_dir=directory,
            )
        except (OSError, RuntimeError, ValueError) as error:
            entries.append({
                "label": f"baseline {scenario}",
                "scenario": scenario,
                "directory": str(directory) if directory is not None else None,
                "settings": asdict(initial_settings),
                "metrics": None,
                "warnings": [f"baseline {scenario} falhou: {error}"],
                "i2c_cadence": None,
            })
            _stop_motor(session)
            continue
        entries.append({
            "label": f"baseline {scenario}",
            "scenario": scenario,
            "directory": str(directory) if directory is not None else None,
            "settings": payload["settings"],
            "metrics": payload["metrics"],
            "warnings": payload["warnings"],
            "i2c_cadence": _i2c_cadence_all(capture.samples),
        })
        _stop_motor(session)
    return entries


def _target_settings(initial_settings, overrides, label):
    target = replace(initial_settings, **overrides)
    try:
        validate_settings(target)
    except ValueError as error:
        raise ValueError(f"configuração {label!r} inválida: {error}") from error
    return target


def run_candidates(session, *, initial_settings, configs, scenario, duration_s, settle_s,
                   speed_rad_s, synthetic, port, output_dir, progress=None):
    """Roda o preset de candidatos com SET e monta a tabela comparativa."""
    runs, errors = [], []
    for index, config in enumerate(configs):
        label = config["label"]
        overrides = dict(config.get("settings") or {})
        try:
            target = _target_settings(initial_settings, overrides, label)
            active = _set_settings(session, target)
        except (OSError, RuntimeError, ValueError) as error:
            errors.append({"label": label, "error": str(error)})
            continue
        directory = (Path(output_dir) / "candidates" / f"{index + 1:02d}_{_slug(label)}"
                     if output_dir is not None else None)
        if progress:
            progress(f"candidatos: {label} ({duration_s:g} s)")
        try:
            payload, _capture = _capture_scenario(
                session, label=label, scenario=scenario, settings=active,
                duration_s=duration_s, settle_s=settle_s, speed_rad_s=speed_rad_s,
                synthetic=synthetic, port=port, overrides=overrides,
                output_dir=directory,
            )
        except (OSError, RuntimeError, ValueError) as error:
            errors.append({"label": label, "error": str(error)})
            _stop_motor(session)
            continue
        runs.append({
            "label": label,
            "directory": str(directory) if directory is not None else None,
            "settings": payload["settings"],
            "metrics": payload["metrics"],
            "warnings": payload["warnings"],
            "actions": payload["actions"],
        })
        _stop_motor(session)
    table = comparison_table(runs, sort_by="label")
    result = {
        "sort_by": table["sort_by"],
        "descending": table["descending"],
        "rows": table["rows"],
        "runs": runs,
        "errors": errors,
        "directory": None,
    }
    if output_dir is not None:
        directory = Path(output_dir) / "candidates"
        directory.mkdir(parents=True, exist_ok=True)
        report = {
            "schema": SCHEMA,
            "synthetic": synthetic,
            "scenario": scenario,
            "port": port,
            "generated_utc": _utc_now(),
            "duration_s": duration_s,
            "settle_s": settle_s,
            "sort_by": table["sort_by"],
            "descending": table["descending"],
            "rows": table["rows"],
            "runs": runs,
        }
        (directory / "comparison.json").write_text(
            json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        (directory / "comparison.md").write_text(
            _comparison_markdown(report), encoding="utf-8")
        result["directory"] = str(directory)
    return result


# ---------------------------------------------------------------------------
# Taxa do LQR: SET por taxa (control_period_us + ganhos), captura curta e tabela.
# ---------------------------------------------------------------------------
RATES_COLUMNS = (
    ("label", "Configuração", None),
    ("control_period_us", "control_period_us", 0),
    ("lqr_rate_hz", "Taxa LQR (Hz)", 1),
    ("control_interval_median_us", "control_interval_us med (µs)", 1),
    ("control_interval_p95_us", "control_interval_us p95 (µs)", 1),
    ("tick_rate_hz", "Taxa medida do tick (Hz)", 1),
    ("missed_periods", "Perd. controle", 0),
    ("control_frame_rate_hz", "Quadros controle (Hz)", 1),
    ("pendulum_raw_mrad", "WN bruto haste (mrad)", 3),
    ("pendulum_filtered_mrad", "WN filtrado haste (mrad)", 3),
    ("pendulum_gain_db", "Ganho (dB)", 1),
    ("control_work_median_us", "control_work med (µs)", 1),
    ("control_work_max_us", "control_work máx (µs)", 0),
    ("foc_work_median_us", "foc_work med (µs)", 1),
    ("foc_work_max_us", "foc_work máx (µs)", 0),
    ("max_age_ms", "Idade máx (ms)", 2),
)


def _timing_metrics(capture, metrics):
    """Intervalos e trabalho do controle medidos nos diagnósticos da captura."""

    def stats(values, positive=False):
        clean = [value for value in values
                 if value is not None and (value > 0 if positive else True)]
        if not clean:
            return {"count": 0, "median": None, "p95": None, "max": None, "mean": None}
        return {
            "count": len(clean),
            "median": statistics.median(clean),
            "p95": percentile(clean, .95),
            "max": max(clean),
            "mean": statistics.fmean(clean),
        }

    # A sessão mantém o último diagnóstico no estado; o primeiro poll de uma
    # captura pode trazer um quadro anterior à janela (de antes do SET). Filtra
    # pelo intervalo de telemetria da própria janela.
    first_us = _get(metrics, "window", "first_time_us")
    last_us = _get(metrics, "window", "last_time_us")

    def in_window(frame):
        if first_us is not None and frame.time_us < first_us:
            return False
        return last_us is None or frame.time_us <= last_us

    motor_diagnostics = [frame for frame in capture.motor_diagnostic if in_window(frame)]
    system_diagnostics = [frame for frame in capture.system_diagnostic if in_window(frame)]
    intervals = stats([frame.control_interval_us for frame in motor_diagnostics],
                      positive=True)
    sample_intervals = stats([frame.sample_interval_us for frame in motor_diagnostics],
                             positive=True)
    work = stats([frame.control_work_us for frame in system_diagnostics])
    foc = stats([frame.foc_work_us for frame in system_diagnostics])
    work_max = [frame.control_work_max_us for frame in system_diagnostics]
    foc_max = [frame.foc_work_max_us for frame in system_diagnostics]
    return {
        "control_interval_us": intervals,
        "tick_rate_hz": (1e6 / intervals["median"]) if intervals["median"] else None,
        "sample_interval_us": sample_intervals,
        "control_work_us": work,
        "control_work_max_us": max(work_max) if work_max else None,
        "foc_work_us": foc,
        "foc_work_max_us": max(foc_max) if foc_max else None,
        "control_frames": len(capture.control),
        "control_frame_rate_hz": _get(metrics, "control", "effective_rate_hz"),
        "firmware_missed_periods": _get(metrics, "control", "firmware_missed_periods"),
    }


def _rates_row(run):
    settings = run.get("settings") or {}
    metrics = run.get("metrics") or {}
    timing = run.get("timing") or {}
    angle = _get(metrics, "angle_jitter", "pendulum") or {}
    interval = timing.get("control_interval_us") or {}
    control_period = settings.get("control_period_us")
    return {
        "label": run.get("label"),
        "control_period_us": control_period,
        "lqr_rate_hz": (1e6 / control_period) if control_period else None,
        "control_interval_median_us": interval.get("median"),
        "control_interval_p95_us": interval.get("p95"),
        "tick_rate_hz": timing.get("tick_rate_hz"),
        "missed_periods": timing.get("firmware_missed_periods"),
        "control_frame_rate_hz": timing.get("control_frame_rate_hz"),
        "pendulum_raw_mrad": _scaled(_get(angle, "raw", "white_noise_rms"), 1000),
        "pendulum_filtered_mrad": _scaled(_get(angle, "filtered", "white_noise_rms"), 1000),
        "pendulum_gain_db": _get(angle, "white_noise_rms_db"),
        "control_work_median_us": _get(timing, "control_work_us", "median"),
        "control_work_max_us": timing.get("control_work_max_us"),
        "foc_work_median_us": _get(timing, "foc_work_us", "median"),
        "foc_work_max_us": timing.get("foc_work_max_us"),
        "max_age_ms": _max_age_ms(metrics),
    }


def _rate_cell(value, digits):
    if value is None:
        return "—"
    return f"{value:.{digits}f}"


def _rates_table(rows):
    headers = [title for _key, title, _digits in RATES_COLUMNS]
    body = [[row.get("label")] + [
        _rate_cell(row.get(key), digits) for key, _title, digits in RATES_COLUMNS[1:]
    ] for row in rows]
    return _table(headers, body)


def _rates_notes():
    return [
        "Taxa LQR é o ajuste control_period_us (gate em tempo de execução); o "
        "control_interval_us publicado pelo firmware é o período da task de controle "
        "do build e não muda com ela.",
        "Esperado: períodos perdidos ~0, p95 próximo da mediana e control_work/foc_work "
        "bem abaixo do intervalo do tick.",
        "No cenário idle o LQR não executa; use --rates-scenario lqr (haste perto da "
        "vertical) para medir o custo e a estabilidade de cada taxa.",
        "Os quadros de controle são publicados a 20 Hz; eles não medem a taxa do LQR.",
        "Compare o jitter entre as taxas: a taxa maior só compensa se o ruído e o "
        "trabalho no alvo não piorarem.",
    ]


def _rates_markdown(rates):
    if not rates or not rates.get("rows"):
        return ["Sem comparação de taxa do LQR.", ""]
    lines = [
        f"Cenário: {rates.get('scenario') or '—'} · duração "
        f"{(rates.get('duration_s') or 0):g} s por taxa "
        f"(estabilização {(rates.get('settle_s') or 0):g} s).",
        "",
        _rates_table(rates["rows"]),
        "",
        "Notas:",
        "",
    ]
    lines += [f"- {note}" for note in _rates_notes()]
    lines.append("")
    return lines


def run_rates(session, *, initial_settings, configs, scenario, duration_s, settle_s,
              speed_rad_s, synthetic, port, output_dir, progress=None):
    """Compara a taxa do LQR do preset lqr-rates com SET, sem SAVE."""
    runs, errors = [], []
    for index, config in enumerate(configs):
        label = config["label"]
        overrides = dict(config.get("settings") or {})
        try:
            target = _target_settings(initial_settings, overrides, label)
            active = _set_settings(session, target)
        except (OSError, RuntimeError, ValueError) as error:
            errors.append({"label": label, "error": str(error)})
            continue
        directory = (Path(output_dir) / "rates" / f"{index + 1:02d}_{_slug(label)}"
                     if output_dir is not None else None)
        if progress:
            progress(f"taxa do LQR: {label} ({duration_s:g} s)")
        try:
            payload, capture = _capture_scenario(
                session, label=label, scenario=scenario, settings=active,
                duration_s=duration_s, settle_s=settle_s, speed_rad_s=speed_rad_s,
                synthetic=synthetic, port=port, overrides=overrides,
                output_dir=directory,
            )
        except (OSError, RuntimeError, ValueError) as error:
            errors.append({"label": label, "error": str(error)})
            _stop_motor(session)
            continue
        runs.append({
            "label": label,
            "directory": str(directory) if directory is not None else None,
            "settings": payload["settings"],
            "metrics": payload["metrics"],
            "warnings": payload["warnings"],
            "actions": payload["actions"],
            "timing": _timing_metrics(capture, payload["metrics"]),
        })
        _stop_motor(session)
    rows = [_rates_row(run) for run in runs]
    result = {
        "scenario": scenario,
        "duration_s": duration_s,
        "settle_s": settle_s,
        "rows": rows,
        "runs": runs,
        "errors": errors,
        "directory": None,
    }
    if output_dir is not None:
        directory = Path(output_dir) / "rates"
        directory.mkdir(parents=True, exist_ok=True)
        (directory / "table.md").write_text("\n".join(_rates_markdown(result)),
                                             encoding="utf-8")
        (directory / "results.json").write_text(
            json.dumps({**result, "schema": SCHEMA, "synthetic": synthetic, "port": port,
                        "generated_utc": _utc_now()},
                       indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        result["directory"] = str(directory)
    return result


def _rates_checks(run):
    """Avisos de timing e de trabalho no alvo de uma taxa medida."""
    warnings = []
    timing = run.get("timing") or {}
    label = run.get("label")
    missed = timing.get("firmware_missed_periods") or 0
    if missed:
        warnings.append(f"taxa {label}: {missed} período(s) perdido(s) no controle.")
    interval = timing.get("control_interval_us") or {}
    median = interval.get("median")
    p95 = interval.get("p95")
    if median and p95 and p95 > 1.5 * median:
        warnings.append(f"taxa {label}: intervalo do tick com p95 {p95:.0f} µs "
                        f"(mediana {median:.0f} µs).")
    for key, name in (("control_work_max_us", "control_work"),
                      ("foc_work_max_us", "foc_work")):
        maximum = timing.get(key)
        if median and maximum and maximum >= median:
            warnings.append(f"taxa {label}: {name} máx {maximum} µs maior que o "
                            f"intervalo do tick ({median:.0f} µs).")
    if not timing.get("control_frames"):
        warnings.append(f"taxa {label}: sem quadros de controle na captura.")
    return warnings


# ---------------------------------------------------------------------------
# Rajada de 2 kHz: espectro por bandas sem numpy (FFT radix-2 com janela Hann).
# ---------------------------------------------------------------------------
def _hann_window(count):
    if count < 2:
        return [0.0] * count
    return [0.5 * (1.0 - math.cos(math.tau * index / (count - 1)))
            for index in range(count)]


def _fft_in_place(real, imag):
    size = len(real)
    j = 0
    for i in range(1, size):
        bit = size >> 1
        while j & bit:
            j ^= bit
            bit >>= 1
        j |= bit
        if i < j:
            real[i], real[j] = real[j], real[i]
            imag[i], imag[j] = imag[j], imag[i]
    length = 2
    while length <= size:
        angle = -math.tau / length
        wlen_real, wlen_imag = math.cos(angle), math.sin(angle)
        half = length // 2
        for start in range(0, size, length):
            w_real, w_imag = 1.0, 0.0
            for offset in range(half):
                index = start + offset
                other = index + half
                u_real, u_imag = real[index], imag[index]
                v_real = real[other] * w_real - imag[other] * w_imag
                v_imag = real[other] * w_imag + imag[other] * w_real
                real[index], imag[index] = u_real + v_real, u_imag + v_imag
                real[other], imag[other] = u_real - v_real, u_imag - v_imag
                w_real, w_imag = (w_real * wlen_real - w_imag * wlen_imag,
                                  w_real * wlen_imag + w_imag * wlen_real)
        length <<= 1


def _windowed_spectrum(values, rate_hz):
    """Espectro de amplitudes de pico, tamanho da FFT e dados da janela Hann."""
    count = len(values)
    if count < 4 or rate_hz <= 0:
        return [], 0, 0.0, 0.0
    window = _hann_window(count)
    window_sum = sum(window)
    window_energy = sum(value * value for value in window)
    windowed = [value * window[index] for index, value in enumerate(values)]
    size = 1
    while size < count:
        size <<= 1
    real = list(windowed) + [0.0] * (size - count)
    imag = [0.0] * size
    _fft_in_place(real, imag)
    scale = 2.0 / window_sum if window_sum else 0.0
    spectrum = [(index * rate_hz / size, scale * math.hypot(real[index], imag[index]))
                for index in range(1, size // 2 + 1)]
    return spectrum, size, window_sum, window_energy


def band_rms(spectrum, low_hz, high_hz, *, size, window_sum, window_energy):
    """RMS na banda a partir do espectro janelado (potência da janela Hann)."""
    if not size or not window_energy:
        return 0.0
    total = 0.0
    for frequency, amplitude in spectrum:
        if low_hz <= frequency < high_hz:
            total += amplitude * amplitude
    # amplitude = 2|X|/soma_janela; a potência média usa a energia da janela e o
    # tamanho real da FFT. Dividir pela contagem subestimaria o divisor quando
    # o trecho é menor que a potência de dois seguinte (zero-padding).
    return math.sqrt(total * window_sum * window_sum / (2.0 * size * window_energy))


def _top_peaks(spectrum, count=4, min_hz=20.0, spacing_hz=5.0):
    chosen = []
    for frequency, amplitude in sorted(spectrum, key=lambda item: item[1], reverse=True):
        if frequency < min_hz:
            continue
        if any(abs(frequency - other) < spacing_hz for other, _amplitude in chosen):
            continue
        chosen.append((frequency, amplitude))
        if len(chosen) == count:
            break
    return chosen


def _analyze_series(values, rate_hz):
    if len(values) < 32:
        return None
    average = statistics.fmean(values)
    centered = [value - average for value in values]
    spectrum, size, window_sum, window_energy = _windowed_spectrum(centered, rate_hz)
    bands = {}
    for low_hz, high_hz in BURST_BANDS:
        if low_hz < rate_hz / 2.0:
            bands[f"{low_hz:g}-{high_hz:g}"] = band_rms(
                spectrum, low_hz, min(high_hz, rate_hz / 2.0),
                size=size, window_sum=window_sum, window_energy=window_energy)
    return {
        "count": len(values),
        "mean": average,
        "std": statistics.pstdev(values),
        "p2p": max(values) - min(values),
        "bands": bands,
        "peaks": _top_peaks(spectrum),
    }


def _burst_intervals_us(frames):
    """Intervalos desembrulhados entre quadros consecutivos da rajada."""
    intervals = []
    for before, after in zip(frames, frames[1:]):
        delta = (after.time_us - before.time_us) % BURST_CLOCK_WRAP
        # Um salto para trás não é volta válida do relógio: o trecho é cortado
        # como descontinuidade temporal.
        if 0 < delta <= BURST_CLOCK_WRAP // 2:
            intervals.append(delta)
    return intervals


def _burst_elapsed_us(frames):
    """Instantes relativos ao primeiro quadro, desfazendo a volta do relógio."""
    times = [0]
    for before, after in zip(frames, frames[1:]):
        delta = (after.time_us - before.time_us) % BURST_CLOCK_WRAP
        if delta > BURST_CLOCK_WRAP // 2:
            delta = 0
        times.append(times[-1] + delta)
    return times


def _burst_rate(frames):
    """Taxa média pelos intervalos entre quadros, desfazendo o wrap de 32 bits.

    A média preserva a cadência quando o tick do FOC quantiza os timestamps em
    dois valores simétricos (por exemplo, 429 e 571 us em torno de 500 us); a
    mediana cairia em um dos lados e inventaria uma taxa menor. Lacunas
    continuam contadas pela sequência em _burst_sequence_gaps().
    """
    intervals = _burst_intervals_us(frames)
    if not intervals:
        return None, None
    mean_us = statistics.mean(intervals)
    return (1e6 / mean_us if mean_us else None), mean_us


def _burst_sequence_gaps(frames):
    """Períodos perdidos informados pela sequência, desfazendo o wrap de 32 bits."""
    gaps = 0
    for before, after in zip(frames, frames[1:]):
        step = (after.sequence - before.sequence) % BURST_SEQUENCE_WRAP
        if 1 < step <= BURST_SEQUENCE_WRAP // 2:
            gaps += step - 1
    return gaps


def _burst_segment_ranges(frames, times_us):
    """Faixas de índices em que sequência e timestamp são contínuos."""
    max_step_us = BURST_CONTINUITY_FACTOR * BURST_SAMPLE_PERIOD_US
    ranges = [[0]]
    for index in range(1, len(frames)):
        step = (frames[index].sequence - frames[index - 1].sequence) % BURST_SEQUENCE_WRAP
        delta_us = times_us[index] - times_us[index - 1]
        if step == 1 and 0 < delta_us <= max_step_us:
            ranges[-1].append(index)
            continue
        ranges.append([index])
    return ranges


def _burst_segment_entry(number, indices, frames, times_us):
    """Resumo de um trecho contínuo da rajada para o relatório."""
    first, last = indices[0], indices[-1]
    intervals = [times_us[index + 1] - times_us[index] for index in range(first, last)]
    duration_s = (times_us[last] - times_us[first] + BURST_SAMPLE_PERIOD_US) / 1e6
    return {
        "index": number,
        "first_sequence": frames[first].sequence,
        "last_sequence": frames[last].sequence,
        "count": len(indices),
        "duration_s": duration_s,
        "rate_hz": (1e6 / statistics.median(intervals)) if intervals else None,
        "usable": duration_s >= BURST_MIN_SEGMENT_S,
    }


def analyze_burst(frames, *, control_period_us=5000.0):
    """Resumo, trechos contínuos e bandas espectrais da rajada de 2 kHz.

    A captura é dividida em trechos contínuos por lacuna de sequência ou
    descontinuidade de timestamp (a volta do relógio de 32 bits é desfeita). O
    espectro usa apenas o trecho contínuo mais longo com duração suficiente;
    trechos distintos nunca são concatenados. Contagem e duração da captura
    completa são mantidas mesmo quando nenhum trecho serve para análise.
    """
    frames = list(frames)
    expected_rate_hz = 1e6 / BURST_SAMPLE_PERIOD_US
    control_hz = (1e6 / control_period_us) if control_period_us else None
    if not frames:
        return {"count": 0, "rate_hz": None, "duration_s": 0.0, "sequence_gaps": 0,
                "gap_fraction": 0.0, "expected_rate_hz": expected_rate_hz,
                "segments": [], "spectrum": None, "series": {},
                "control_hz": control_hz,
                "warnings": ["Nenhum quadro de rajada recebido."]}
    times_us = _burst_elapsed_us(frames)
    rate_hz, _median_us = _burst_rate(frames)
    gaps = _burst_sequence_gaps(frames)
    expected = len(frames) + gaps
    duration_s = (times_us[-1] - times_us[0] + BURST_SAMPLE_PERIOD_US) / 1e6
    ranges = _burst_segment_ranges(frames, times_us)
    segments = [_burst_segment_entry(number + 1, indices, frames, times_us)
                for number, indices in enumerate(ranges)]

    warnings = []
    if rate_hz is None:
        warnings.append("Timestamps da rajada sem intervalo positivo; espectro não calculado.")
    elif abs(rate_hz - expected_rate_hz) > 0.1 * expected_rate_hz:
        warnings.append(f"Cadência medida {rate_hz:.0f} Hz difere da esperada "
                        f"{expected_rate_hz:.0f} Hz (2 kHz); confira o firmware gravado.")
    if expected and gaps / expected > 0.01:
        warnings.append(f"Lacunas de sequência na rajada: {gaps} de {expected} quadros (> 1%).")

    usable = [segment for segment in segments if segment["usable"]]
    series, spectrum = {}, None
    if usable:
        selected = max(usable, key=lambda segment: (segment["duration_s"], segment["count"]))
        indices = ranges[selected["index"] - 1]
        spectrum = {
            "segment": selected["index"],
            "first_sequence": selected["first_sequence"],
            "last_sequence": selected["last_sequence"],
            "count": selected["count"],
            "duration_s": selected["duration_s"],
            "rate_hz": selected["rate_hz"] or expected_rate_hz,
        }
        for name, _label, _unit, _scale in BURST_SERIES:
            analyzed = _analyze_series([getattr(frames[index], name) for index in indices],
                                       spectrum["rate_hz"])
            if analyzed is not None:
                series[name] = analyzed
    else:
        warnings.append(f"Nenhum trecho contínuo de {BURST_MIN_SEGMENT_S:g} s; espectro não "
                        "calculado (contagem e duração da captura preservadas).")
    if len(segments) > 1:
        used = (f"espectro no trecho {spectrum['segment']}" if spectrum
                else "nenhum trecho serve para o espectro")
        warnings.append(f"Captura dividida em {len(segments)} trechos contínuos; {used}.")
    return {
        "count": len(frames),
        "rate_hz": rate_hz,
        "duration_s": duration_s,
        "sequence_gaps": gaps,
        "gap_fraction": (gaps / expected) if expected else 0.0,
        "expected_rate_hz": expected_rate_hz,
        "segments": segments,
        "spectrum": spectrum,
        "series": series,
        "control_hz": control_hz,
        "warnings": warnings,
    }


def burst_band_deltas(runs, reference_label):
    """Delta em dB de cada banda em relação à configuração de referência."""
    reference = next((run for run in runs if run["label"] == reference_label), None)
    if reference is None:
        return {}
    deltas = {}
    for run in runs:
        if run is reference:
            continue
        entry = {}
        for series, _label, _unit, _scale in BURST_SERIES:
            reference_bands = _get(reference, "analysis", "series", series, "bands") or {}
            current_bands = _get(run, "analysis", "series", series, "bands") or {}
            entry[series] = {}
            for band in BAND_KEYS:
                reference_value = reference_bands.get(band)
                current_value = current_bands.get(band)
                entry[series][band] = (
                    20.0 * math.log10(current_value / reference_value)
                    if current_value and reference_value and current_value > 0 and reference_value > 0
                    else None
                )
        deltas[run["label"]] = entry
    return deltas


def _raw_burst_capture(port, *, duration_s, baud=DEFAULT_BAUD, open_connection=open_serial):
    """Dispara BURST numa porta exclusiva e devolve os bytes crus da janela.

    A sessão em tempo real decodifica cada quadro e compete com a interface;
    na rajada de 2 kHz ela perde parte dos quadros. A captura exclusiva lê
    blocos grandes e deixa a decodificação para depois. O pacote BURST é
    escrito antes da primeira leitura, então os primeiros quadros ficam no
    buffer do sistema e entram na captura.
    """
    connection = open_connection(port, baud)
    try:
        # Um timeout curto devolve o controle ao Python a cada milissegundo,
        # antes de o buffer do sistema encher durante a rajada de 2 kHz.
        connection.timeout = 0.001
        packet = settings_command(1, "BURST")
        if connection.write(packet) != len(packet):
            raise OSError("O comando BURST não foi transmitido por completo")
        data = bytearray()
        deadline_s = time.monotonic() + duration_s
        while time.monotonic() < deadline_s:
            chunk = connection.read(65536)
            if chunk:
                data.extend(chunk)
        return bytes(data)
    finally:
        connection.close()


def _parse_raw_burst(raw):
    """Decodifica somente os quadros de rajada de uma captura serial crua."""
    decoder = FrameDecoder()
    samples = []
    for kind, payload in decoder.feed(raw):
        if kind != MSG_BURST:
            continue
        sample = parse_burst(payload)
        if sample is not None:
            samples.append(sample)
    return samples


def _capture_burst(session, *, label, settings, speed_rad_s, settle_s, duration_s,
                   synthetic, port, overrides, output_dir):
    """Gira a roda, dispara BURST e captura a janela da rajada.

    Na placa real a janela é lida numa porta exclusiva, em blocos grandes, e
    decodificada depois; a sessão em tempo real não acompanha 2 kHz sem perder
    quadros. A placa sintética usa o caminho em memória com a telemetria de
    ângulos desligada.
    """
    actions = []
    capture = Capture()
    stats_start = session.poll().stats
    if synthetic:
        burst_settings = _set_settings(session, replace(settings, telemetry_enabled=0))
        try:
            actions = _run_scenario(session, "spin", burst_settings, speed_rad_s, 0.5)
            _drain(session, settle_s)
            actions.append(_send(session, "BURST"))
            capture = _capture_window(session, duration_s)
        finally:
            try:
                _set_settings(session, settings)
            except (OSError, RuntimeError, ValueError):
                pass
    else:
        port_name = port or session.port
        if not port_name:
            raise RuntimeError("Porta serial desconhecida; use --port para a captura da rajada")
        try:
            # Mantém a telemetria ligada na captura bruta em porta exclusiva
            # para evitar perda de quadros da rajada no enlace.
            actions = _run_scenario(session, "spin", settings, speed_rad_s, 0.5)
            _drain(session, settle_s)
        finally:
            session.close()
        try:
            raw = _raw_burst_capture(port_name, duration_s=duration_s + 0.2)
        finally:
            try:
                session.start()
                _wait_connected(session)
                _set_settings(session, settings)
                _stop_motor(session)
            except (OSError, RuntimeError, ValueError):
                pass
        samples = _parse_raw_burst(raw)
        capture = Capture(burst=samples)
        actions.append({
            "action": "BURST",
            "status": "enviado",
            "message": "Captura bruta de 2 kHz na porta exclusiva.",
        })
    stats_end = session.poll().stats
    payload = _build_payload(
        label=label, scenario="spin", synthetic=synthetic, port=port,
        duration_s=duration_s, settle_s=settle_s, overrides=overrides,
        settings=settings, actions=actions, capture=capture,
        stats_start=stats_start, stats_end=stats_end, burst=True,
    )
    if output_dir is not None:
        payload["output_dir"] = str(output_dir)
        _write_capture(output_dir, payload, capture)
    _stop_motor(session)
    return payload, capture


def run_burst(session, *, initial_settings, configs, speed_rad_s, settle_s, duration_s,
              synthetic, port, output_dir, reference=None, progress=None):
    """Rajada de 2 kHz por configuração, com análise espectral e deltas em dB."""
    runs, errors = [], []
    for index, config in enumerate(configs):
        label = config["label"]
        overrides = dict(config.get("settings") or {})
        try:
            target = _target_settings(initial_settings, overrides, label)
        except ValueError as error:
            errors.append({"label": label, "error": str(error)})
            continue
        directory = (Path(output_dir) / "burst" / f"{index + 1:02d}_{_slug(label)}"
                     if output_dir is not None else None)
        if progress:
            progress(f"rajada: {label} ({duration_s:g} s)")
        try:
            payload, capture = _capture_burst(
                session, label=label, settings=target, speed_rad_s=speed_rad_s,
                settle_s=settle_s, duration_s=duration_s, synthetic=synthetic,
                port=port, overrides=overrides, output_dir=directory,
            )
        except (OSError, RuntimeError, ValueError) as error:
            errors.append({"label": label, "error": str(error)})
            _stop_motor(session)
            continue
        analysis = analyze_burst(capture.burst, control_period_us=target.control_period_us)
        runs.append({
            "label": label,
            "directory": str(directory) if directory is not None else None,
            "settings": payload["settings"],
            "burst": payload["burst"],
            "analysis": analysis,
            "warnings": payload["warnings"] + analysis["warnings"],
            "actions": payload["actions"],
        })
    labels = [run["label"] for run in runs]
    if reference is None or reference not in labels:
        if reference is not None and runs:
            errors.append({"step": "burst",
                           "error": f"referência {reference!r} não está nas configs medidas; "
                                    f"usando {labels[0]!r}"})
        reference = labels[0] if labels else None
    deltas = burst_band_deltas(runs, reference) if reference else {}
    return {
        "reference": reference,
        "runs": runs,
        "deltas": deltas,
        "errors": errors,
        "directory": str(Path(output_dir) / "burst") if output_dir is not None else None,
    }


# ---------------------------------------------------------------------------
# Relatório
# ---------------------------------------------------------------------------
def _verify_markdown(verify):
    settings = verify.get("settings") or {}
    system = verify.get("system_diagnostic") or {}
    filter_type = settings.get("filter_type")
    filter_label = (f"{'IIR' if filter_type == 0 else 'FIR'} {settings.get('filter_order')}"
                    if filter_type is not None else "—")
    rows = [
        ["Porta", verify.get("port") or "—"],
        ["Telemetria recebida", "sim" if verify.get("telemetry_ok") else "NÃO"],
        ["Último reset", verify.get("reset_reason") or "—"],
        ["Reinícios durante a sessão", verify.get("board_reset_count", "—")],
        ["Heap livre/mínimo (B)",
         f"{system.get('free_heap_bytes', '—')}/{system.get('minimum_heap_bytes', '—')}"],
        ["Stack livre controle/aquisição/serial (B)",
         "/".join(str(system.get(key, "—")) for key in
                  ("control_stack_free_bytes", "acquisition_stack_free_bytes",
                   "bench_stack_free_bytes"))],
        ["control_work atual/máx (µs)",
         f"{system.get('control_work_us', '—')}/{system.get('control_work_max_us', '—')}"],
        ["foc_work atual/máx (µs)",
         f"{system.get('foc_work_us', '—')}/{system.get('foc_work_max_us', '—')}"],
        ["Filtro", filter_label],
        ["Cortes motor/haste (Hz)",
         f"{settings.get('motor_filter_cutoff_hz')}/{settings.get('pendulum_filter_cutoff_hz')}"],
        ["Cortes de velocidade motor/haste (Hz)",
         f"{settings.get('motor_rate_cutoff_hz')}/{settings.get('pendulum_rate_cutoff_hz')}"],
        ["Períodos motor/haste/controle (µs)",
         f"{settings.get('motor_period_us')}/{settings.get('pendulum_period_us')}/"
         f"{settings.get('control_period_us')}"],
        ["Envio de telemetria (ms)", settings.get("telemetry_period_ms")],
        ["Kt (µN·m/A)", settings.get("torque_constant_unm_a")],
    ]
    lines = [_table(["Item", "Valor"], rows), ""]
    if verify.get("warnings"):
        lines += ["Avisos da verificação:", ""]
        lines += [f"- {warning}" for warning in verify["warnings"]]
        lines.append("")
    return lines


def _max_age_ms(metrics):
    ages = _get(metrics, "ages") or {}
    values = [age for age in (_get(ages, "pendulum", "max"), _get(ages, "motor", "max"))
              if age is not None]
    return max(values) if values else None


def _baseline_row(entry):
    metrics = entry.get("metrics") or {}
    angle = _get(metrics, "angle_jitter", "pendulum") or {}
    speed = _get(metrics, "speed_jitter", "wheel_control") or {}
    cadence = _get(entry, "i2c_cadence", "pendulum") or {}
    return [
        entry.get("label"),
        _number(_get(metrics, "telemetry", "effective_rate_hz"), 1),
        _number(_get(metrics, "encoders", "pendulum", "effective_rate_hz"), 1),
        _number(_get(metrics, "encoders", "motor", "effective_rate_hz"), 1),
        _number(_get(metrics, "control", "effective_rate_hz"), 1),
        _number(_get(metrics, "telemetry", "gaps", "missed_estimate"), 0),
        _number(_get(metrics, "encoders", "pendulum", "firmware_missed_periods"), 0),
        _number(_get(metrics, "encoders", "motor", "firmware_missed_periods"), 0),
        _number(_get(metrics, "control", "firmware_missed_periods"), 0),
        _number(_get(angle, "raw", "white_noise_rms") * 1000
                if _get(angle, "raw", "white_noise_rms") is not None else None, 3),
        _number(_get(angle, "filtered", "white_noise_rms") * 1000
                if _get(angle, "filtered", "white_noise_rms") is not None else None, 3),
        _number(_get(angle, "white_noise_rms_db"), 1),
        _number(_get(speed, "std"), 3),
        _number(_max_age_ms(metrics), 2),
        _number(cadence.get("median_repeats"), 2),
    ]


def _baseline_markdown(entries):
    headers = ["Cenário", "Telemetria (Hz)", "Haste (Hz)", "Motor (Hz)", "Controle (Hz)",
               "Lacunas", "Perd. haste", "Perd. motor", "Perd. controle",
               "WN bruto haste (mrad)", "WN filtrado haste (mrad)", "Ganho (dB)",
               "Jitter ω roda (rad/s)", "Idade máx (ms)", "I2C cadência"]
    return [_table(headers, [_baseline_row(entry) for entry in entries]), ""]


def _work_rows(results):
    entries = []
    for entry in results.get("baseline") or []:
        entries.append((entry.get("label"), entry.get("metrics")))
    for run in (results.get("candidates") or {}).get("runs") or []:
        entries.append((run.get("label"), run.get("metrics")))
    for run in (results.get("rates") or {}).get("runs") or []:
        entries.append((f"taxa: {run.get('label')}", run.get("metrics")))
    for run in (results.get("burst") or {}).get("runs") or []:
        entries.append((f"rajada: {run.get('label')}", run.get("metrics")))
    rows = []
    for label, metrics in entries:
        metrics = metrics or {}
        diagnostics = _get(metrics, "diagnostics") or {}
        control_work = diagnostics.get("control_work_us") or {}
        foc_work = diagnostics.get("foc_work_us") or {}
        rows.append([
            label,
            _number(control_work.get("median"), 1),
            _number(diagnostics.get("control_work_max_us"), 0),
            _number(foc_work.get("median"), 1),
            _number(diagnostics.get("foc_work_max_us"), 0),
            _number(_get(metrics, "control", "firmware_missed_periods"), 0),
            _number(diagnostics.get("minimum_heap_bytes"), 0),
            _number(diagnostics.get("minimum_stack_free_bytes"), 0),
        ])
    return rows


def _work_markdown(results):
    headers = ["Configuração", "control_work médio (µs)", "control_work máx (µs)",
               "foc_work médio (µs)", "foc_work máx (µs)", "Perd. controle",
               "Heap mín. (B)", "Stack mín. (B)"]
    return [_table(headers, _work_rows(results)), ""]


def _burst_summary_rows(burst):
    rows = []
    for run in burst.get("runs") or []:
        analysis = run.get("analysis") or {}
        spectrum = analysis.get("spectrum") or {}
        rows.append([
            run.get("label"),
            _number(analysis.get("count"), 0),
            _number(analysis.get("rate_hz"), 1),
            _number(analysis.get("duration_s"), 2),
            _number(analysis.get("control_hz"), 1),
            _number(len(analysis.get("segments") or []), 0),
            _number(spectrum.get("segment"), 0),
            _number(spectrum.get("count"), 0),
            _number(spectrum.get("duration_s"), 2),
            _number(analysis.get("sequence_gaps"), 0),
            _number((analysis.get("gap_fraction") or 0.0) * 100, 2),
        ])
    return rows


def _burst_segment_rows(runs):
    rows = []
    for run in runs:
        spectrum = _get(run, "analysis", "spectrum") or {}
        for segment in _get(run, "analysis", "segments") or []:
            used = spectrum.get("segment") == segment.get("index")
            rows.append([
                run.get("label"),
                segment.get("index"),
                segment.get("first_sequence"),
                segment.get("last_sequence"),
                segment.get("count"),
                _number(segment.get("duration_s"), 2),
                _number(segment.get("rate_hz"), 1),
                "sim" if segment.get("usable") else "não",
                "FFT" if used else "",
            ])
    return rows


def _burst_band_rows(runs, series, scale, digits=3):
    rows = []
    for run in runs:
        bands = _get(run, "analysis", "series", series, "bands") or {}
        rows.append([run.get("label")] + [
            _number(bands.get(band) * scale if bands.get(band) is not None else None, digits)
            for band in BAND_KEYS
        ])
    return rows


def _burst_delta_rows(runs, deltas, series):
    rows = []
    for run in runs:
        entry = (deltas or {}).get(run.get("label"))
        if entry is None:
            continue
        values = entry.get(series) or {}
        rows.append([run.get("label")] + [
            _number(values.get(band), 1) for band in BAND_KEYS
        ])
    return rows


def _burst_markdown(burst):
    if not burst or not burst.get("runs"):
        return ["Sem capturas de rajada.", ""]
    lines = [f"Referência dos deltas: {burst.get('reference') or '—'}.", ""]
    lines += ["### Resumo da rajada", ""]
    lines += [_table(
        ["Configuração", "Quadros", "Taxa (Hz)", "Duração (s)", "Controle (Hz)",
         "Trechos", "Trecho FFT", "Quadros trecho", "Trecho (s)",
         "Lacunas seq.", "Lacunas (%)"], _burst_summary_rows(burst)), ""]
    segment_rows = _burst_segment_rows(burst.get("runs") or [])
    if segment_rows:
        lines += ["### Trechos contínuos da rajada", "",
                  "O espectro usa apenas o trecho contínuo mais longo com duração de pelo "
                  f"menos {BURST_MIN_SEGMENT_S:g} s. Trechos separados por lacuna de sequência "
                  "ou por descontinuidade de timestamp não são concatenados; a volta do "
                  "relógio de 32 bits é desfeita antes da checagem.", ""]
        lines += [_table(["Configuração", "Trecho", "Seq. inicial", "Seq. final", "Quadros",
                          "Duração (s)", "Taxa (Hz)", "Usável", "Espectro"],
                         segment_rows), ""]
    for series, label, unit, scale in BURST_SERIES:
        lines += [f"### Bandas de {label} ({unit})", ""]
        lines += [_table(["Configuração"] + [f"{band} Hz" for band in BAND_KEYS],
                         _burst_band_rows(burst.get("runs") or [], series, scale)), ""]
    deltas = burst.get("deltas") or {}
    if deltas:
        lines += ["### Deltas em dB em relação à referência", "",
                  "Valores negativos indicam redução da banda em relação à referência.", ""]
        for series, label, _unit, _scale in BURST_SERIES:
            if series not in ("current_q_ma", "torque_unm"):
                continue
            lines += [f"{label}:", ""]
            lines += [_table(["Configuração"] + [f"{band} Hz" for band in BAND_KEYS],
                             _burst_delta_rows(burst.get("runs") or [], deltas, series)), ""]
    peaks_lines = []
    for run in burst.get("runs") or []:
        peaks = _get(run, "analysis", "series", "current_q_ma", "peaks") or []
        formatted = ", ".join(f"{frequency:.1f} Hz ({amplitude:.2f} mA)"
                              for frequency, amplitude in peaks)
        peaks_lines.append(f"- {run.get('label')}: {formatted or 'sem picos acima de 20 Hz'}")
    if peaks_lines:
        lines += ["### Picos de Iq", ""] + peaks_lines + [""]
    return lines


def _safety_markdown(results):
    lines = [
        "- Nenhum ajuste foi gravado na NVS: os SET valem até o próximo boot e os "
        "ajustes iniciais são restaurados ao final.",
        "- O motor é desarmado (DISABLE) ao final e em cada troca de configuração.",
        "- Os cenários spin e rajada giram a roda: mantenha a haste presa/segura e o "
        "pivô livre antes de rodar.",
    ]
    if "candidates" in results.get("steps", []) and any(
            run for run in (results.get("candidates") or {}).get("runs") or []):
        lines.append("- Candidatos usam SET (sem SAVE): compare o último conjunto "
                     "aplicado com a GUI ao terminar.")
    if "rates" in results.get("steps", []) and any(
            run for run in (results.get("rates") or {}).get("runs") or []):
        lines.append("- Taxa do LQR: cada taxa é aplicada por SET (sem SAVE) e os "
                     "ajustes iniciais são restaurados ao final.")
    warnings = results.get("warnings") or []
    errors = results.get("errors") or []
    if warnings:
        lines += ["", "Avisos medidos:", ""] + [f"- {warning}" for warning in warnings]
    if errors:
        lines += ["", "Erros:", ""]
        lines += [f"- {error.get('step') or error.get('label') or 'sessão'}: {error.get('error')}"
                  for error in errors]
    return lines + [""]


def build_report_markdown(results):
    """RELATORIO.md da sessão: verificação, baseline, candidatos, rajada e avisos."""
    source = ("placa sintética (sem serial)" if results.get("synthetic")
              else f"placa real ({results.get('port') or 'porta detectada'})")
    lines = [
        "# Sessão de bancada pós-flash",
        "",
        f"- Fonte: {source}",
        f"- Gerado: {results.get('generated_utc')}",
        f"- Passos: {', '.join(results.get('steps') or [])}",
        f"- Saída: {results.get('output_dir') or '—'}",
        "",
        "## 1. Verificação de boot, protocolo e diagnóstico do sistema",
        "",
    ]
    verify = results.get("verify")
    if verify:
        lines += _verify_markdown(verify)
    else:
        lines += ["Passo verify não executado.", ""]
    lines += ["## 2. Baseline (ajustes atuais)", ""]
    baseline = results.get("baseline")
    if baseline:
        lines += _baseline_markdown(baseline)
        lines += [
            "Nota: a taxa efetiva dos encoders é limitada pela cadência da telemetria; "
            "a aquisição real aparece nos contadores de períodos perdidos do firmware. "
            "No modo analógico com período >= 2 ms, a cadência I2C esperada é ~4,00 amostras por leitura "
            "(abaixo de 2 ms, a referência segue a grade de 100 ms).",
            "",
        ]
    else:
        lines += ["Sem capturas de baseline.", ""]
    lines += ["## 3. Candidatos (preset candidatos)", ""]
    candidates = results.get("candidates")
    if candidates and candidates.get("rows"):
        lines += [markdown_tables(candidates["rows"]), ""]
    else:
        lines += ["Sem comparação de candidatos.", ""]
    lines += ["## 4. Rajada de 2 kHz", ""]
    lines += _burst_markdown(results.get("burst"))
    lines += ["## 5. Taxa do LQR", ""]
    lines += _rates_markdown(results.get("rates"))
    lines += ["## 6. Trabalho no alvo e taxas", ""]
    work_rows = _work_rows(results)
    if work_rows:
        lines += _work_markdown(results)
    else:
        lines += ["Sem diagnósticos do sistema nas capturas.", ""]
    lines += ["## 7. Segurança e avisos", ""]
    lines += _safety_markdown(results)
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# Sessão
# ---------------------------------------------------------------------------
def _restore_session(session, settings):
    """Restaura os ajustes iniciais e desarma; nunca grava na NVS."""
    if settings is None or session.state.connection != CONNECTION_CONNECTED:
        return
    try:
        _set_settings(session, settings)
    except (OSError, RuntimeError, ValueError):
        pass
    _stop_motor(session)


def _run_step(name, errors, function, progress=None):
    if progress:
        progress(f"{name}: iniciando")
    try:
        result = function()
    except (OSError, RuntimeError, ValueError) as error:
        errors.append({"step": name, "error": str(error)})
        if progress:
            progress(f"{name}: FALHOU ({error})")
        return None
    if progress:
        progress(f"{name}: concluído")
    return result


def _baseline_checks(entry):
    warnings = []
    settings = entry.get("settings") or {}
    metrics = entry.get("metrics") or {}
    telemetry_period = settings.get("telemetry_period_ms")
    actual = _get(metrics, "telemetry", "effective_rate_hz")
    if telemetry_period and actual is not None:
        expected = 1000.0 / telemetry_period
        if actual < 0.9 * expected:
            warnings.append(f"{entry.get('label')}: telemetria a {actual:.0f} Hz "
                            f"(esperado {expected:.0f} Hz).")
    for name, label in (("pendulum", "haste"), ("motor", "motor")):
        period = settings.get(f"{name}_period_us")
        actual = _get(metrics, "encoders", name, "effective_rate_hz")
        if period and actual is not None:
            expected = 1e6 / period
            if actual < 0.9 * expected:
                warnings.append(f"{entry.get('label')}: aquisição do {label} a {actual:.0f} Hz "
                                f"(esperado {expected:.0f} Hz).")
    missed = (_get(metrics, "encoders", "pendulum", "firmware_missed_periods") or 0)
    if missed:
        warnings.append(f"{entry.get('label')}: {missed} período(s) perdido(s) na haste.")
    cadence = _get(entry, "i2c_cadence", "pendulum")
    if settings.get("read_mode") == "ANALOG" and cadence:
        repeats = cadence.get("median_repeats")
        if repeats is not None and not 3.5 <= repeats <= 4.5:
            warnings.append(f"{entry.get('label')}: cadência I2C da haste {repeats:.2f} "
                            "(esperado ~4,00 no modo analógico com período >= 2 ms; confira a referência I2C).")
    return warnings


def _burst_checks(run):
    warnings = []
    analysis = run.get("analysis") or {}
    if not analysis.get("count"):
        return [f"rajada {run.get('label')}: sem quadros para análise."]
    if analysis.get("count", 0) < 32:
        warnings.append(f"rajada {run.get('label')}: poucos quadros "
                        f"({analysis.get('count')}) para o espectro.")
    rate = analysis.get("rate_hz")
    expected = analysis.get("expected_rate_hz") or 2000.0
    if rate is not None and abs(rate - expected) > 0.1 * expected:
        warnings.append(f"rajada {run.get('label')}: taxa medida {rate:.0f} Hz diferente da "
                        f"esperada {expected:.0f} Hz (2 kHz); confira o firmware gravado.")
    if (analysis.get("gap_fraction") or 0.0) > 0.01:
        warnings.append(f"rajada {run.get('label')}: {analysis['gap_fraction'] * 100:.2f}% "
                        "de lacunas de sequência.")
    if not analysis.get("spectrum"):
        warnings.append(f"rajada {run.get('label')}: espectro não calculado; nenhum trecho "
                        f"contínuo de {BURST_MIN_SEGMENT_S:g} s.")
    duration = analysis.get("duration_s") or 0.0
    if 0 < duration < BURST_DURATION_S * 0.9:
        warnings.append(f"rajada {run.get('label')}: captura de {duration:.2f} s menor que "
                        f"a janela de {BURST_DURATION_S:g} s do firmware.")
    return warnings


def _collect_warnings(results):
    warnings = []
    warnings.extend((results.get("verify") or {}).get("warnings") or [])
    for entry in results.get("baseline") or []:
        warnings.extend(entry.get("warnings") or [])
        warnings.extend(_baseline_checks(entry))
    for run in (results.get("candidates") or {}).get("runs") or []:
        warnings.extend(run.get("warnings") or [])
    for run in (results.get("rates") or {}).get("runs") or []:
        warnings.extend(run.get("warnings") or [])
        warnings.extend(_rates_checks(run))
    for run in (results.get("burst") or {}).get("runs") or []:
        warnings.extend(run.get("warnings") or [])
        warnings.extend(_burst_checks(run))
    unique, seen = [], set()
    for warning in warnings:
        if warning not in seen:
            seen.add(warning)
            unique.append(warning)
    return unique


def run_session(*, port=None, baud=DEFAULT_BAUD, synthetic=False, steps=None,
                output_dir=None, baseline_duration_s=30.0, candidates_duration_s=20.0,
                rates_duration_s=10.0, burst_duration_s=BURST_DURATION_S, settle_s=0.5,
                spin=False, spin_speed_rad_s=20.0, candidates_scenario="idle",
                rates_scenario="idle", candidates_configs="all", rates_configs="all",
                burst_configs="all", burst_reference=None, board=None, progress=None):
    """Executa a sessão completa e devolve o dicionário gravado em results.json."""
    steps = _parse_steps(steps)
    _validate_session_args(baseline_duration_s=baseline_duration_s,
                           candidates_duration_s=candidates_duration_s,
                           rates_duration_s=rates_duration_s,
                           burst_duration_s=burst_duration_s, settle_s=settle_s,
                           spin_speed_rad_s=spin_speed_rad_s)
    if candidates_scenario not in SCENARIOS:
        raise ValueError(f"cenário inválido: {candidates_scenario!r}")
    if rates_scenario not in SCENARIOS:
        raise ValueError(f"cenário inválido: {rates_scenario!r}")
    preset = PRESETS[CANDIDATES_PRESET]
    candidates = _select_configs(preset, candidates_configs, "preset candidatos")
    rates = _select_configs(PRESETS[RATES_PRESET], rates_configs, "preset lqr-rates")
    bursts = _select_configs(preset, burst_configs, "preset candidatos")
    output_dir = Path(output_dir) if output_dir is not None else None
    if output_dir is not None:
        output_dir.mkdir(parents=True, exist_ok=True)
    results = {
        "schema": SCHEMA,
        "synthetic": synthetic,
        "steps": list(steps),
        "generated_utc": _utc_now(),
        "port": "sintetica" if synthetic else port,
        "output_dir": str(output_dir) if output_dir is not None else None,
    }
    session, board = _connect_with_hint(port, baud, synthetic, board)
    initial_settings = None
    errors = []
    try:
        initial_settings = session.state.active_settings
        results["initial_settings"] = asdict(initial_settings)
        if progress:
            progress(f"conectado em {results['port'] or 'porta detectada'}")
        if "verify" in steps:
            results["verify"] = run_verify(session, initial_settings,
                                           port=results["port"], synthetic=synthetic)
            if progress:
                system = results["verify"].get("system_diagnostic") or {}
                progress(f"verify: reset={results['verify'].get('reset_reason')} "
                         f"control_work={system.get('control_work_max_us')}us "
                         f"foc_work={system.get('foc_work_max_us')}us")
        if spin and "baseline" in steps and initial_settings.torque_constant_unm_a <= 0:
            raise RuntimeError("--spin exige torque_constant_unm_a > 0; "
                               "identifique o motor e alinhe antes de rodar")
        if "baseline" in steps:
            results["baseline"] = _run_step(
                "baseline", errors,
                lambda: run_baseline(
                    session, initial_settings=initial_settings,
                    duration_s=baseline_duration_s, settle_s=settle_s,
                    speed_rad_s=spin_speed_rad_s, spin=spin, synthetic=synthetic,
                    port=results["port"], output_dir=output_dir, progress=progress),
                progress)
        if "candidates" in steps and candidates:
            results["candidates"] = _run_step(
                "candidates", errors,
                lambda: run_candidates(
                    session, initial_settings=initial_settings, configs=candidates,
                    scenario=candidates_scenario, duration_s=candidates_duration_s,
                    settle_s=settle_s, speed_rad_s=spin_speed_rad_s,
                    synthetic=synthetic, port=results["port"],
                    output_dir=output_dir, progress=progress),
                progress)
        elif "candidates" in steps:
            results["candidates"] = {"sort_by": "label", "rows": [], "runs": [],
                                     "errors": [], "directory": None}
        if "rates" in steps and rates:
            results["rates"] = _run_step(
                "rates", errors,
                lambda: run_rates(
                    session, initial_settings=initial_settings, configs=rates,
                    scenario=rates_scenario, duration_s=rates_duration_s,
                    settle_s=settle_s, speed_rad_s=spin_speed_rad_s,
                    synthetic=synthetic, port=results["port"],
                    output_dir=output_dir, progress=progress),
                progress)
        elif "rates" in steps:
            results["rates"] = {"scenario": rates_scenario,
                                "duration_s": rates_duration_s,
                                "settle_s": settle_s, "rows": [], "runs": [],
                                "errors": [], "directory": None}
        if "burst" in steps and not bursts:
            results["burst"] = {"reference": None, "runs": [], "deltas": {},
                                "errors": [], "directory": None}
        elif "burst" in steps and initial_settings.torque_constant_unm_a <= 0:
            results["burst"] = {
                "reference": None, "runs": [], "deltas": {}, "directory": None,
                "errors": [{"step": "burst",
                            "error": "a rajada gira a roda e exige "
                                     "torque_constant_unm_a > 0; identifique o motor "
                                     "e alinhe antes de rodar"}],
            }
        elif "burst" in steps:
            results["burst"] = _run_step(
                "burst", errors,
                lambda: run_burst(
                    session, initial_settings=initial_settings, configs=bursts,
                    speed_rad_s=spin_speed_rad_s, settle_s=settle_s,
                    duration_s=burst_duration_s, synthetic=synthetic,
                    port=results["port"], output_dir=output_dir,
                    reference=burst_reference, progress=progress),
                progress)
    finally:
        _restore_session(session, initial_settings)
        session.close()
    for section in ("candidates", "rates", "burst"):
        errors.extend(((results.get(section) or {}).get("errors")) or [])
    results["errors"] = errors
    results["warnings"] = _collect_warnings(results)
    if output_dir is not None:
        (output_dir / "results.json").write_text(
            json.dumps(results, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        if "report" in steps:
            (output_dir / "RELATORIO.md").write_text(
                build_report_markdown(results), encoding="utf-8")
    return results


def _summary(results):
    verify = results.get("verify") or {}
    system = verify.get("system_diagnostic") or {}
    burst = results.get("burst") or {}
    files = {}
    if results.get("output_dir"):
        files["results"] = str(Path(results["output_dir"]) / "results.json")
        if "report" in (results.get("steps") or []):
            files["report"] = str(Path(results["output_dir"]) / "RELATORIO.md")
    return {
        "schema": results.get("schema"),
        "output_dir": results.get("output_dir"),
        "steps": results.get("steps"),
        "verify": {
            "telemetry_ok": verify.get("telemetry_ok"),
            "reset_reason": verify.get("reset_reason"),
            "control_work_us": system.get("control_work_us"),
            "control_work_max_us": system.get("control_work_max_us"),
            "foc_work_us": system.get("foc_work_us"),
            "foc_work_max_us": system.get("foc_work_max_us"),
        } if verify else None,
        "baseline": [entry.get("label") for entry in results.get("baseline") or []],
        "candidates": [run.get("label")
                       for run in (results.get("candidates") or {}).get("runs") or []],
        "rates": [{"label": run.get("label"),
                   "control_period_us": _get(run, "settings", "control_period_us"),
                   "tick_rate_hz": _get(run, "timing", "tick_rate_hz")}
                  for run in (results.get("rates") or {}).get("runs") or []],
        "burst": [{"label": run.get("label"),
                   "frames": _get(run, "analysis", "count"),
                   "rate_hz": _get(run, "analysis", "rate_hz"),
                   "segments": len(_get(run, "analysis", "segments") or []),
                   "spectrum_segment": _get(run, "analysis", "spectrum", "segment")}
                  for run in burst.get("runs") or []],
        "warnings": results.get("warnings") or [],
        "errors": results.get("errors") or [],
        "files": files,
    }


def _add_arguments(parser):
    parser.add_argument("--port", help="Porta serial; sem ela, procura o firmware nas portas USB")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD,
                        help=f"Velocidade serial (padrão: {DEFAULT_BAUD})")
    parser.add_argument("--synthetic", action="store_true",
                        help="Usa a placa sintética; não abre serial")
    parser.add_argument("--steps", default="all",
                        help=f"Passos separados por vírgula ({', '.join(STEPS)}) ou all")
    parser.add_argument("--output", type=Path, help="Pasta da sessão (RELATORIO.md/results.json)")
    parser.add_argument("--baseline-duration", type=float, default=30.0,
                        help="Duração do baseline em segundos")
    parser.add_argument("--candidates-duration", type=float, default=20.0,
                        help="Duração de cada candidato em segundos")
    parser.add_argument("--rates-duration", type=float, default=10.0,
                        help="Duração de cada taxa do LQR em segundos")
    parser.add_argument("--burst-duration", type=float, default=BURST_DURATION_S,
                        help="Duração da captura da rajada em segundos")
    parser.add_argument("--settle", type=float, default=0.5,
                        help="Estabilização descartada antes de cada captura, em segundos")
    parser.add_argument("--spin", action="store_true",
                        help="Acrescenta baseline com a roda girando (exige Kt > 0)")
    parser.add_argument("--spin-speed", type=float, default=20.0,
                        help="Velocidade do spin e da rajada em rad/s")
    parser.add_argument("--candidates-scenario", choices=SCENARIOS, default="idle",
                        help="Cenário dos candidatos")
    parser.add_argument("--candidates-configs", default="all",
                        help="Labels dos candidatos separados por vírgula, ou all")
    parser.add_argument("--rates-scenario", choices=SCENARIOS, default="idle",
                        help="Cenário da comparação de taxa do LQR")
    parser.add_argument("--rates-configs", default="all",
                        help="Labels da taxa do LQR separados por vírgula, ou all")
    parser.add_argument("--burst-configs", default="all",
                        help="Labels da rajada separados por vírgula, ou all")
    parser.add_argument("--burst-reference", default=None,
                        help="Label de referência dos deltas (padrão: a primeira medida)")


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    _add_arguments(parser)
    args = parser.parse_args(argv)
    if args.baud <= 0:
        parser.error("--baud deve ser positivo")
    output = args.output or _default_output()

    def progress(message):
        print(message, file=sys.stderr, flush=True)

    try:
        results = run_session(
            port=args.port, baud=args.baud, synthetic=args.synthetic,
            steps=args.steps, output_dir=output,
            baseline_duration_s=args.baseline_duration,
            candidates_duration_s=args.candidates_duration,
            rates_duration_s=args.rates_duration,
            burst_duration_s=args.burst_duration, settle_s=args.settle,
            spin=args.spin, spin_speed_rad_s=args.spin_speed,
            candidates_scenario=args.candidates_scenario,
            rates_scenario=args.rates_scenario,
            candidates_configs=args.candidates_configs,
            rates_configs=args.rates_configs,
            burst_configs=args.burst_configs, burst_reference=args.burst_reference,
            progress=progress,
        )
    except KeyboardInterrupt:
        parser.exit(1, "Sessão interrompida; o motor foi desarmado.\n")
    except (OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"Falha na sessão: {error}\n")
    print(json.dumps(_summary(results), indent=2, ensure_ascii=False))
    if results.get("output_dir"):
        print(f"relatório: {Path(results['output_dir']) / 'RELATORIO.md'}", file=sys.stderr)
    return results


if __name__ == "__main__":
    main()
