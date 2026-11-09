"""Métricas de jitter, ruído e taxa de amostragem das capturas da bancada.

As funções são puras: recebem amostras e quadros já recebidos pela sessão e
devolvem dicionários prontos para JSON. Nenhuma abre serial ou interface.
Os intervalos usam o timestamp de cada encoder, não o instante do quadro de
telemetria: o envio pode repetir a mesma aquisição quando é mais rápido que o
período do sensor. O ruído de alta frequência é estimado pelas diferenças
sucessivas (RMS da diferença dividido por √2), que não depende do movimento.
"""

import math
from statistics import mean, median, pstdev

from .telemetry import valid_sample


TAU = math.tau
GAP_FACTOR = 1.5
# O firmware publica estado do controle e identificação a 20 Hz (src/main.cpp),
# independente de control_period_us; a cadência do laço vem dos contadores.
CONTROL_TELEMETRY_PERIOD_US = 50_000
DEFAULT_SORT_KEY = "pendulum_filtered_mrad"
CONFIGURATION_COLUMNS = (
    ("label", "Configuração", None),
    ("control_period_us", "Controle (us)", "int"),
    ("motor_period_us", "Motor (us)", "int"),
    ("pendulum_period_us", "Haste (us)", "int"),
    ("telemetry_period_ms", "Envio (ms)", "int"),
    ("filter", "Filtro", None),
    ("motor_cutoff_hz", "Corte motor (Hz)", "int"),
    ("pendulum_cutoff_hz", "Corte haste (Hz)", "int"),
    ("motor_rate_cutoff_hz", "Corte ω motor (Hz)", "int"),
    ("pendulum_rate_cutoff_hz", "Corte ω haste (Hz)", "int"),
    ("telemetry_rate_hz", "Taxa telemetria (Hz)", "rate"),
    ("telemetry_missed", "Lacunas telemetria", "int"),
    ("pendulum_rate_hz", "Taxa haste (Hz)", "rate"),
    ("motor_rate_hz", "Taxa motor (Hz)", "rate"),
    ("control_rate_hz", "Taxa controle (Hz)", "rate"),
    ("pendulum_missed", "Períodos perdidos haste", "int"),
    ("motor_missed", "Períodos perdidos motor", "int"),
    ("control_missed", "Períodos perdidos controle", "int"),
    ("max_age_ms", "Idade máxima (ms)", "small"),
    ("dropped_samples", "Descartes no PC", "int"),
)
NOISE_COLUMNS = (
    ("label", "Configuração", None),
    ("pendulum_raw_mrad", "Ruído bruto haste (mrad)", "small"),
    ("pendulum_filtered_mrad", "Ruído filtrado haste (mrad)", "small"),
    ("pendulum_gain_db", "Ganho filtro haste (dB)", "db"),
    ("motor_raw_mrad", "Ruído bruto motor (mrad)", "small"),
    ("motor_filtered_mrad", "Ruído filtrado motor (mrad)", "small"),
    ("motor_gain_db", "Ganho filtro motor (dB)", "db"),
    ("wheel_speed_std", "Jitter ω roda (rad/s)", "small"),
    ("pendulum_speed_std", "Jitter ω haste (rad/s)", "small"),
    ("current_q_std_ma", "Ruído Iq (mA)", "small"),
    ("voltage_q_std_mv", "Ruído Vq (mV)", "small"),
)
COMPARISON_COLUMNS = CONFIGURATION_COLUMNS + tuple(
    column for column in NOISE_COLUMNS if column[0] != "label")


def percentile(values, fraction):
    """Percentil por posto mais próximo; None para uma série vazia."""
    if not values:
        return None
    ordered = sorted(values)
    index = min(len(ordered) - 1, max(0, int((len(ordered) - 1) * fraction)))
    return ordered[index]


def series_stats(values):
    """Estatísticas básicas de uma série; ignora None e valores não finitos."""
    clean = [float(value) for value in values if value is not None and math.isfinite(value)]
    if not clean:
        return {"count": 0, "mean": None, "std": None, "rms": None, "p2p": None,
                "min": None, "max": None, "median": None}
    average = mean(clean)
    return {
        "count": len(clean),
        "mean": average,
        "std": pstdev(clean),
        "rms": math.sqrt(sum(value * value for value in clean) / len(clean)),
        "p2p": max(clean) - min(clean),
        "min": min(clean),
        "max": max(clean),
        "median": median(clean),
    }


def noise_metrics(values):
    """Ruído de uma série e estimativa de ruído branco pelas diferenças."""
    clean = [float(value) for value in values if value is not None and math.isfinite(value)]
    result = series_stats(clean)
    if len(clean) < 2:
        result.update({"diff_rms": None, "white_noise_rms": None, "diff_p2p": None,
                       "autocorr_lag1": None})
        return result
    differences = [after - before for before, after in zip(clean, clean[1:])]
    diff_rms = math.sqrt(mean(difference * difference for difference in differences))
    result["diff_rms"] = diff_rms
    # Para ruído branco, E[(x[n] - x[n-1])²] = 2σ²; a divisão remove o fator 2.
    result["white_noise_rms"] = diff_rms / math.sqrt(2)
    result["diff_p2p"] = max(differences) - min(differences)
    centered = [value - result["mean"] for value in clean]
    denominator = sum(value * value for value in centered)
    result["autocorr_lag1"] = (
        sum(first * second for first, second in zip(centered, centered[1:])) / denominator
        if len(clean) >= 3 and denominator else None
    )
    # Autocorrelação das diferenças: ruído branco fica perto de -0,5 e um
    # sinal suavizado pelo filtro fica positivo.
    centered_differences = [value - mean(differences) for value in differences]
    difference_denominator = sum(value * value for value in centered_differences)
    result["diff_autocorr_lag1"] = (
        sum(first * second for first, second in zip(centered_differences,
                                                    centered_differences[1:]))
        / difference_denominator
        if len(centered_differences) >= 3 and difference_denominator else None
    )
    return result


def wrapped_difference(after, before):
    """Diferença angular no intervalo (-π, π], sem salto na passagem por 0/2π."""
    return (after - before + math.pi) % TAU - math.pi


def unwrap_angles(values):
    """Desenrola uma série de ângulos mantendo o primeiro valor."""
    unwrapped = []
    for value in values:
        if not unwrapped:
            unwrapped.append(value)
        else:
            unwrapped.append(unwrapped[-1] + wrapped_difference(value, unwrapped[-1]))
    return unwrapped


def rate_from_angles(times_us, angles):
    """Velocidade angular em rad/s entre aquisições consecutivas."""
    rates = []
    for index in range(1, len(times_us)):
        interval_us = times_us[index] - times_us[index - 1]
        if interval_us <= 0:
            continue
        rates.append(wrapped_difference(angles[index], angles[index - 1]) / (interval_us / 1e6))
    return rates


def interval_metrics(times_us, expected_period_us=None):
    """Cadência e lacunas de uma série de timestamps em microssegundos."""
    times = [int(value) for value in times_us]
    result = {
        "count": len(times),
        "duration_s": 0.0,
        "effective_rate_hz": None,
        "nominal_rate_hz": None,
        "interval_us": series_stats([]),
        "resets": 0,
        "gaps": {"count": 0, "max_us": 0, "missed_estimate": None if expected_period_us else 0},
    }
    if len(times) < 2:
        return result
    intervals = [after - before for before, after in zip(times, times[1:])]
    positive = [interval for interval in intervals if interval > 0]
    duration_s = (times[-1] - times[0]) / 1e6
    result.update({
        "duration_s": duration_s,
        "effective_rate_hz": (len(positive) / duration_s) if duration_s > 0 else None,
        "nominal_rate_hz": (1e6 / median(positive)) if positive else None,
        "interval_us": series_stats(positive),
        "resets": sum(1 for interval in intervals if interval <= 0),
    })
    result["interval_us"]["p95"] = percentile(positive, .95)
    if expected_period_us:
        gaps = [interval for interval in positive if interval > expected_period_us * GAP_FACTOR]
        result["gaps"] = {
            "count": len(gaps),
            "max_us": max(gaps) if gaps else 0,
            "missed_estimate": sum(max(0, round(interval / expected_period_us) - 1)
                                   for interval in gaps),
        }
    return result


def angle_pairs(samples, name):
    """Séries bruta e filtrada de um encoder, uma entrada por timestamp."""
    seen, times, raw, filtered = set(), [], [], []
    for sample in samples:
        if not getattr(sample, f"{name}_valid"):
            continue
        stamp = getattr(sample, f"{name}_time_us")
        if stamp in seen:
            continue
        raw_value = getattr(sample, f"{name}_raw_angle_rad")
        if raw_value is None:
            continue
        seen.add(stamp)
        times.append(stamp)
        raw.append(raw_value)
        filtered.append(getattr(sample, f"{name}_angle_rad"))
    return times, raw, filtered


def angle_jitter(samples, name):
    """Jitter do ângulo bruto e filtrado de um encoder e a diferença entre eles."""
    times, raw, filtered = angle_pairs(samples, name)
    raw_noise = noise_metrics(unwrap_angles(raw))
    filtered_noise = noise_metrics(unwrap_angles(filtered))
    differences = [wrapped_difference(after, before) for before, after in zip(raw, filtered)]
    result = {
        "samples": len(raw),
        "first_time_us": times[0] if times else None,
        "raw": raw_noise,
        "filtered": filtered_noise,
        "difference": series_stats(differences),
    }
    for key in ("std", "white_noise_rms"):
        raw_value = raw_noise[key]
        filtered_value = filtered_noise[key]
        if raw_value is None or filtered_value is None:
            continue
        result[f"{key}_reduction"] = (1 - filtered_value / raw_value) if raw_value else None
        result[f"{key}_ratio"] = (raw_value / filtered_value) if filtered_value else None
        result[f"{key}_db"] = (
            20 * math.log10(raw_value / filtered_value) if raw_value and filtered_value else None
        )
    return result


def encoder_metrics(samples, name, settings):
    """Cadência de aquisição de um encoder e contador de períodos perdidos."""
    seen, times, missed, duplicates = set(), [], [], 0
    for sample in samples:
        stamp = getattr(sample, f"{name}_time_us")
        if stamp in seen:
            duplicates += 1
            continue
        seen.add(stamp)
        times.append(stamp)
        missed.append(getattr(sample, f"{name}_missed_periods"))
    expected = getattr(settings, f"{name}_period_us") if settings is not None else None
    result = interval_metrics(times, expected)
    result["duplicates"] = duplicates
    result["firmware_missed_periods"] = (
        (missed[-1] - missed[0]) & 0xFFFFFFFF if len(missed) > 1 else 0
    )
    return result


def control_metrics(controls, settings):
    """Cadência dos quadros de controle e contadores de timing do firmware."""
    controls = tuple(controls)
    result = interval_metrics([control.time_us for control in controls],
                              CONTROL_TELEMETRY_PERIOD_US)
    result["publish_period_us"] = CONTROL_TELEMETRY_PERIOD_US
    result["configured_period_us"] = settings.control_period_us if settings is not None else None
    result["firmware_missed_periods"] = (
        (controls[-1].missed_periods - controls[0].missed_periods) & 0xFFFFFFFF
        if len(controls) > 1 else 0
    )
    result["enabled_fraction"] = (
        sum(1 for control in controls if control.enabled) / len(controls) if controls else None
    )
    result["fault_frames"] = sum(1 for control in controls if control.fault)
    return result


def speed_jitter(samples, controls):
    """Jitter da velocidade estimada (quadros de controle) e derivada dos encoders."""
    controls = tuple(controls)
    pendulum_times, _, pendulum_filtered = angle_pairs(samples, "pendulum")
    motor_times, _, motor_filtered = angle_pairs(samples, "motor")
    return {
        "wheel_control": noise_metrics([control.wheel_speed_urad_s / 1e6 for control in controls]),
        "pendulum_control": noise_metrics(
            [control.pendulum_speed_urad_s / 1e6 for control in controls]
        ),
        "wheel_encoder": noise_metrics(rate_from_angles(motor_times, motor_filtered)),
        "pendulum_encoder": noise_metrics(rate_from_angles(pendulum_times, pendulum_filtered)),
    }


def driver_noise(controls, motor_drives, motor_diagnostics):
    """Ruído das correntes e tensões do driver nos diagnósticos disponíveis."""
    controls = tuple(controls)
    motor_drives = tuple(motor_drives)
    motor_diagnostics = tuple(motor_diagnostics)
    return {
        "current_d_ma": noise_metrics([control.current_d_ma for control in controls]),
        "current_q_ma": noise_metrics([control.current_q_ma for control in controls]),
        "target_current_ma": series_stats([control.target_current_ma for control in controls]),
        "voltage_d_mv": noise_metrics([drive.voltage_d_mv for drive in motor_drives]),
        "voltage_q_mv": noise_metrics([drive.voltage_q_mv for drive in motor_drives]),
        "phase_currents_ma": {
            phase: noise_metrics([getattr(diagnostic, f"phase_{phase}_ua") / 1000
                                  for diagnostic in motor_diagnostics])
            for phase in ("a", "b", "c")
        },
    }


def age_metrics(samples, settings):
    """Idade das amostras informada pela placa e quantas passam do limite."""
    timeout_ms = settings.sample_timeout_us / 1000 if settings is not None else None
    result = {}
    for name in ("pendulum", "motor"):
        ages = [getattr(sample, f"{name}_age_ms") for sample in samples]
        stats = series_stats(ages)
        stats["stale_samples"] = (
            sum(1 for age in ages if age > timeout_ms) if timeout_ms is not None else None
        )
        result[name] = stats
    result["sample_timeout_ms"] = timeout_ms
    return result


def _counter_delta(start, end, name):
    if start is None or end is None:
        return None
    return getattr(end, name) - getattr(start, name)


def summarize_capture(samples, controls=(), motor_drives=(), motor_diagnostics=(),
                      current_senses=(), system_diagnostics=(), settings=None,
                      stats_start=None, stats_end=None, dropped_samples=0):
    """Resume uma janela de captura em métricas prontas para JSON."""
    samples = tuple(samples)
    controls = tuple(controls)
    frame_times = [sample.time_us for sample in samples]
    telemetry = interval_metrics(
        frame_times, settings.telemetry_period_ms * 1000 if settings is not None else None
    )
    telemetry["missing_frames"] = _counter_delta(stats_start, stats_end, "missing_frames")
    telemetry["restarts"] = _counter_delta(stats_start, stats_end, "restarts")
    return {
        "window": {
            "frames": len(samples),
            "first_time_us": frame_times[0] if frame_times else None,
            "last_time_us": frame_times[-1] if frame_times else None,
            "duration_s": ((frame_times[-1] - frame_times[0]) / 1e6
                           if len(frame_times) > 1 else 0.0),
            "invalid_samples": sum(1 for sample in samples if not valid_sample(sample)),
        },
        "telemetry": telemetry,
        "encoders": {
            "pendulum": encoder_metrics(samples, "pendulum", settings),
            "motor": encoder_metrics(samples, "motor", settings),
        },
        "control": control_metrics(controls, settings),
        "angle_jitter": {
            "pendulum": angle_jitter(samples, "pendulum"),
            "motor": angle_jitter(samples, "motor"),
        },
        "speed_jitter": speed_jitter(samples, controls),
        "driver_noise": driver_noise(controls, motor_drives, motor_diagnostics),
        "ages": age_metrics(samples, settings),
        "presentation": {
            "dropped_samples": int(dropped_samples),
            "missing_frames": telemetry["missing_frames"],
            "restarts": telemetry["restarts"],
        },
        "diagnostics": {
            "motor_drive_frames": len(motor_drives),
            "motor_diagnostic_frames": len(motor_diagnostics),
            "current_sense_frames": len(current_senses),
            "system_diagnostic_frames": len(system_diagnostics),
            # Indicadores de timing já publicados pelo firmware.
            "motor_sample_age_us": series_stats(
                [diagnostic.sample_age_us for diagnostic in motor_diagnostics]),
            "motor_sample_interval_us": series_stats(
                [diagnostic.sample_interval_us for diagnostic in motor_diagnostics]),
            "motor_control_interval_us": series_stats(
                [diagnostic.control_interval_us for diagnostic in motor_diagnostics]),
            "motor_fault_frames": sum(1 for diagnostic in motor_diagnostics if diagnostic.fault),
            "minimum_heap_bytes": min(
                (diagnostic.minimum_heap_bytes for diagnostic in system_diagnostics),
                default=None),
            "minimum_stack_free_bytes": min(
                (min(diagnostic.control_stack_free_bytes,
                     diagnostic.acquisition_stack_free_bytes,
                     diagnostic.bench_stack_free_bytes)
                 for diagnostic in system_diagnostics),
                default=None),
            # Duração do trabalho no alvo (publicada no diagnóstico do sistema).
            "control_work_us": series_stats(
                [diagnostic.control_work_us for diagnostic in system_diagnostics]),
            "control_work_max_us": max(
                (diagnostic.control_work_max_us for diagnostic in system_diagnostics),
                default=None),
            "foc_work_us": series_stats(
                [diagnostic.foc_work_us for diagnostic in system_diagnostics]),
            "foc_work_max_us": max(
                (diagnostic.foc_work_max_us for diagnostic in system_diagnostics),
                default=None),
        },
    }


def _get(mapping, *path, default=None):
    current = mapping
    for key in path:
        if not isinstance(current, dict):
            return default
        current = current.get(key)
        if current is None:
            return default
    return current


def _scaled(value, factor):
    return None if value is None else value * factor


def comparison_row(result):
    """Achata o resultado de uma captura nas colunas da tabela comparativa."""
    settings = result.get("settings") or {}
    metrics = result.get("metrics") or {}
    angle = metrics.get("angle_jitter") or {}
    speed = metrics.get("speed_jitter") or {}
    driver = metrics.get("driver_noise") or {}
    encoders = metrics.get("encoders") or {}
    telemetry = metrics.get("telemetry") or {}
    control = metrics.get("control") or {}
    ages = metrics.get("ages") or {}
    presentation = metrics.get("presentation") or {}
    filter_type = settings.get("filter_type")
    filter_order = settings.get("filter_order")
    filter_label = None
    if filter_type is not None and filter_order is not None:
        filter_label = f"{'IIR' if filter_type == 0 else 'FIR'} {filter_order}"
    pendulum_age = _get(ages, "pendulum", "max")
    motor_age = _get(ages, "motor", "max")
    known_ages = [age for age in (pendulum_age, motor_age) if age is not None]
    return {
        "label": result.get("label"),
        "control_period_us": settings.get("control_period_us"),
        "motor_period_us": settings.get("motor_period_us"),
        "pendulum_period_us": settings.get("pendulum_period_us"),
        "telemetry_period_ms": settings.get("telemetry_period_ms"),
        "filter": filter_label,
        "motor_cutoff_hz": settings.get("motor_filter_cutoff_hz"),
        "pendulum_cutoff_hz": settings.get("pendulum_filter_cutoff_hz"),
        "motor_rate_cutoff_hz": settings.get("motor_rate_cutoff_hz"),
        "pendulum_rate_cutoff_hz": settings.get("pendulum_rate_cutoff_hz"),
        "telemetry_rate_hz": telemetry.get("effective_rate_hz"),
        "telemetry_missed": _get(telemetry, "gaps", "missed_estimate"),
        "pendulum_rate_hz": _get(encoders, "pendulum", "effective_rate_hz"),
        "motor_rate_hz": _get(encoders, "motor", "effective_rate_hz"),
        "control_rate_hz": control.get("effective_rate_hz"),
        "pendulum_raw_mrad": _scaled(_get(angle, "pendulum", "raw", "white_noise_rms"), 1000),
        "pendulum_filtered_mrad": _scaled(
            _get(angle, "pendulum", "filtered", "white_noise_rms"), 1000),
        "pendulum_gain_db": _get(angle, "pendulum", "white_noise_rms_db"),
        "motor_raw_mrad": _scaled(_get(angle, "motor", "raw", "white_noise_rms"), 1000),
        "motor_filtered_mrad": _scaled(
            _get(angle, "motor", "filtered", "white_noise_rms"), 1000),
        "motor_gain_db": _get(angle, "motor", "white_noise_rms_db"),
        "wheel_speed_std": _get(speed, "wheel_control", "std"),
        "pendulum_speed_std": _get(speed, "pendulum_control", "std"),
        "current_q_std_ma": _get(driver, "current_q_ma", "std"),
        "voltage_q_std_mv": _get(driver, "voltage_q_mv", "std"),
        "pendulum_missed": _get(encoders, "pendulum", "firmware_missed_periods"),
        "motor_missed": _get(encoders, "motor", "firmware_missed_periods"),
        "control_missed": control.get("firmware_missed_periods"),
        "max_age_ms": max(known_ages) if known_ages else None,
        "dropped_samples": presentation.get("dropped_samples"),
    }


def sort_rows(rows, key, descending=False):
    """Ordena as linhas pela coluna indicada; valores ausentes vão para o fim."""
    present = [row for row in rows if row.get(key) is not None]
    missing = [row for row in rows if row.get(key) is None]
    return sorted(present, key=lambda row: row[key], reverse=descending) + missing


def comparison_table(results, sort_by=None, descending=False):
    """Linhas achatadas e ordenadas de uma comparação de configurações."""
    key = sort_by or DEFAULT_SORT_KEY
    rows = sort_rows([comparison_row(result) for result in results], key, descending)
    return {
        "sort_by": key,
        "descending": descending,
        "columns": [column for column, _title, _format in COMPARISON_COLUMNS],
        "rows": rows,
    }


def format_cell(value, spec):
    if value is None:
        return "—"
    if spec == "int":
        return str(int(value))
    if spec == "rate":
        return f"{value:.1f}"
    if spec == "db":
        return f"{value:.1f}"
    if spec == "small":
        return f"{value:.3f}"
    if isinstance(value, float):
        return f"{value:.3f}"
    return str(value)


def markdown_table(rows, columns=COMPARISON_COLUMNS):
    """Tabela Markdown com as colunas da comparação."""
    header = "| " + " | ".join(title for _key, title, _format in columns) + " |"
    separator = "| " + " | ".join("---" for _column in columns) + " |"
    lines = [header, separator]
    for row in rows:
        cells = [format_cell(row.get(key), spec) for key, _title, spec in columns]
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines)


def markdown_tables(rows):
    """Relatório em duas tabelas legíveis: configuração/amostragem e ruído/jitter."""
    return "\n\n".join((
        "### Configuração e amostragem\n\n" + markdown_table(rows, CONFIGURATION_COLUMNS),
        "### Ruído e jitter\n\n" + markdown_table(rows, NOISE_COLUMNS),
    ))
