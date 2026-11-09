"""Leitura dos registros da bancada sem abrir serial nem interface.

O CSV antigo guarda apenas telemetria e ângulos. Os registros ricos mantêm
telemetria, estados de controle e ajustes. O schema de entrada é preservado;
este módulo só reconstrói dataclasses e uma ordem de eventos por time_us.
Nenhum arquivo é criado ou alterado.
"""

import csv
from dataclasses import dataclass, field, fields, MISSING
import gzip
import json
from pathlib import Path

from .telemetry import TelemetrySample, valid_sample
from .control import BalanceStatus, ControlStatus
from .settings import BenchSettings


CSV_FORMAT = "csv"
JSON_FORMAT = "json"
JSON_GZ_FORMAT = "json_gz"


@dataclass(frozen=True)
class RecordingEvent:
    """Evento de aquisição ou de estado, ordenado pelo relógio da placa."""

    time_us: int
    kind: str
    value: object
    activation: bool = False


@dataclass(frozen=True)
class Recording:
    path: Path
    format: str
    settings: BenchSettings | None
    telemetry: tuple[TelemetrySample, ...]
    controls: tuple[ControlStatus, ...]
    balances: tuple[BalanceStatus, ...]
    events: tuple[RecordingEvent, ...]
    invalid_frames: int
    selected_trial: int | None = None
    trial_count: int = 1
    settings_present_fields: tuple[str, ...] = ()
    settings_missing_fields: tuple[str, ...] = ()
    warnings: tuple[str, ...] = ()
    metadata: dict[str, object] = field(default_factory=dict)

    @property
    def has_control(self):
        return bool(self.controls)

    @property
    def duration_us(self):
        if not self.events:
            return 0
        return self.events[-1].time_us - self.events[0].time_us


def _bool_value(value):
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() in ("1", "true", "yes", "sim")
    return bool(value)


def _field_defaults(cls):
    return {field.name: (field.default if field.default is not MISSING else None)
            for field in fields(cls)}


REQUIRED_TELEMETRY_FIELDS = (
    "sequence", "sample_sequence", "time_us", "read_mode", "pendulum_time_us",
    "pendulum_angle_rad", "pendulum_valid", "pendulum_error", "pendulum_voltage_mv",
    "motor_time_us", "motor_angle_rad", "motor_valid", "motor_error", "motor_voltage_mv",
    "pendulum_missed_periods", "motor_missed_periods",
)


def _telemetry_from_mapping(mapping):
    if not isinstance(mapping, dict) or "time_us" not in mapping:
        raise ValueError("Telemetria sem time_us")
    values = _field_defaults(TelemetrySample)
    for name in values:
        if name not in mapping or mapping[name] is None:
            if name in REQUIRED_TELEMETRY_FIELDS:
                raise ValueError(f"Telemetria sem campo obrigatório {name}")
            continue
        value = mapping[name]
        if value == "" and name not in REQUIRED_TELEMETRY_FIELDS:
            continue
        if name == "read_mode":
            values[name] = str(value)
        elif name in ("pendulum_valid", "motor_valid", "pendulum_i2c_valid", "motor_i2c_valid"):
            values[name] = _bool_value(value)
        elif name in ("pendulum_raw_angle_rad", "motor_raw_angle_rad",
                      "pendulum_angle_rad", "motor_angle_rad",
                      "pendulum_i2c_angle_rad", "motor_i2c_angle_rad"):
            values[name] = float(value)
        else:
            values[name] = int(value)
    if values["read_mode"] not in ("ANALOG", "I2C"):
        raise ValueError("Modo de leitura inválido no registro")
    return TelemetrySample(**values)


def _control_from_mapping(mapping):
    if not isinstance(mapping, dict) or "time_us" not in mapping:
        raise ValueError("Estado de controle sem time_us")
    defaults = {field.name: 0 for field in fields(ControlStatus)}
    defaults.update({name: int(mapping[name]) for name in defaults if name in mapping})
    return ControlStatus(**defaults)


def _balance_from_mapping(mapping):
    if not isinstance(mapping, dict) or "time_us" not in mapping:
        raise ValueError("Estado de equilíbrio sem time_us")
    defaults = {field.name: 0 for field in fields(BalanceStatus)}
    defaults.update({name: int(mapping[name]) for name in defaults if name in mapping})
    return BalanceStatus(**defaults)


@dataclass(frozen=True)
class _SettingsDetails:
    """Ajustes reconstruídos e os campos que realmente vieram no registro."""

    settings: BenchSettings | None = None
    present_fields: tuple[str, ...] = ()
    missing_fields: tuple[str, ...] = ()


def _settings_from_mapping(mapping):
    if not isinstance(mapping, dict):
        return _SettingsDetails()
    values = {}
    present = []
    for item in fields(BenchSettings):
        name = item.name
        if name not in mapping or mapping[name] is None:
            continue
        present.append(name)
        value = mapping[name]
        if name == "read_mode":
            values[name] = str(value)
        elif name.endswith("_adc_correction_mv"):
            values[name] = tuple(int(entry) for entry in value)
        else:
            values[name] = int(value)
    settings = BenchSettings(**values) if values else None
    missing = tuple(item.name for item in fields(BenchSettings) if item.name not in present)
    return _SettingsDetails(settings, tuple(present), missing if settings is not None else ())


def _settings_from_payload(payload):
    latest = payload.get("latest")
    if isinstance(latest, dict):
        reply = latest.get("SettingsReply")
        if isinstance(reply, dict):
            details = _settings_from_mapping(reply.get("settings"))
            if details.settings is not None:
                return details
    for key in ("settings", "settings_trial", "settings_final", "settings_before"):
        details = _settings_from_mapping(payload.get(key))
        if details.settings is not None:
            return details
    return _SettingsDetails()


def _latest_event(payload, key, constructor, target):
    if target:
        return
    latest = payload.get("latest")
    if isinstance(latest, dict) and isinstance(latest.get(key), dict):
        target.append(constructor(latest[key]))


DATA_KEYS = ("telemetry", "control_states", "control_frames", "balance_frames")


def _has_data(payload):
    return isinstance(payload, dict) and any(
        isinstance(payload.get(key), list) and payload.get(key) for key in DATA_KEYS)


def _items(payload, *keys):
    for key in keys:
        value = payload.get(key)
        if isinstance(value, list) and value:
            return value
    return []


def _select_payload(data, trial=None):
    """Escolhe o trial explícito ou o primeiro com dados; informa a contagem."""
    if not isinstance(data, dict):
        raise ValueError("Registro JSON deve ser um objeto")
    trials = data.get("trials")
    if not isinstance(trials, list):
        if trial is not None and (type(trial) is not int or trial != 0):
            raise ValueError(f"trial {trial!r} inválido; o registro tem 1 trial")
        return data, None, 1
    count = len(trials)
    if count == 0:
        raise ValueError("Registro JSON sem trials")
    if trial is None and _has_data(data):
        # Compatibilidade: um registro que já tem séries no topo não precisa
        # escolher trial para ser lido.
        return data, None, count
    if trial is not None:
        if type(trial) is not int or not 0 <= trial < count:
            raise ValueError(f"trial {trial!r} inválido; o registro tem {count} trial(s)")
        selected = trials[trial]
        if not isinstance(selected, dict):
            raise ValueError(f"trial {trial} inválido; não é um objeto JSON")
        return selected, trial, count
    for index, candidate in enumerate(trials):
        if _has_data(candidate):
            return candidate, index, count
    for index, candidate in enumerate(trials):
        if isinstance(candidate, dict) and _settings_from_payload(candidate).settings is not None:
            return candidate, index, count
    raise ValueError(f"Nenhum trial com dados; o registro tem {count} trial(s)")


RECORDING_DATA_KEYS = frozenset((
    "telemetry", "control_states", "control_frames", "bridge_states",
    "balance_frames", "trials", "latest", "activation_sample",
))


def _payload_metadata(payload):
    return {key: value for key, value in payload.items()
            if key not in RECORDING_DATA_KEYS}


def _metadata(root, selected, trial_index):
    """Copia os metadados do JSON raiz; o trial selecionado não os substitui."""
    metadata = _payload_metadata(root)
    if selected is not root:
        metadata["trial_index"] = trial_index
        timestamp = selected.get("timestamp_utc")
        if isinstance(timestamp, str):
            metadata["trial_timestamp_utc"] = timestamp
        trial_metadata = {key: value for key, value in _payload_metadata(selected).items()
                          if key != "timestamp_utc"}
        metadata["trial_metadata"] = trial_metadata
    return metadata


def _build_recording(path, format_name, payload, selected_trial, trial_count,
                     settings_details, metadata):
    telemetry = [_telemetry_from_mapping(item) for item in _items(payload, "telemetry")]
    controls = [_control_from_mapping(item)
                for item in _items(payload, "control_states", "control_frames")]
    balances = [_balance_from_mapping(item) for item in _items(payload, "balance_frames")]
    for name, series in (("telemetria", telemetry), ("controle", controls),
                         ("equilíbrio", balances)):
        if any(current.time_us < previous.time_us
               for previous, current in zip(series, series[1:])):
            # As séries JSON não guardam uma sequência comum de recepção.
            # Ordená-las após um boot apagaria o recuo do relógio e poderia
            # combinar controles e medições de partidas diferentes.
            raise ValueError(
                f"Registro JSON com reinício do relógio em {name}; selecione um trial "
                "sem reinício. A ordem entre partidas não pode ser reconstruída."
            )
    activation_sample = None
    activation = payload.get("activation_sample")
    if isinstance(activation, dict):
        activation_sample = _telemetry_from_mapping(activation)
        telemetry.append(activation_sample)
    _latest_event(payload, "TelemetrySample", _telemetry_from_mapping, telemetry)
    _latest_event(payload, "ControlStatus", _control_from_mapping, controls)
    _latest_event(payload, "BalanceStatus", _balance_from_mapping, balances)

    events = ([RecordingEvent(item.time_us, "telemetry", item)
               for item in telemetry if item is not activation_sample]
              + ([RecordingEvent(activation_sample.time_us, "telemetry", activation_sample,
                                 activation=True)] if activation_sample is not None else [])
              + [RecordingEvent(item.time_us, "control", item) for item in controls]
              + [RecordingEvent(item.time_us, "balance", item) for item in balances])
    events.sort(key=lambda event: event.time_us)

    warnings = []
    if settings_details.settings is None:
        warnings.append("Registro sem ajustes confirmados; valores de ajuste não foram medidos.")
    elif settings_details.missing_fields:
        warnings.append("Ajustes incompletos: campos ausentes usam valores padrão, não medidos: "
                        + ", ".join(settings_details.missing_fields))
    if selected_trial is not None and trial_count > 1:
        warnings.append(f"Trial {selected_trial} selecionado entre {trial_count} trials.")

    return Recording(
        path=path,
        format=format_name,
        settings=settings_details.settings,
        telemetry=tuple(telemetry),
        controls=tuple(controls),
        balances=tuple(balances),
        events=tuple(events),
        invalid_frames=sum(not valid_sample(item) for item in telemetry),
        selected_trial=selected_trial,
        trial_count=trial_count,
        settings_present_fields=settings_details.present_fields,
        settings_missing_fields=settings_details.missing_fields,
        warnings=tuple(warnings),
        metadata=metadata,
    )


def _read_json(path):
    with path.open("rb") as stream:
        compressed = stream.read(2) == b"\x1f\x8b"
    opener = gzip.open if compressed else open
    try:
        with opener(path, "rt", encoding="utf-8") as stream:
            return json.load(stream), JSON_GZ_FORMAT if compressed else JSON_FORMAT
    except (json.JSONDecodeError, UnicodeDecodeError, EOFError, OSError) as error:
        raise ValueError(f"Registro JSON inválido ou truncado: {error}") from error


def _load_csv(path):
    telemetry = []
    try:
        with path.open("r", newline="", encoding="utf-8") as stream:
            reader = csv.DictReader(stream)
            if reader.fieldnames is None or "time_us" not in reader.fieldnames:
                raise ValueError("CSV sem coluna time_us")
            for row in reader:
                if not any(value for value in row.values() if value is not None):
                    continue
                telemetry.append(_telemetry_from_mapping(row))
    except (csv.Error, KeyError, TypeError, ValueError) as error:
        if isinstance(error, ValueError) and str(error).startswith("CSV sem"):
            raise
        raise ValueError(f"CSV inválido: {error}") from error
    events = tuple(RecordingEvent(item.time_us, "telemetry", item) for item in telemetry)
    return Recording(
        path=path,
        format=CSV_FORMAT,
        settings=None,
        telemetry=tuple(telemetry),
        controls=(),
        balances=(),
        events=events,
        invalid_frames=sum(not valid_sample(item) for item in telemetry),
    )


def load_recording(path, trial=None):
    """Carrega CSV, JSON ou JSON.GZ existentes sem executar comandos.

    Em registros com vários trials, o argumento trial escolhe explicitamente o
    índice; sem ele, usa o primeiro trial com dados. O índice selecionado e a
    contagem ficam em Recording, junto dos campos de ajuste realmente presentes.
    """
    path = Path(path)
    if path.suffix.lower() == ".csv":
        if trial is not None:
            raise ValueError("Seleção de trial só existe em registros JSON")
        return _load_csv(path)
    if path.name.lower().endswith((".json", ".json.gz")):
        payload, format_name = _read_json(path)
        selected, trial_index, trial_count = _select_payload(payload, trial)
        details = _settings_from_payload(selected)
        metadata = _metadata(payload, selected, trial_index)
        return _build_recording(path, format_name, selected, trial_index, trial_count,
                                details, metadata)
    raise ValueError("Extensão de registro não suportada")
