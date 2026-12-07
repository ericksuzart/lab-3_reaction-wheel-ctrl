"""Montagem das curvas exibidas nos gráficos, sem dependência de Dear PyGui.

A GUI escolhe somente as séries visíveis. Assim, seis curvas não são
reconstruídas quando o operador oculta parte delas. O histórico continua sendo
o mesmo deque da janela; esta rotina apenas o percorre.

A haste é exibida em radianos centrados em zero, sem o degrau de uma volta
inteira. O motor é exibido em velocidade angular (rad/s): a curva filtrada usa
a velocidade estimada que o controle publica em ControlStatus quando há quadros
na janela e deriva do ângulo filtrado quando não há; as curvas bruta e I2C
derivam a velocidade dos ângulos do encoder.
"""

import math

from .angle_math import angle_difference, wrap_signed


CURVE_SOURCES = ("filtered", "raw", "i2c")
CURVE_NAMES = ("pendulum", "motor")


def _source_fields(name, source):
    """Campos de tempo, ângulo e validade usados por cada série."""
    if source == "i2c":
        return f"{name}_i2c_time_us", f"{name}_i2c_angle_rad", f"{name}_i2c_valid", True
    if source == "raw":
        return f"{name}_time_us", f"{name}_raw_angle_rad", f"{name}_valid", False
    if source == "filtered":
        return f"{name}_time_us", f"{name}_angle_rad", f"{name}_valid", False
    raise ValueError("Fonte de curva desconhecida: " + source)


def _check_name(name):
    """Aceita apenas os nomes usados nos campos da telemetria."""
    if name not in CURVE_NAMES:
        raise ValueError("Nome de curva desconhecido: " + name)


def curve_data(history, name, source="filtered"):
    """Quebra a curva em falhas, mudanças de modo e passagens por uma volta.

    O ângulo da haste entra na série em (−π, π], então a passagem por 0/2π não
    aparece como um degrau. O salto de meia volta é medido depois da
    normalização; se fosse medido no ângulo bruto, a passagem por ±π viraria
    uma reta falsa.
    """
    time_field, angle_field, valid_field, skip_zero_time = _source_fields(name, source)
    times, angles = [], []
    previous_time_us = None
    previous_angle_rad = None
    previous_mode = None
    for point in history:
        time_us = getattr(point, time_field)
        if skip_zero_time and time_us == 0:
            continue
        if time_us == previous_time_us and point.read_mode == previous_mode:
            continue
        angle_rad = getattr(point, angle_field)
        valid = getattr(point, valid_field) and angle_rad is not None
        if valid and name == "pendulum":
            angle_rad = wrap_signed(angle_rad)
        if previous_mode is not None and (
            point.read_mode != previous_mode
            or (previous_angle_rad is not None and valid
                and abs(angle_rad - previous_angle_rad) > math.pi)
        ):
            times.append(time_us / 1e6)
            angles.append(math.nan)
        times.append(time_us / 1e6)
        angles.append(angle_rad if valid else math.nan)
        previous_time_us = time_us
        previous_angle_rad = angle_rad if valid else None
        previous_mode = point.read_mode
    return [times, angles]


def speed_data(history, name, source="filtered"):
    """Velocidade angular da roda em rad/s, derivada do ângulo do encoder.

    A diferença angular usa o menor arco, então a leitura enrolada em 0/2π não
    produz pico. Amostras inválidas, trocas de modo e a primeira amostra de
    cada trecho entram como NaN, para o gráfico não ligar o que não foi medido.
    """
    _check_name(name)
    time_field, angle_field, valid_field, skip_zero_time = _source_fields(name, source)
    times, speeds = [], []
    previous_time_us = None
    previous_mode = None
    last_valid_time_us = None
    last_valid_angle_rad = None
    for point in history:
        time_us = getattr(point, time_field)
        if skip_zero_time and time_us == 0:
            continue
        if time_us == previous_time_us and point.read_mode == previous_mode:
            continue
        angle_rad = getattr(point, angle_field)
        valid = (getattr(point, valid_field) and angle_rad is not None
                 and math.isfinite(angle_rad))
        if previous_mode is not None and point.read_mode != previous_mode:
            # Modos diferentes não são comparáveis: quebra e recomeça a série.
            times.append(time_us / 1e6)
            speeds.append(math.nan)
            last_valid_time_us, last_valid_angle_rad = None, None
        if not valid:
            times.append(time_us / 1e6)
            speeds.append(math.nan)
        elif last_valid_angle_rad is None:
            times.append(time_us / 1e6)
            speeds.append(math.nan)
            last_valid_time_us, last_valid_angle_rad = time_us, angle_rad
        else:
            delta_time_s = (time_us - last_valid_time_us) / 1e6
            times.append(time_us / 1e6)
            if delta_time_s > 0:
                delta_angle_rad = angle_difference(angle_rad, last_valid_angle_rad)
                speeds.append(delta_angle_rad / delta_time_s)
            else:
                # Relógio fora de ordem: a diferença não é uma velocidade confiável.
                speeds.append(math.nan)
            last_valid_time_us, last_valid_angle_rad = time_us, angle_rad
        previous_time_us = time_us
        previous_mode = point.read_mode
    return [times, speeds]


def control_speed_data(control_history):
    """Velocidade filtrada da roda que o controlador usa, publicada a 20 Hz.

    Usa a velocidade estimada e filtrada no cutoff de rate publicada em
    ControlStatus, exibindo no gráfico o sinal que fecha a malha sem a
    quantização da derivada da posição.
    """
    times = []
    speeds = []
    for status in control_history:
        times.append(status.time_us / 1e6)
        speeds.append(status.wheel_speed_urad_s / 1e6)
    return [times, speeds]


def curves_data(history, names=CURVE_NAMES, sources=CURVE_SOURCES, control_history=()):
    """Monta somente as séries pedidas.

    A haste usa o ângulo centrado em zero; a velocidade filtrada do motor usa
    o ControlStatus quando há quadros disponíveis e, na ausência deles, deriva
    do ângulo filtrado (como as demais fontes derivam de seus ângulos). O
    retorno usa a chave (encoder, fonte). A janela passa apenas as fontes
    visíveis; esconder uma curva evita percorrer o histórico por ela.
    """
    curves = {}
    for name in names:
        if name == "pendulum":
            extract = curve_data
        elif name == "motor":
            extract = speed_data
        else:
            raise ValueError("Nome de curva desconhecido: " + name)
        for source in sources:
            if name == "motor" and source == "filtered" and control_history:
                curves[(name, source)] = control_speed_data(control_history)
                continue
            # A extração valida a fonte antes de percorrer o histórico.
            curves[(name, source)] = extract(history, name, source)
    return curves
