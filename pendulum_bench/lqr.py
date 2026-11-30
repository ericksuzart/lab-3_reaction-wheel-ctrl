"""Síntese LQR discreta para o estado [ângulo, velocidade da haste, da roda]."""

import argparse
import json
import math
from pathlib import Path

from .model import ActuatorModel, PlantModel


# Curso mínimo para aceitar dois extremos distintos. O curso real é medido, não
# presumido: os batentes podem ficar a menos de 180° um do outro.
MIN_STROKE_RAD = math.radians(5)


def calibrate_stops(readings, zero_mdeg=0, reverse=0):
    """Mede o centro e os dois batentes, sem supor um curso de 180°.

    Leituras são pares (timestamp_us, ângulo ajustado em rad), preferencialmente
    da referência I2C. O percurso é desenrolado antes da média para tratar 0/2π.
    Exige permanência de 1 s em cada batente. O zero vai para o ponto médio dos
    extremos medidos e os batentes devolvidos ficam no referencial desse zero.
    """
    positions = []
    previous_time_us = None
    previous_angle_rad = None
    position_rad = 0.0
    for time_us, angle_rad in readings:
        if not math.isfinite(angle_rad) or not 0 <= angle_rad < math.tau or time_us <= 0:
            raise ValueError("Leitura inválida durante a medição dos batentes")
        if time_us == previous_time_us:
            continue
        if previous_time_us is None:
            position_rad = angle_rad
        else:
            dt_s = (time_us - previous_time_us) / 1e6
            difference_rad = math.remainder(angle_rad - previous_angle_rad, math.tau)
            if not 0 < dt_s <= 0.15:
                raise ValueError("A captura contém reinício ou lacuna; repita a medição")
            if abs(difference_rad) > 6 * dt_s + 0.005:
                raise ValueError("Movimento muito rápido ou salto no encoder; mova a haste lentamente")
            position_rad += difference_rad
        positions.append((time_us, position_rad))
        previous_time_us, previous_angle_rad = time_us, angle_rad
    if len(positions) < 20:
        raise ValueError("Amostras insuficientes para medir os dois batentes")
    lower = min(value for _, value in positions)
    upper = max(value for _, value in positions)
    if upper - lower < MIN_STROKE_RAD:
        raise ValueError("Sem dois extremos distintos; percorra o curso até os dois batentes")
    endpoints = []
    for endpoint in (lower, upper):
        started_us = None
        dwell_us = 0
        values = []
        for time_us, value in positions:
            if abs(value - endpoint) <= math.radians(0.5):
                if started_us is None:
                    started_us = time_us
                dwell_us = max(dwell_us, time_us - started_us)
                values.append(value)
            else:
                started_us = None
        if dwell_us < 1000000:
            raise ValueError("Permaneça pelo menos 1 s em cada batente antes de concluir")
        endpoints.append(sum(values) / len(values))
    center_rad = sum(endpoints) / 2
    direction = -1 if reverse else 1
    stroke_mdeg = round(math.degrees(endpoints[1] - endpoints[0]) * 1000)
    return {
        "pendulum_zero_mdeg": round(zero_mdeg + direction * math.degrees(center_rad) * 1000) % 360000,
        "stroke_mdeg": stroke_mdeg,
        "stop_lower_mdeg": -round(stroke_mdeg / 2),
        "stop_upper_mdeg": round(stroke_mdeg / 2),
    }


def _multiply(left, right):
    return [[sum(a * b for a, b in zip(row, column)) for column in zip(*right)]
            for row in left]


def _transpose(matrix):
    return [list(column) for column in zip(*matrix)]


def _validate_model(a, b):
    if (len(a) != 3 or any(len(row) != 3 for row in a) or len(b) != 3
            or any(not math.isfinite(value) for row in a for value in row)
            or any(not math.isfinite(value) for value in b)):
        raise ValueError("O modelo exige A 3×3 e B com três valores finitos")


def _check_stability(a, b, gains, p):
    # A identidade de Lyapunov deve resultar em matriz positiva definida,
    # inclusive depois de arredondar os ganhos para a resolução do protocolo.
    closed = [[a[i][j] - b[i] * gains[j] for j in range(3)] for i in range(3)]
    decay = _multiply(_transpose(closed), _multiply(p, closed))
    decay = [[p[i][j] - decay[i][j] for j in range(3)] for i in range(3)]
    for matrix in (p, decay):
        cholesky = [[0.0] * 3 for _ in range(3)]
        for i in range(3):
            for j in range(i + 1):
                value = matrix[i][j] - sum(cholesky[i][k] * cholesky[j][k] for k in range(j))
                if i == j:
                    if not math.isfinite(value) or value <= 0:
                        raise ValueError("O ganho calculado não certificou estabilidade discreta")
                    cholesky[i][j] = math.sqrt(value)
                else:
                    cholesky[i][j] = value / cholesky[j][j]


def discretize(a, b, period_s):
    """Retenção de ordem zero: exponencial da matriz aumentada, sem inversão de A."""
    _validate_model(a, b)
    if not math.isfinite(period_s) or not 0 < period_s <= 0.1:
        raise ValueError("Período deve estar entre zero e 0,1 s")
    matrix = [[value * period_s for value in (*row, input_value)]
              for row, input_value in zip(a, b)] + [[0.0] * 4]
    norm = max(sum(abs(value) for value in row) for row in matrix)
    squarings = max(0, math.ceil(math.log2(norm / 0.5))) if norm else 0
    if squarings > 30:
        raise ValueError("Modelo fora da escala numérica admitida")
    matrix = [[value / 2**squarings for value in row] for row in matrix]
    result = [[float(i == j) for j in range(4)] for i in range(4)]
    term = [row[:] for row in result]
    for order in range(1, 40):
        term = [[value / order for value in row] for row in _multiply(term, matrix)]
        result = [[value + increment for value, increment in zip(row, delta)]
                  for row, delta in zip(result, term)]
        if max(abs(value) for row in term for value in row) < 1e-16:
            break
    for _ in range(squarings):
        result = _multiply(result, result)
    if any(not math.isfinite(value) for row in result for value in row):
        raise ValueError("Discretização excedeu a escala numérica")
    return [row[:3] for row in result[:3]], [row[3] for row in result[:3]]


def solve_lqr(a, b, state_weights, torque_weight):
    """Resolve a Riccati discreta por iteração; devolve K e P para u = −Kx.

    Q é diagonal. Os pesos devem considerar rad, rad/s e N·m, sem reutilizar
    ganhos de um modelo cuja entrada seja tensão. Modelo não estabilizável
    ou sem convergência é rejeitado, sem produzir ganhos parciais.
    """
    _validate_model(a, b)
    if (len(state_weights) != 3
            or any(not math.isfinite(value) or value <= 0 for value in state_weights)
            or not math.isfinite(torque_weight) or torque_weight <= 0):
        raise ValueError("Os três pesos de estado e o peso de torque devem ser positivos")
    p = [[state_weights[i] if i == j else 0.0 for j in range(3)] for i in range(3)]
    # O número de iterações cresce com a taxa de controle: a 1 kHz são ~14 mil
    # e a 4 kHz (250 us) ~42 mil com os pesos validados. O limite cobre 4 kHz
    # com folga; 2 kHz (~27 mil) também converge.
    for _ in range(60000):
        pa = _multiply(p, a)
        pb = [sum(value * input_value for value, input_value in zip(row, b)) for row in p]
        denominator = torque_weight + sum(x * y for x, y in zip(b, pb))
        if not math.isfinite(denominator) or denominator <= 0:
            raise ValueError("Riccati perdeu a condição positiva")
        numerator = [sum(b[i] * pa[i][j] for i in range(3)) for j in range(3)]
        next_p = _multiply(_transpose(a), pa)
        for i in range(3):
            for j in range(3):
                next_p[i][j] += (state_weights[i] if i == j else 0.0)
                next_p[i][j] -= numerator[i] * numerator[j] / denominator
        # P é simétrica. Corrigir o erro de arredondamento em cada iteração
        # evita amplificar uma componente antissimétrica no modo instável.
        for i in range(3):
            for j in range(i):
                next_p[i][j] = next_p[j][i] = (next_p[i][j] + next_p[j][i]) / 2
        if any(not math.isfinite(value) for row in next_p for value in row):
            raise ValueError("Riccati divergiu; verifique o modelo e a controlabilidade")
        error = max(abs(next_p[i][j] - p[i][j]) for i in range(3) for j in range(3))
        scale = max(1.0, max(abs(value) for row in next_p for value in row))
        p = next_p
        if error <= 1e-12 * scale:
            # Recalcular com P convergido, não com o penúltimo iterado.
            pa = _multiply(p, a)
            denominator = torque_weight + sum(b[i] * p[i][j] * b[j]
                                               for i in range(3) for j in range(3))
            gains = [sum(b[i] * pa[i][j] for i in range(3)) / denominator for j in range(3)]
            _check_stability(a, b, gains, p)
            return gains, p
    raise ValueError("Riccati não convergiu; verifique modelo, período e pesos")


def design_settings(model):
    """Calcula os inteiros enviados à placa; não aplica nem salva ajustes."""
    period_us = model["control_period_us"]
    if type(period_us) is not int or not 250 <= period_us <= 100000:
        raise ValueError("control_period_us deve estar entre 250 e 100000")
    a, b = discretize(model["a"], model["b"], period_us / 1e6)
    gains, p = solve_lqr(a, b, model["state_weights"], model["torque_weight"])
    values = [round(value * 1e6) for value in gains]
    if any(abs(value) > 100000000 for value in values) or not any(values):
        raise ValueError("Ganhos calculados fora da resolução/faixa admitida pelo firmware")
    _check_stability(a, b, [value / 1e6 for value in values], p)
    return dict(zip(("control_period_us", "lqr_angle_gain_micro",
                     "lqr_pendulum_rate_gain_micro", "lqr_wheel_rate_gain_micro"),
                    (period_us, *values)))


def _least_squares(rows, targets):
    """QR com reortogonalização; evita elevar o condicionamento ao quadrado."""
    count = len(rows[0]) if rows else 0
    if not count or len(rows) < count * 4 or len(rows) != len(targets):
        raise ValueError("Amostras insuficientes para identificar o modelo")
    if (any(len(row) != count or any(not math.isfinite(value) for value in row) for row in rows)
            or any(not math.isfinite(value) for value in targets)):
        raise ValueError("Dados não finitos na identificação")
    scales = [math.sqrt(sum(row[j] ** 2 for row in rows)) for j in range(count)]
    if any(value == 0 for value in scales):
        raise ValueError("Excitação insuficiente para separar os parâmetros")
    q, r = [], [[0.0] * count for _ in range(count)]
    for j in range(count):
        column = [row[j] / scales[j] for row in rows]
        for _ in range(2):
            for i, basis in enumerate(q):
                projection = sum(x * y for x, y in zip(basis, column))
                r[i][j] += projection
                column = [x - projection * y for x, y in zip(column, basis)]
        r[j][j] = math.sqrt(sum(value * value for value in column))
        if r[j][j] < 1e-5:
            raise ValueError("Movimento insuficiente para separar gravidade, torque e velocidade")
        q.append([value / r[j][j] for value in column])
    projected = [sum(x * y for x, y in zip(basis, targets)) for basis in q]
    scaled = [0.0] * count
    for j in reversed(range(count)):
        scaled[j] = (projected[j] - sum(r[j][k] * scaled[k] for k in range(j + 1, count))) / r[j][j]
    coefficients = [value / scale for value, scale in zip(scaled, scales)]
    rmse = math.sqrt(sum((target - sum(x * y for x, y in zip(row, coefficients))) ** 2
                         for row, target in zip(rows, targets)) / len(rows))
    return coefficients, rmse


def _unwrap_readings(readings):
    result = []
    previous_angle = None
    position = 0.0
    for time_s, angle_rad in readings:
        if not math.isfinite(time_s) or not math.isfinite(angle_rad):
            raise ValueError("Leitura inválida durante a identificação")
        if result and time_s == result[-1][0]:
            continue
        if result and not 0 < time_s - result[-1][0] <= 0.05:
            raise ValueError("Lacuna ou reinício durante a identificação")
        position = (angle_rad if previous_angle is None else
                    position + math.remainder(angle_rad - previous_angle, math.tau))
        result.append((time_s, position))
        previous_angle = angle_rad
    if len(result) < 40:
        raise ValueError("Amostras insuficientes na identificação")
    return result


def _torque_integral(time_s, start_s, pulses):
    """Convolução exata do torque por patamares com (t − s)."""
    total = 0.0
    for index, (pulse_s, torque_nm) in enumerate(pulses):
        lower = max(start_s, pulse_s)
        upper = min(time_s, pulses[index + 1][0] if index + 1 < len(pulses) else time_s)
        if upper > lower:
            total += torque_nm * ((time_s - lower) ** 2 - (time_s - upper) ** 2) / 2
    return total


def identify_wheel(readings, pulses):
    """Identifica inércia e atrito viscoso com a haste apoiada no batente."""
    data = _unwrap_readings(readings)
    start_s, initial_angle = data[0]
    span = max(value for _, value in data) - min(value for _, value in data)
    if data[-1][0] - start_s < 1 or span < 0.5:
        raise ValueError("A roda não se moveu o suficiente para medir a inércia")
    rows, targets = [], []
    integral = 0.0
    previous_s, previous_angle = start_s, initial_angle
    for time_s, angle in data:
        integral += ((previous_angle + angle) / 2 - initial_angle) * (time_s - previous_s)
        rows.append([1, time_s - start_s, _torque_integral(time_s, start_s, pulses), integral,
                     (time_s - start_s)**2 / 2])
        targets.append(angle)
        previous_s, previous_angle = time_s, angle
    coefficients, rmse = _least_squares(rows, targets)
    inverse_inertia, rate_coefficient, bias_acceleration = coefficients[2:]
    if not 10 < inverse_inertia < 1e6 or not -100 < rate_coefficient <= 0:
        raise ValueError("Inércia ou atrito da roda inconsistentes; confira a resposta do motor")
    if rmse > max(0.01, span * 0.03):
        raise ValueError("A resposta da roda não corresponde ao torque aplicado")
    bias_nm = bias_acceleration / inverse_inertia
    excitation = max(abs(torque) for _, torque in pulses)
    if abs(bias_nm) > excitation * .3:
        raise ValueError("Torque residual excessivo; confira os offsets de corrente")
    return {"inertia_kg_m2": 1 / inverse_inertia,
            "damping_nm_s": -rate_coefficient / inverse_inertia,
            "bias_torque_nm": bias_nm, "angle_rmse_rad": rmse}


def identify_pendulum(readings, pulses, wheel, settings, held_angle_rad):
    """Identifica gravidade e reação ao torque em uma soltura com pulsos curtos.

    Integra a dinâmica duas vezes e ajusta posição. Não deriva duas vezes os
    degraus de quantização do AS5600. As amostras seguintes aos pulsos medem a
    queda livre e separam o torque da gravidade.
    """
    data = _unwrap_readings(readings)
    start_s = data[0][0]
    relative = [(t, math.remainder(angle - held_angle_rad, math.tau)) for t, angle in data]
    span = max(value for _, value in relative) - min(value for _, value in relative)
    if span < math.radians(30) or data[-1][0] - start_s < 0.25:
        raise ValueError("Queda livre insuficiente para identificar a haste")
    rows, targets = [], []
    velocity = [0.0, 0.0]
    position = [0.0, 0.0]
    previous_s, previous_angle = relative[0]
    for time_s, angle in relative:
        dt_s = time_s - previous_s
        for j, function in enumerate((math.sin, math.cos)):
            before, after = function(previous_angle), function(angle)
            position[j] += velocity[j] * dt_s + dt_s**2 * (before / 3 + after / 6)
            velocity[j] += (before + after) * dt_s / 2
        rows.append([1, time_s - start_s, *position, _torque_integral(time_s, start_s, pulses)])
        targets.append(angle)
        previous_s, previous_angle = time_s, angle
    coefficients, rmse = _least_squares(rows, targets)
    sine, cosine, torque_coefficient = coefficients[2:]
    if not 5 < sine < 500 or not 10 < abs(torque_coefficient) < 10000:
        raise ValueError("Modelo da haste inconsistente; solte sem empurrar")
    equilibrium = math.atan2(-cosine, sine)
    if abs(equilibrium) > math.radians(12) or rmse > math.radians(0.5):
        raise ValueError("A soltura não identificou um equilíbrio próximo da vertical")
    inverse_inertia = abs(torque_coefficient)
    direction = -math.copysign(1, torque_coefficient)
    gravity = math.hypot(sine, cosine)
    damping = wheel["damping_nm_s"]
    plant = PlantModel.from_measurements(
        pendulum_inertia_kg_m2=1 / inverse_inertia,
        wheel_inertia_kg_m2=wheel["inertia_kg_m2"],
        gravity_torque_nm=gravity / inverse_inertia,
        wheel_damping_nm_s=damping,
        direction=int(direction),
        equilibrium_offset_rad=equilibrium,
    )
    zero_mdeg = round(settings.pendulum_zero_mdeg + (-1 if settings.pendulum_reverse else 1)
                      * math.degrees(held_angle_rad + equilibrium) * 1000) % 360000
    torque_nm = min(settings.torque_limit_unm / 1e6,
                    settings.torque_constant_unm_a / 1e6 * settings.motor_voltage_limit_mv /
                    settings.motor_resistance_mohm)
    if torque_nm <= 0:
        raise ValueError("Kt, resistência e limite de tensão são necessários para calcular o LQR")
    wheel_scale = min(20, settings.wheel_limit_mrad_s / 4000)
    model = {
        "a": plant.matrix_a,
        "b": plant.matrix_b,
        "control_period_us": settings.control_period_us,
        "state_weights": [1 / math.radians(5)**2, 1, 1 / wheel_scale**2],
        "torque_weight": 1 / torque_nm**2,
        # O zero ajustado é o referencial deste modelo: o gêmeo confere se o
        # registro comparado usa o mesmo zero. Mantém-se também a chave antiga.
        "geometric_zero_mdeg": zero_mdeg,
        "pendulum_zero_mdeg": zero_mdeg,
        "pendulum_inertia_kg_m2": plant.pendulum_inertia_kg_m2,
        "wheel_inertia_kg_m2": plant.wheel_inertia_kg_m2,
        "gravity_torque_nm": plant.gravity_torque_nm,
        "angle_rmse_rad": rmse,
    }
    return model


def _simulate_feedback(model, settings, gains, initial_deg):
    """Modelo não linear com amostragem, filtro, ruído ADC e limites de tensão.

    A planta e o envelope vêm de PlantModel/ActuatorModel, as mesmas equações
    usadas pelo gêmeo digital. A simulação não modela atrito do pivô, Coulomb
    nem dinâmica L/R; os limites de torque, corrente e tensão são explícitos.
    O estimador de velocidade replica o firmware: ângulo contínuo, regressão
    linear em janela de ~6 ms (3–12 ms) e passa-baixas dos cortes configurados.
    """
    plant = PlantModel.from_mapping(model)
    actuator = ActuatorModel.from_settings(settings)
    # O passo da simulação não pode ser maior que o período de controle; acima
    # de 1 kHz o LQR atualiza mais de uma vez por passo se dt ficar em 1 ms.
    dt_s = min(.001, settings.control_period_us / 1e6)
    steps = max(1, round(6.0 / dt_s))
    perturbation_step = round(2.5 / dt_s)
    analysis_start = round(4.0 / dt_s)
    theta, rate, wheel, wheel_angle = math.radians(initial_deg), 0.0, 0.0, 0.0
    measured = [theta, 0.0]
    previous_raw = measured[:]
    filtered = measured[:]
    last_filtered = measured[:]
    last_unwrapped = measured[:]
    windows = [[], []]
    speeds = [0.0, 0.0]
    torque = 0.0
    noise_state = 12345
    periods = [settings.pendulum_period_us / 1e6, settings.motor_period_us / 1e6]
    cuts = [settings.pendulum_filter_cutoff_hz, settings.motor_filter_cutoff_hz]
    rate_cuts = [settings.pendulum_rate_cutoff_hz, settings.motor_rate_cutoff_hz]
    next_sample = [0.0, 0.0]
    next_control = 0.0
    angles, torques, wheel_rates = [], [], []
    saturated = 0
    limit = actuator.current_torque_limit_nm
    for step in range(steps):
        t = step * dt_s
        for index, value in enumerate((theta, wheel_angle)):
            if t + 1e-9 < next_sample[index]:
                continue
            period = periods[index]
            next_sample[index] += period
            if settings.read_mode == 'ANALOG':
                noise_state = (1664525 * noise_state + 1013904223) & 0xffffffff
                # Cerca de 0,20° RMS antes do filtro; não supõe ADC ideal.
                value += ((noise_state / 0xffffffff) - .5) * math.radians(.20) * math.sqrt(12)
            raw = round(value * 4096 / math.tau) * math.tau / 4096
            if settings.read_mode == 'ANALOG' and settings.filter_type != 2:
                # Butterworth de primeira ordem, como LowPassFilter no firmware.
                k = math.tan(math.pi * cuts[index] * period)
                filtered[index] = k / (1 + k) * (raw + previous_raw[index]) + (1 - k) / (1 + k) * filtered[index]
            else:
                # Modo I2C ou filtro desligado (FilterType NONE): sem filtragem.
                filtered[index] = raw
            previous_raw[index] = raw
            # Ângulo contínuo, como o Controller faz com angle_difference.
            last_unwrapped[index] += math.remainder(filtered[index] - last_filtered[index],
                                                    math.tau)
            last_filtered[index] = filtered[index]
            window = windows[index]
            window.append((t, last_unwrapped[index]))
            target_span = min(max(6.0 * period, .003), .012)
            while len(window) > 3 and window[-1][0] - window[0][0] > target_span:
                window.pop(0)
            if len(window) >= 2:
                newest = window[-1][0]
                mean_time = sum(point[0] - newest for point in window) / len(window)
                mean_angle = sum(point[1] for point in window) / len(window)
                denominator = sum(((point[0] - newest) - mean_time) ** 2
                                  for point in window)
                slope = (sum(((point[0] - newest) - mean_time) * (point[1] - mean_angle)
                             for point in window) / denominator) if denominator else 0.0
                if not math.isfinite(slope) or abs(slope) > 2000.0:
                    return None
                weight = period / (period + 1 / (math.tau * rate_cuts[index]))
                speeds[index] += weight * (slope - speeds[index])
            measured[index] = filtered[index]
        if t + 1e-9 >= next_control:
            next_control += settings.control_period_us / 1e6
            requested = -(gains[0] * measured[0] + gains[1] * speeds[0] + gains[2] * speeds[1])
            torque = max(-limit, min(limit, requested))
        delivered = actuator.limit_torque(torque, wheel)
        if step == perturbation_step:
            rate += .3 if initial_deg >= 0 else -.3
        acceleration, wheel_acceleration = plant.accelerations(theta, rate, wheel, delivered)
        theta += rate * dt_s
        rate += acceleration * dt_s
        wheel_angle += wheel * dt_s
        wheel += wheel_acceleration * dt_s
        if abs(theta) > math.radians(12) or abs(wheel) > settings.wheel_limit_mrad_s / 1000:
            return None
        if step >= analysis_start:
            angles.append(theta)
            torques.append(torque)
            wheel_rates.append(wheel)
            saturated += abs(delivered - torque) > .001
    def rms(values):
        return math.sqrt(sum(value * value for value in values) / len(values))
    angle_rms_deg = math.degrees(rms(angles))
    if angle_rms_deg > .5:
        return None
    return {'angle_rms_deg': angle_rms_deg, 'torque_rms_nm': rms(torques),
            'wheel_rms_rad_s': rms(wheel_rates), 'saturation_fraction': saturated / len(angles)}


def tune_analog_lqr(model, settings):
    """Avalia pesos LQR com o atraso do caminho analógico antes do ensaio físico.

    Cada avanço avalia um candidato com a ponte desligada. A calibração serial
    atende cancelamento e recepção entre candidatos; não cria outra thread.
    O modelo avalia IIR de primeira ordem e os cortes de velocidade separados.
    """
    if settings.read_mode != 'ANALOG' or settings.filter_type != 0 or settings.filter_order != 1:
        raise ValueError('A sintonia analógica exige IIR de primeira ordem')
    best = None
    candidates = [(rate_weight, torque_weight) for rate_weight in (.25, .5, 1)
                  for torque_weight in (1, 4, 9)]
    for index, (rate_weight, torque_weight) in enumerate(candidates):
        candidate = dict(model, state_weights=[model['state_weights'][0], rate_weight,
                                              model['state_weights'][2]],
                         torque_weight=model['torque_weight'] * torque_weight)
        result = design_settings(candidate)
        gains = [result[name] / 1e6 for name in ('lqr_angle_gain_micro', 'lqr_pendulum_rate_gain_micro',
                                               'lqr_wheel_rate_gain_micro')]
        metrics = [_simulate_feedback(model, settings, gains, angle) for angle in (-5, -2, 2, 5)]
        if all(value is not None for value in metrics):
            score = sum(value['angle_rms_deg'] ** 2 + .1 * (value['torque_rms_nm'] / .075) ** 2
                        + .001 * value['wheel_rms_rad_s'] ** 2 + value['saturation_fraction'] for value in metrics)
            if best is None or score < best['score']:
                best = {'score': score, 'settings': result, 'state_weights': candidate['state_weights'],
                        'torque_weight': candidate['torque_weight'], 'simulation': metrics}
        yield {'progress': (index + 1) / len(candidates), 'best': best}
    if best is None:
        # O modelo identificado explica a recusa: sem estes números não dá para
        # saber se a falha veio da roda, da haste ou dos limites do ensaio.
        raise ValueError(
            'Nenhum ganho estabilizou o modelo com o atraso e os limites analógicos '
            f'(I roda {model["wheel_inertia_kg_m2"]:.3e} kg·m², '
            f'I haste {model["pendulum_inertia_kg_m2"]:.3e} kg·m², '
            f'G {model["gravity_torque_nm"]:.1f} N·m, '
            f'rmse {model["angle_rmse_rad"]:.3f} rad)')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path, help="JSON com A/B contínuos em torque, período e pesos Q/R")
    args = parser.parse_args()
    try:
        print(json.dumps(design_settings(json.loads(args.model.read_text())), indent=2))
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.exit(1, f"Modelo LQR inválido: {error}\n")


if __name__ == "__main__":
    main()
