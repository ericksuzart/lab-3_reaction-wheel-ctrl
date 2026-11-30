"""Calibração da curva ADC e do desvio contra a referência I2C."""

from bisect import bisect_left, bisect_right
import math


class EncoderCalibration:
    """Usa médias em setores de 10° para não dar peso extra a uma posição parada."""

    def __init__(self, name, settings, near_center=False):
        self.name = name
        self.settings = settings
        self.bins = {}
        self.previous = None
        self.samples = 0
        self.warning = False
        self.correction_mv = (0,) * 31
        self.travel_rad = 0.0
        self.minimum_travel_rad = 0.0
        self.maximum_travel_rad = 0.0
        self.near_center = near_center
        self.validation = None
        self.direction_counts = {}
        if near_center and name != "pendulum":
            raise ValueError("A calibração local é exclusiva da haste")

    def add(self, sample):
        name = self.name
        if (sample.read_mode != "ANALOG" or not getattr(sample, f"{name}_valid")
                or not getattr(sample, f"{name}_i2c_valid")):
            self.previous = None
            return
        time_us = getattr(sample, f"{name}_i2c_time_us")
        direction = -1 if getattr(self.settings, f"{name}_reverse") else 1
        zero_rad = getattr(self.settings, f"{name}_zero_mdeg") * math.tau / 360000
        angle_rad = (direction * getattr(sample, f"{name}_i2c_angle_rad") + zero_rad) % math.tau
        previous = self.previous
        if previous is not None and time_us == previous[0]:
            return
        self.previous = time_us, angle_rad
        if previous is None:
            return
        dt_us = time_us - previous[0]
        period_us = max(getattr(self.settings, f"{name}_period_us"), self.settings.telemetry_period_ms * 1000)
        if not 0 < dt_us <= 3 * period_us:
            return
        speed_rad_s = math.remainder(angle_rad - previous[1], math.tau) * 1e6 / dt_us
        offset_us = getattr(sample, f"{name}_time_us") - time_us
        voltage_mv = getattr(sample, f"{name}_voltage_mv")
        if abs(speed_rad_s) > 1.0 or abs(offset_us) > 5000 or voltage_mv < 0:
            return
        self.travel_rad += math.remainder(angle_rad - previous[1], math.tau)
        self.minimum_travel_rad = min(self.minimum_travel_rad, self.travel_rad)
        self.maximum_travel_rad = max(self.maximum_travel_rad, self.travel_rad)
        # Compensa a diferença de instante entre ADC e I2C antes do ajuste.
        fraction = ((angle_rad + speed_rad_s * offset_us / 1e6) % math.tau) / math.tau
        if not 0.03 <= fraction <= 0.97:
            return
        if self.near_center and abs(math.remainder(angle_rad - zero_rad, math.tau)) > math.radians(18):
            return
        index = int(fraction * (360 if self.near_center else 36))
        total_fraction, total_mv, count = self.bins.get(index, (0.0, 0.0, 0))
        self.bins[index] = total_fraction + fraction, total_mv + voltage_mv, count + 1
        if self.near_center and abs(speed_rad_s) > .001:
            key = (1 if speed_rad_s > 0 else -1, index)
            self.direction_counts[key] = self.direction_counts.get(key, 0) + 1
        self.samples += 1
        self.warning |= bool(getattr(sample, f"{name}_i2c_magnet_status") & 0x18)

    def points(self):
        return [(fraction / count, voltage / count)
                for fraction, voltage, count in self.bins.values() if count >= 5]

    def progress(self):
        points = sorted(self.points())
        if self.near_center:
            zero_fraction = self.settings.pendulum_zero_mdeg / 360000
            offsets = [math.remainder((fraction - zero_fraction) * math.tau, math.tau)
                       for fraction, _ in points]
            lower, upper = min(offsets, default=0), max(offsets, default=0)
            forward = {index for (direction, index), count in self.direction_counts.items()
                       if direction == 1 and count >= 5}
            backward = {index for (direction, index), count in self.direction_counts.items()
                        if direction == -1 and count >= 5}
            return (len(points), math.degrees(upper - lower), len(points) >= 24
                    and len(forward & backward) >= 20
                    and lower <= math.radians(-14) and upper >= math.radians(14))
        coverage = max((x for x, _ in points), default=0) - min((x for x, _ in points), default=0)
        needed = 0.8 if self.name == "motor" else 0.45
        positions = 24 if self.name == "motor" else 16
        ready = len(points) >= positions and coverage >= needed
        if ready and self.name == "motor":
            ready = (points[0][0] <= 0.1 and points[-1][0] >= 0.9
                     and max(b[0] - a[0] for a, b in zip(points, points[1:])) <= 0.125)
        if ready and self.name == "pendulum":
            # As médias dos setores ficam dentro dos extremos percorridos.
            # Exigir meia volta real, com tolerância de dois passos do AS5600.
            ready = self.maximum_travel_rad - self.minimum_travel_rad >= math.pi - 2 * math.tau / 4096
        return len(points), coverage * 360, ready

    def calculate(self):
        if not self.progress()[2]:
            raise ValueError("Ainda faltam posições para determinar mínimo e máximo")
        if self.near_center:
            return self._calculate_center()
        points = sorted(self.points())
        mean_fraction = math.fsum(x for x, _ in points) / len(points)
        mean_mv = math.fsum(y for _, y in points) / len(points)
        denominator = math.fsum((x - mean_fraction) ** 2 for x, _ in points)
        span_mv = math.fsum((x - mean_fraction) * (y - mean_mv) for x, y in points) / denominator
        if not math.isfinite(span_mv) or not 1000 <= span_mv <= 4500:
            raise ValueError("A tensão não acompanha o I2C; confira OUT e repita a calibração")
        minimum_mv = mean_mv - span_mv * mean_fraction
        residual_mv = math.sqrt(math.fsum((y - minimum_mv - span_mv * x) ** 2 for x, y in points) / len(points))
        if residual_mv > span_mv * 0.02:
            raise ValueError("ADC e I2C não seguem um ajuste linear consistente; confira OUT e a referência")

        def extrapolate(local_points, fraction):
            center = math.fsum(x for x, _ in local_points) / len(local_points)
            voltage = math.fsum(y for _, y in local_points) / len(local_points)
            slope = (math.fsum((x - center) * (y - voltage) for x, y in local_points)
                     / math.fsum((x - center) ** 2 for x, _ in local_points))
            return voltage + slope * (fraction - center)

        # Só extrapolar pelas bordas locais quando a coleta chegou perto delas.
        minimum_mv = round(extrapolate(points[:3], 0) if points[0][0] <= 0.1 else minimum_mv)
        maximum_mv = round(extrapolate(points[-3:], 1) if points[-1][0] >= 0.9
                           else mean_mv + span_mv * (1 - mean_fraction))
        span_mv = maximum_mv - minimum_mv
        fractions = [x for x, _ in points]
        corrections = []
        for index in range(1, 32):
            fraction = index / 32
            baseline_mv = minimum_mv + span_mv * fraction
            upper = bisect_left(fractions, fraction)
            if upper == 0 or upper == len(points):
                # Na haste, conservar a reta fora da região efetivamente percorrida.
                voltage_mv = (extrapolate(points[:3] if upper == 0 else points[-3:], fraction)
                              if self.name == "motor" else baseline_mv)
            else:
                x0, y0 = points[upper - 1]
                x1, y1 = points[upper]
                voltage_mv = y0 + (y1 - y0) * (fraction - x0) / (x1 - x0)
            corrections.append(round(voltage_mv - baseline_mv))
        if not 1000 <= span_mv <= 4500 or any(abs(value) > 120 for value in corrections):
            raise ValueError("Curva ADC fora da faixa; confira OUT e repita a calibração")
        knots = [minimum_mv + span_mv * index / 32 + correction
                 for index, correction in enumerate((0, *corrections, 0))]
        if any(b <= a for a, b in zip(knots, knots[1:])):
            raise ValueError("Curva ADC sem tensões crescentes; repita a calibração")
        errors = []
        for fraction, voltage_mv in points:
            index = max(0, min(31, bisect_right(knots, voltage_mv) - 1))
            measured = (index + (voltage_mv - knots[index]) / (knots[index + 1] - knots[index])) / 32
            errors.append((measured - fraction) * math.tau)
        residual_rad = math.sqrt(math.fsum(value * value for value in errors) / len(errors))
        if residual_rad > 0.005 or max(abs(value) for value in errors) > 0.015:
            raise ValueError("Resíduo ADC/I2C excessivo; repita a coleta com giro lento")
        self.correction_mv = tuple(corrections)
        return minimum_mv, maximum_mv, residual_rad

    def _calculate_center(self):
        """Refina os nós observados; conserva extremos, zero e demais regiões."""
        points = sorted(self.points())
        minimum_mv, maximum_mv = self.settings.pendulum_min_mv, self.settings.pendulum_max_mv
        span_mv = maximum_mv - minimum_mv
        corrections = list(self.settings.pendulum_adc_correction_mv)
        updated = 0
        for index in range(1, 32):
            fraction = index / 32
            if not points[0][0] + 2 / 360 <= fraction <= points[-1][0] - 2 / 360:
                continue
            nearby = sorted(points, key=lambda point: abs(point[0] - fraction))[:7]
            center = math.fsum(x for x, _ in nearby) / len(nearby)
            voltage = math.fsum(y for _, y in nearby) / len(nearby)
            slope = math.fsum((x - center) * (y - voltage) for x, y in nearby) / math.fsum(
                (x - center) ** 2 for x, _ in nearby)
            corrections[index - 1] = round(voltage + slope * (fraction - center)
                                           - minimum_mv - span_mv * fraction)
            updated += 1
        if updated < 2 or any(abs(value) > 120 for value in corrections):
            raise ValueError("Cobertura local insuficiente; percorra cerca de ±16° do centro")

        def residuals(table):
            knots = [minimum_mv + span_mv * index / 32 + correction
                     for index, correction in enumerate((0, *table, 0))]
            if any(b <= a for a, b in zip(knots, knots[1:])):
                raise ValueError("Curva ADC sem tensões crescentes; repita a coleta local")
            errors = []
            for fraction, voltage in points:
                index = max(0, min(31, bisect_right(knots, voltage) - 1))
                measured = (index + (voltage - knots[index]) / (knots[index + 1] - knots[index])) / 32
                errors.append((measured - fraction) * math.tau)
            return math.sqrt(math.fsum(error * error for error in errors) / len(errors)), max(map(abs, errors))

        before, _ = residuals(self.settings.pendulum_adc_correction_mv)
        after, peak = residuals(corrections)
        if after > math.radians(.2) or peak > math.radians(.5) or after > before + math.radians(.03):
            raise ValueError("Resíduo local ADC/I2C excessivo; repita o movimento lentamente")
        self.correction_mv = tuple(corrections)
        self.validation = {"before_rmse_deg": math.degrees(before), "after_rmse_deg": math.degrees(after),
                           "updated_knots": updated, "positions": len(points)}
        return minimum_mv, maximum_mv, after


class AngleAlignment:
    """Alinha a leitura analógica com a referência I2C numa pose parada.

    Um desvio constante entre os dois caminhos é uma rotação da conversão: a
    correção desloca mínimo e máximo em mV pela mesma diferença e preserva a
    amplitude, a tabela de 31 correções e o zero compartilhado. A pose precisa
    ficar parada; como um desvio rígido é o que se corrige, a dispersão e a
    deriva das amostras limitam a aplicação.
    """

    # A coleta precisa cobrir alguns ciclos do ruído do ADC: 2 s reduzem o erro
    # da média a centésimos de grau mesmo com a leitura oscilando ~1°.
    SAMPLES = 100
    DURATION_US = 2000000
    MAXIMUM_SPREAD_RAD = math.radians(1.5)
    MAXIMUM_DRIFT_RAD = math.radians(0.25)
    MAXIMUM_OFFSET_RAD = math.radians(3.0)

    def __init__(self, name, settings):
        self.name = name
        self.settings = settings
        self.near_center = False
        self.samples = 0
        self.warning = False
        self.validation = None
        self.shift_mv = 0
        self.differences = []
        self.start_us = None
        self.previous_us = None
        self.direction = -1 if getattr(settings, f"{name}_reverse") else 1
        self.span_mv = getattr(settings, f"{name}_max_mv") - getattr(settings, f"{name}_min_mv")
        self.correction_mv = tuple(getattr(settings, f"{name}_adc_correction_mv"))

    def add(self, sample):
        name = self.name
        angle_rad = getattr(sample, f"{name}_raw_angle_rad")
        if (sample.read_mode != "ANALOG" or angle_rad is None
                or not getattr(sample, f"{name}_valid")
                or not getattr(sample, f"{name}_i2c_valid")):
            return
        time_us = getattr(sample, f"{name}_time_us")
        if self.previous_us is not None and time_us <= self.previous_us:
            return
        if self.start_us is None:
            self.start_us = time_us
        self.previous_us = time_us
        # A leitura anterior ao filtro evita que o atraso entre na média.
        self.differences.append(
            math.remainder(angle_rad - getattr(sample, f"{name}_i2c_angle_rad"), math.tau))
        self.samples += 1
        self.warning |= bool(getattr(sample, f"{name}_i2c_magnet_status") & 0x18)

    @staticmethod
    def _mean(differences):
        return math.atan2(math.fsum(math.sin(value) for value in differences),
                          math.fsum(math.cos(value) for value in differences))

    def offset_deg(self):
        return math.degrees(self._mean(self.differences)) if self.differences else 0.0

    def progress(self):
        duration_us = self.previous_us - self.start_us if self.start_us is not None else 0
        ready = self.samples >= self.SAMPLES and duration_us >= self.DURATION_US
        return self.samples, self.offset_deg(), ready

    def calculate(self):
        if not self.progress()[2]:
            raise ValueError("Ainda faltam amostras paradas para medir o desvio")
        offset_rad = self._mean(self.differences)
        count = len(self.differences)
        quarters = [self._mean(self.differences[count * index // 4:count * (index + 1) // 4])
                    for index in range(4)]
        spread_rad = math.sqrt(math.fsum(
            math.remainder(value - offset_rad, math.tau) ** 2 for value in self.differences)
            / len(self.differences))
        if spread_rad > self.MAXIMUM_SPREAD_RAD or max(quarters) - min(quarters) > self.MAXIMUM_DRIFT_RAD:
            raise ValueError("A leitura não está parada; mantenha a pose e repita a coleta")
        if abs(offset_rad) > self.MAXIMUM_OFFSET_RAD:
            raise ValueError("Desvio acima de 3°; refaça a calibração da curva do ADC")
        # Deslocar mínimo e máximo pela mesma tensão gira a conversão, preserva a
        # amplitude e não mexe no zero, que é comum aos dois caminhos.
        self.shift_mv = round(self.direction * offset_rad * self.span_mv / math.tau)
        residual_rad = math.remainder(
            offset_rad - self.direction * self.shift_mv * math.tau / self.span_mv, math.tau)
        self.validation = {"before_deg": math.degrees(offset_rad),
                           "after_deg": math.degrees(residual_rad),
                           "spread_deg": math.degrees(spread_rad),
                           "samples": self.samples}
        return (getattr(self.settings, f"{self.name}_min_mv") + self.shift_mv,
                getattr(self.settings, f"{self.name}_max_mv") + self.shift_mv,
                abs(residual_rad))
