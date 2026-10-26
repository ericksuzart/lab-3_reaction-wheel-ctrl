"""Calibração da curva ADC usando o ângulo I2C como referência."""

from bisect import bisect_left, bisect_right
import math


class EncoderCalibration:
    """Usa médias em setores de 10° para não dar peso extra a uma posição parada."""

    def __init__(self, name, settings):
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
        index = int(fraction * 36)
        total_fraction, total_mv, count = self.bins.get(index, (0.0, 0.0, 0))
        self.bins[index] = total_fraction + fraction, total_mv + voltage_mv, count + 1
        self.samples += 1
        self.warning |= bool(getattr(sample, f"{name}_i2c_magnet_status") & 0x18)

    def points(self):
        return [(fraction / count, voltage / count)
                for fraction, voltage, count in self.bins.values() if count >= 5]

    def progress(self):
        points = sorted(self.points())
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
