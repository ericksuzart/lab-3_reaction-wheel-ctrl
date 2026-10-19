"""Ajuste linear da tensão ADC usando o ângulo I2C como referência."""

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
        points = self.points()
        coverage = max((x for x, _ in points), default=0) - min((x for x, _ in points), default=0)
        needed = 0.5 if self.name == "motor" else 0.25
        positions = 12 if self.name == "motor" else 6
        return len(points), coverage * 360, len(points) >= positions and coverage >= needed

    def calculate(self):
        if not self.progress()[2]:
            raise ValueError("Ainda faltam posições para determinar mínimo e máximo")
        points = self.points()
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
        return round(minimum_mv), round(minimum_mv + span_mv), residual_mv * math.tau / span_mv
