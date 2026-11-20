"""Desenho 2D do gêmeo. É o único módulo do twin que importa Dear PyGui.

A vista não valida física nem cria comandos: apenas mostra o quadro recebido.
Batentes e limite LQR são elementos distintos da referência de equilíbrio. Se os
batentes não forem conhecidos, a legenda diz isso e nenhuma linha é inventada.
Se a referência de equilíbrio não estiver disponível, a vista também não inventa
uma vertical: mostra a referência como desconhecida. O limite LQR é desenhado
no ângulo de aquisição, como a proteção do firmware (Controller::check_limits).
O torque entregue aparece quando a simulação o calcula pelo envelope.

Convenção da vista: o eixo horizontal é espelhado (x = pivô − comprimento·sin)
para coincidir com a montagem física da bancada — θ positivo desenha a haste
para a esquerda. Os valores exibidos continuam na convenção do firmware. A roda
mostra um ponteiro relativo e uma seta de rotação derivada de ω_roda relativa;
sem modelo identificado usa-se direction = +1 apenas para desenhar a posição
relativa, com o sentido absoluto declarado desconhecido.

A geometria não assume que a haste fica no curso de ±90° dos batentes: o
drawlist é dimensionado para qualquer ângulo medido, de modo que a roda e as
linhas de referência, batentes e limite caibam na área e acima da faixa dos
rótulos inferiores. Quando |θ| > 100°, o aviso pede para conferir o apoio e o
zero da haste; o desenho continua fiel ao ângulo medido.

O texto de status usa uma linha fixa por grandeza no formato
"PARÂMETRO: VALOR", sem notas de origem nem prosa; valor ausente aparece como
"—". Os números mantêm largura e precisão fixas, o texto é reescrito no máximo
a cada status_interval_s (4 Hz) e o desenho continua a cada chamada (~30 Hz).
Linhas curtas evitam reflow no wrap.
"""

import math

import dearpygui.dearpygui as dpg

from .twin import QUALITY_LABELS, TwinFrame


def _quality_label(quality):
    return QUALITY_LABELS.get(quality, quality)


def _fixed(value, width=9, places=3, scale=1.0):
    """Número com sinal e largura fixa; ausência ocupa a mesma largura."""
    if value is None:
        return "—".rjust(width)
    return f"{value * scale:+0{width}.{places}f}"


def _finite_or_none(value, label):
    if value is None:
        return None
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value)):
        raise ValueError(f"{label} deve ser numérico e finito")
    return value


def _layout(width, height):
    """Geometria que mantém o desenho dentro da área para qualquer ângulo.

    A haste pode apontar para qualquer direção, não só para o curso de ±90° dos
    batentes. A área útil é [0, width] x [top_margin, height - bottom_band], com
    a faixa inferior de 46 px reservada aos rótulos "Batentes"/"Limite LQR". No
    pior caso:
    - para cima, o rótulo da referência fica em pivot_y - 1.1·length - 16, logo
      pivot_y >= 1.1·length + 16 + top_margin;
    - para baixo, a roda chega a pivot_y + length + wheel_radius, logo
      pivot_y <= height - bottom_band - wheel_gap - length - wheel_radius;
    - nas laterais, as linhas de 1.1·length exigem 1.1·length <= width/2 e a
      roda exige length + wheel_radius <= width/2.
    Somando as duas condições verticais, 2.1·length + wheel_radius <= height -
    top_margin - bottom_band - 16 - wheel_gap. Com wheel_radius = 0.16·length
    isso dá length <= (height - 74)/2.26. O pivô fica no centro da faixa
    vertical que sobra, então a folga extra (quando a largura é o limite)
    distribui-se longe dos rótulos.
    """
    top_margin = 6.0
    bottom_band = 46.0
    wheel_gap = 6.0
    label_offset = 16.0  # distância do rótulo à ponta da linha de referência
    # Primeira conta com wheel_radius = 0.16·length: 2.26·length <= height - 74
    # e 2.32·length <= width (1.1·length e length + raio até a borda).
    length = min(width / 2.32, (height - top_margin - bottom_band
                                - label_offset - wheel_gap) / 2.26)
    wheel_radius = max(6.0, length * .16)
    # Reaplica os limites com o raio já limitado pelo mínimo de 6 px.
    length = max(0.0, min(length,
                          width / 2.2,
                          width / 2.0 - wheel_radius,
                          (height - top_margin - bottom_band - label_offset
                           - wheel_gap - wheel_radius) / 2.1))
    top = 1.1 * length + label_offset + top_margin
    bottom = height - bottom_band - wheel_gap - length - wheel_radius
    return width / 2.0, top + max(0.0, bottom - top) / 2.0, length, wheel_radius


def _mirrored_point(origin, radius, angle_rad):
    """Ponto a um raio na convenção da vista espelhada (θ>0 desenha à esquerda)."""
    return (origin[0] - radius * math.sin(angle_rad),
            origin[1] - radius * math.cos(angle_rad))


class TwinView:
    """API simples de build/update para a interface futura."""

    def __init__(self, parent=None, width=380, height=320, tag=None):
        self.parent = parent
        self.width = width
        self.height = height
        self.tag = tag
        self.drawlist = None
        self.status_tag = None
        self.warning_tag = None
        self.status_text = ""
        self.stops_text = ""
        self.limit_text = ""
        self.reference_text = ""
        self.note_text = ""
        self.reference_endpoint = None
        self.reference_drawn = False
        self.marker_angle_rad = None
        self.stops_lines = ()
        self.reference_label = "referência"
        self.reference_label_point = None
        self.pivot_point = None
        self.wheel_point = None
        self.stop_endpoints = ()
        self.limit_endpoints = ()
        self.marker_model_angle_rad = None
        self.marker_endpoint = None
        self.rotation_screen_sign = None
        self.out_of_course = False
        self.warning_text = "Animação/simulação não valida a física."
        self.wrap_width = max(80, int(self.width) - 16)
        # Texto legível: o desenho acompanha os quadros, mas o status_tag só é
        # reescrito a cada status_interval_s (4 Hz) e apenas se mudou.
        self.status_interval_s = .25
        self.last_status_s = None
        self.status_updates = 0
        self.written_status = None

    def build(self):
        options = dict(width=int(self.width), height=int(self.height),
                       parent=self.parent)
        if self.tag is not None:
            options["tag"] = self.tag
        self.drawlist = dpg.add_drawlist(**options)
        self.status_tag = dpg.add_text("", parent=self.parent, wrap=self.wrap_width)
        self.warning_tag = dpg.add_text(self.warning_text, parent=self.parent,
                                        color=(255, 190, 0), wrap=self.wrap_width)
        return self.drawlist

    def reset_text(self):
        """Descarta o texto escrito; a próxima atualização escreve de novo."""
        self.status_text = ""
        self.written_status = None
        self.last_status_s = None
        self.status_updates = 0

    def _draw_rotation_arrow(self, wheel_x, wheel_y, radius, sign):
        """Seta no topo da roda no sentido de rotação da vista espelhada."""
        tip_x = wheel_x + sign * 7
        tip_y = wheel_y - radius
        dpg.draw_line((wheel_x, tip_y), (tip_x, tip_y),
                      color=(235, 235, 235), thickness=2, parent=self.drawlist)
        dpg.draw_line((tip_x - sign * 6, tip_y - 4), (tip_x, tip_y),
                      color=(235, 235, 235), thickness=2, parent=self.drawlist)
        dpg.draw_line((tip_x - sign * 6, tip_y + 4), (tip_x, tip_y),
                      color=(235, 235, 235), thickness=2, parent=self.drawlist)

    def update(self, frame, reference_rad=None, stops_rad=None,
               stops_source="nominal", lqr_limit_rad=None, direction=None,
               now_s=None):
        if self.drawlist is None:
            raise ValueError("Chame build() antes de update()")
        if not isinstance(frame, TwinFrame):
            raise ValueError("A vista exige um TwinFrame")
        reference = _finite_or_none(
            frame.reference_rad if reference_rad is None else reference_rad,
            "referência de equilíbrio")
        _finite_or_none(lqr_limit_rad, "limite LQR")
        if stops_rad is not None:
            for stop in stops_rad:
                _finite_or_none(stop, "batente")
        # Curso nominal dos batentes: ±90°. A folga de 10° evita o aviso com a
        # haste apoiada no batente; acima disso ela está caída ou apoiada fora
        # do curso, e a animação continua fiel ao ângulo medido sem validar a
        # física.
        self.out_of_course = (abs(math.remainder(frame.pendulum_angle_rad, math.tau))
                              > math.radians(100))
        self.warning_text = (
            "Animação/simulação não valida a física. Haste fora do curso dos "
            "batentes (±90°): confira o apoio e o zero da haste."
            if self.out_of_course else "Animação/simulação não valida a física.")
        dpg.delete_item(self.drawlist, children_only=True)
        pivot_x, pivot_y, length, wheel_radius = _layout(self.width, self.height)
        self.pivot_point = (pivot_x, pivot_y)
        angle = frame.pendulum_angle_rad
        wheel_x, wheel_y = _mirrored_point(self.pivot_point, length, angle)
        self.wheel_point = (wheel_x, wheel_y)
        state_color = (110, 200, 120) if frame.valid and not frame.stale else (
            (230, 170, 70) if frame.valid else (220, 90, 90))

        # A referência é desenhada no ângulo real; desconhecida não vira zero.
        self.reference_endpoint = None
        self.reference_drawn = reference is not None
        if reference is None:
            self.reference_text = "Referência de equilíbrio: desconhecida"
        else:
            self.reference_text = (
                "Referência de equilíbrio: "
                f"{_fixed(math.degrees(reference), 8, 2)}°")
            self.reference_endpoint = _mirrored_point(
                self.pivot_point, length * 1.1, reference)
            dpg.draw_line((pivot_x, pivot_y), self.reference_endpoint,
                          color=(150, 150, 190), thickness=1,
                          parent=self.drawlist)
            self.reference_label_point = (
                pivot_x + 6, pivot_y - length * 1.1 - 16)

        # Os rótulos de baixo são desenhados em duas linhas: no drawlist de
        # 210 px uma linha completa seria cortada na largura.
        if stops_rad is None:
            self.stops_text = "Batentes: não identificados"
            stops_color = (170, 170, 170)
            detail = "não identificados"
        else:
            label = "nominal" if stops_source == "nominal" else stops_source
            self.stops_text = f"Batentes ({label})"
            stops_color = (180, 120, 60)
            detail = label
            endpoints = []
            for stop in stops_rad:
                endpoint = _mirrored_point(self.pivot_point, length * 1.1, stop)
                endpoints.append(endpoint)
                dpg.draw_line((pivot_x, pivot_y), endpoint,
                              color=stops_color, thickness=1, parent=self.drawlist)
            self.stop_endpoints = tuple(endpoints)
        self.stops_lines = ("Batentes:", detail)
        if lqr_limit_rad is not None:
            self.limit_text = f"Limite LQR ±{math.degrees(lqr_limit_rad):.1f}°"
            limit_color = (190, 80, 80)
            endpoints = []
            for limit in (-lqr_limit_rad, lqr_limit_rad):
                endpoint = _mirrored_point(self.pivot_point, length * 1.05, limit)
                endpoints.append(endpoint)
                dpg.draw_line((pivot_x, pivot_y), endpoint,
                              color=limit_color, thickness=1,
                              parent=self.drawlist)
            self.limit_endpoints = tuple(endpoints)
        else:
            self.limit_text = "Limite LQR: não informado"
            limit_color = (170, 170, 170)

        dpg.draw_circle((pivot_x, pivot_y), 4, color=(230, 230, 230),
                        fill=(230, 230, 230), parent=self.drawlist)
        dpg.draw_line((pivot_x, pivot_y), (wheel_x, wheel_y),
                      color=state_color, thickness=4, parent=self.drawlist)
        dpg.draw_circle((wheel_x, wheel_y), wheel_radius, color=state_color,
                        thickness=2, parent=self.drawlist)
        # A posição do encoder é relativa à haste. Sem modelo identificado,
        # direction=+1 é apenas a hipótese de desenho da posição relativa.
        self.marker_angle_rad = None
        self.marker_model_angle_rad = None
        self.marker_endpoint = None
        self.rotation_screen_sign = None
        effective_direction = 1 if direction is None else direction
        if frame.wheel_angle_rad is not None:
            self.marker_model_angle_rad = (
                angle + effective_direction * frame.wheel_angle_rad)
            # A vista é espelhada: o ângulo de tela é o oposto do modelo.
            self.marker_angle_rad = -self.marker_model_angle_rad
            marker_point = _mirrored_point(
                (wheel_x, wheel_y), wheel_radius, self.marker_model_angle_rad)
            opposite = _mirrored_point(
                (wheel_x, wheel_y), -wheel_radius, self.marker_model_angle_rad)
            dpg.draw_line(opposite, marker_point, color=(230, 230, 230),
                          thickness=2, parent=self.drawlist)
            self.marker_endpoint = marker_point
            speed = frame.wheel_speed_relative_rad_s
            if speed is not None and speed != 0:
                # σ = −(θ + direction·φ); σ̇ ≈ −direction·ω_roda.
                self.rotation_screen_sign = (
                    -effective_direction * (1 if speed > 0 else -1))
                self._draw_rotation_arrow(wheel_x, wheel_y, wheel_radius,
                                          self.rotation_screen_sign)
        dpg.draw_text((8, 6), f"θ = {math.degrees(angle):+.2f}°",
                      color=state_color, size=14, parent=self.drawlist)
        # Rótulos por último: ficam por cima da haste/roda em ângulos extremos.
        if self.reference_label_point is not None:
            dpg.draw_text(self.reference_label_point, self.reference_label,
                          color=(170, 170, 200), size=12, parent=self.drawlist)
        for index, text in enumerate(self.stops_lines):
            dpg.draw_text((8, self.height - 46 + 14 * index), text,
                          color=stops_color, size=12, parent=self.drawlist)
        dpg.draw_text((8, self.height - 18), self.limit_text,
                      color=limit_color, size=12, parent=self.drawlist)

        if direction is None:
            sense_text = ("+1 (assumido)"
                          if self.marker_endpoint is not None else "—")
        else:
            sense_text = f"{direction:+d}"
        if self.marker_endpoint is None:
            marker_text = "—"
        elif direction is None:
            marker_text = "relativo (+1 assumido)"
        else:
            marker_text = "relativo + haste"
        if self.rotation_screen_sign is None:
            rotation_sense = "—"
        elif self.rotation_screen_sign > 0:
            rotation_sense = "horária"
        else:
            rotation_sense = "anti-horária"
        reference_value = ("—" if reference is None else
                           f"{_fixed(math.degrees(reference), 8, 2)}°")
        # Uma linha fixa por grandeza no formato "PARÂMETRO: VALOR", sem notas de
        # origem nem prosa. Números e rótulos de estado têm largura fixa: o
        # comprimento das linhas não muda de uma amostra para outra.
        lines = [
            f"θ: {_fixed(math.degrees(angle), 8, 2)}°",
            f"ω_h: {_fixed(frame.pendulum_speed_rad_s)} rad/s",
            f"ω_roda rel: {_fixed(frame.wheel_speed_relative_rad_s)} rad/s",
            f"ω_roda abs: {_fixed(frame.wheel_speed_absolute_rad_s)} rad/s",
            f"τ_cmd: {_fixed(frame.torque_command_nm, scale=1000)} mN·m",
            f"τ_i: {_fixed(frame.torque_current_nm, scale=1000)} mN·m",
            f"Iq: {_fixed(frame.current_q_a)} A",
            f"sentido: {sense_text:<13}",
            f"qualidade: {_quality_label(frame.quality):<9}",
            f"τ_entregue: {_fixed(frame.torque_delivered_nm, scale=1000)} mN·m",
            f"rotação: {rotation_sense:<12}",
            f"referência: {reference_value}",
            f"marcador: {marker_text}",
        ]
        self.note_text = frame.note
        status_text = "\n".join(lines)
        self.status_text = status_text
        due = (now_s is None or self.last_status_s is None
               or now_s - self.last_status_s >= self.status_interval_s)
        if due:
            self.last_status_s = now_s
            if status_text != self.written_status:
                dpg.set_value(self.status_tag, status_text)
                self.written_status = status_text
                self.status_updates += 1
        dpg.set_value(self.warning_tag, self.warning_text)
