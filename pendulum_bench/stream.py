"""Texto e fila de apresentação da telemetria; a recepção pertence à sessão."""

from queue import Empty, Full


def put_latest(pending, item):
    try:
        pending.put_nowait(item)
    except Full:
        try:
            pending.get_nowait()
        except Empty:
            pass
        pending.put_nowait(item)


def status_text(sample, stats):
    pendulum_state = "OK" if sample.pendulum_valid else f"FALHA 0x{sample.pendulum_error:x}"
    motor_state = "OK" if sample.motor_valid else f"FALHA 0x{sample.motor_error:x}"
    return (
        f"Modo ativo: {sample.read_mode} | Haste: {sample.pendulum_angle_rad:.3f} rad, {pendulum_state}, "
        f"idade {sample.pendulum_age_ms:.1f} ms | "
        f"Motor: {sample.motor_angle_rad:.3f} rad, {motor_state}, idade {sample.motor_age_ms:.1f} ms\n"
        f"Quadros: {stats.received_frames} | Ausentes: {stats.missing_frames} | Reinícios: {stats.restarts} | "
        f"Períodos perdidos: haste {sample.pendulum_missed_periods}, motor {sample.motor_missed_periods}"
    )
