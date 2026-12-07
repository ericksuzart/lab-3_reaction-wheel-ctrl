"""Transporte COBS + CRC16 dos campos bitproto de proto/telemetry.bitproto."""

from binascii import crc_hqx
from struct import Struct, error as StructError

from .telemetry_bp import EncoderTelemetry


DEFAULT_BAUD = 921600
MSG_TELEMETRY, MSG_DIAGNOSTIC, MSG_SETTINGS, MSG_COMMAND = range(1, 5)
MSG_CONTROL, MSG_MOTOR, MSG_MOTOR_DIAGNOSTIC, MSG_MOTOR_DRIVE = range(5, 9)
MSG_SYSTEM_DIAGNOSTIC = 9
MSG_CURRENT_SENSE = 10
MSG_INDUCTANCE = 11
MSG_MOTION = 12
MSG_BALANCE = 13
MSG_BURST = 14
MSG_CALIBRATION = 15
MOTOR_COMMAND = Struct("<IBB8i")
MOTION = Struct("<QB11i")
# Comando: BenchCommand + encoder, modo e iniciar (a gravação é o SAVE).
CALIBRATION_COMMAND = Struct("<IBBBB")
# Status: instante, encoder, modo, estado, progresso, cobertura, amostras e erro.
CALIBRATION = Struct("<QBBBBHIi")


class MessageCodec:
    """Mensagem gerada pelo bitproto exposta como tupla plana de inteiros.

    A tupla segue a ordem dos campos no fio com validação de faixa em cada
    elemento; os bytes vêm do codec gerado pelo mesmo esquema do firmware. Cada
    campo é (caminho, bits, sinalizado); o caminho usa ponto para os campos das
    mensagens aninhadas. As larguras repetem o esquema e os vetores de
    referência do teste travam os bytes.
    """

    def __init__(self, message_class, fields):
        self.message_class = message_class
        self.fields = fields
        self.size = message_class.BYTES_LENGTH

    def pack(self, *values):
        if len(values) != len(self.fields):
            raise StructError("Quantidade de campos inválida")
        message = self.message_class()
        for value, (path, bits, signed) in zip(values, self.fields):
            _store_field(message, path, _checked_value(value, bits, signed))
        return bytes(message.encode())

    def unpack(self, payload):
        if len(payload) != self.size:
            raise StructError("Tamanho de mensagem inválido")
        message = self.message_class()
        message.decode(payload)
        return tuple(_load_field(message, path) for path, _, _ in self.fields)


def _checked_value(value, bits, signed):
    minimum = -(1 << (bits - 1)) if signed else 0
    maximum = (1 << (bits - 1)) - 1 if signed else (1 << bits) - 1
    if not minimum <= value <= maximum:
        raise StructError("Inteiro fora da faixa do protocolo")
    return value


def _store_field(message, path, value):
    *owners, name = path.split(".")
    for owner in owners:
        message = getattr(message, owner)
    setattr(message, name, value)


def _load_field(message, path):
    for name in path.split("."):
        message = getattr(message, name)
    return message


# Leitura de um encoder: uint24 conserva 1 µrad; timestamps, erros e
# contadores mantêm suas faixas.
READING_FIELDS = (
    ("time_us", 64, False),
    ("angle_urad", 24, False),
    ("raw_angle_urad", 24, False),
    ("error", 32, True),
    ("voltage_mv", 16, True),
    ("reference.time_us", 64, False),
    ("reference.angle_urad", 24, False),
    ("reference.error", 32, True),
    ("reference.magnet_status", 16, True),
)
TELEMETRY = MessageCodec(
    EncoderTelemetry,
    (
        ("sequence", 32, False),
        ("sample_sequence", 32, False),
        ("time_us", 64, False),
        ("read_mode", 8, False),
        *(("pendulum." + path, bits, signed) for path, bits, signed in READING_FIELDS),
        *(("motor." + path, bits, signed) for path, bits, signed in READING_FIELDS),
        ("pendulum_missed_periods", 32, False),
        ("motor_missed_periods", 32, False),
    ),
)
DIAGNOSTIC = Struct("<BQBBihh")
SNAPSHOT = Struct("<IBBB48i62b")
COMMAND = Struct("<IB")
SET_COMMAND = Struct("<IBB48i62b")
MOTOR = Struct("<QBB7i")
MOTOR_DIAGNOSTIC = Struct("<QBB5iB4i")
MOTOR_DRIVE = Struct("<QBB3H2iQ3iB")
CONTROL = Struct("<Q5B8iI")
SYSTEM_DIAGNOSTIC = Struct("<QBBB5I4H")
CURRENT_SENSE = Struct("<QB4h")
INDUCTANCE = Struct("<Q4BH4i")
BALANCE = Struct("<Q4iBBi")
MAX_CHUNK = 382


def frame_message(kind, message):
    payload = b"PB" + bytes((kind,)) + message
    payload += crc_hqx(payload, 0xFFFF).to_bytes(2, "little")
    output = bytearray((0, 0))
    code_index, code = 1, 1
    for byte in payload:
        if byte == 0:
            output[code_index] = code
            code_index, code = len(output), 1
            output.append(0)
        else:
            output.append(byte)
            code += 1
            if code == 255:
                output[code_index] = code
                code_index, code = len(output), 1
                output.append(0)
    output[code_index] = code
    output.append(0)
    return bytes(output)


def decode_frame(chunk):
    payload = bytearray()
    position = 0
    while position < len(chunk):
        code = chunk[position]
        position += 1
        if code == 0 or position + code - 1 > len(chunk):
            return None
        payload.extend(chunk[position : position + code - 1])
        position += code - 1
        if code != 255 and position < len(chunk):
            payload.append(0)
    if (
        len(payload) < 5
        or payload[:2] != b"PB"
        or crc_hqx(payload[:-2], 0xFFFF) != int.from_bytes(payload[-2:], "little")
    ):
        return None
    return payload[2], bytes(payload[3:-2])


class FrameDecoder:
    """Recebe fragmentos e recupera o próximo quadro após corrupção ou reset."""

    def __init__(self):
        self.buffer = bytearray()
        self.discarding = False

    def feed(self, data):
        frames = []
        for byte in data:
            if byte == 0:
                if self.buffer and not self.discarding:
                    frame = decode_frame(self.buffer)
                    if frame is not None:
                        frames.append(frame)
                self.buffer.clear()
                self.discarding = False
            elif not self.discarding and len(self.buffer) == MAX_CHUNK:
                self.buffer.clear()
                self.discarding = True
            elif not self.discarding:
                self.buffer.append(byte)
        return frames
