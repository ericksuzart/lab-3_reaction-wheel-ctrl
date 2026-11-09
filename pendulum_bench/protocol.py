"""Transporte COBS + CRC16 dos campos bitproto de proto/telemetry.bitproto."""

from binascii import crc_hqx
from struct import Struct, error as StructError


DEFAULT_BAUD = 921600
VERSION = 10
MSG_TELEMETRY, MSG_DIAGNOSTIC, MSG_SETTINGS, MSG_COMMAND = range(1, 5)
MSG_CONTROL, MSG_MOTOR, MSG_MOTOR_DIAGNOSTIC, MSG_MOTOR_DRIVE = range(5, 9)
MSG_SYSTEM_DIAGNOSTIC = 9
MSG_CURRENT_SENSE = 10
MSG_INDUCTANCE = 11
MSG_MOTION = 12
MSG_BALANCE = 13
MSG_BURST = 14
MOTOR_COMMAND = Struct("<IBB8i")
MOTION = Struct("<QB11i")


class IntegerStruct:
    """Inteiros little-endian alinhados em bytes; largura negativa indica sinal."""

    def __init__(self, widths):
        self.widths = widths
        self.size = sum(abs(width) for width in widths)

    def pack(self, *values):
        if len(values) != len(self.widths):
            raise StructError("Quantidade de campos inválida")
        try:
            return b"".join(value.to_bytes(abs(width), "little", signed=width < 0)
                            for value, width in zip(values, self.widths))
        except OverflowError as error:
            raise StructError("Inteiro fora da faixa do protocolo") from error

    def unpack(self, payload):
        if len(payload) != self.size:
            raise StructError("Tamanho de mensagem inválido")
        values, offset = [], 0
        for width in self.widths:
            end = offset + abs(width)
            values.append(int.from_bytes(payload[offset:end], "little", signed=width < 0))
            offset = end
        return tuple(values)


# uint24 conserva 1 µrad; timestamps, erros e contadores mantêm suas faixas.
READING_WIDTHS = (8, 3, 3, -4, -2, 8, 3, -4, -2)
TELEMETRY = IntegerStruct((4, 4, 8, 1) + READING_WIDTHS * 2 + (4, 4))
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
# Rajada de 2 s: sequência, instante, corrente de quadratura, velocidade e torque.
# Velocidade e torque em 32 bits: os tetos da bancada não cabem em 16 bits.
BURST = Struct("<IIhii")
MAX_CHUNK = 382


def frame_message(kind, message):
    payload = b"PB" + bytes((VERSION, kind)) + message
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
        len(payload) < 6
        or payload[:3] != b"PB" + bytes((VERSION,))
        or crc_hqx(payload[:-2], 0xFFFF) != int.from_bytes(payload[-2:], "little")
    ):
        return None
    return payload[3], bytes(payload[4:-2])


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
            elif not self.discarding:
                if len(self.buffer) == MAX_CHUNK:
                    self.buffer.clear()
                    self.discarding = True
                else:
                    self.buffer.append(byte)
        return frames
