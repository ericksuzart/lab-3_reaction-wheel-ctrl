"""Transporte COBS + CRC16 dos campos bitproto de proto/telemetry.bitproto."""

from binascii import crc_hqx
from struct import Struct


DEFAULT_BAUD = 921600
VERSION = 4
MSG_TELEMETRY, MSG_DIAGNOSTIC, MSG_SETTINGS, MSG_COMMAND = range(1, 5)
# Campos bitproto alinhados em bytes.
READING_FORMAT = "QIIBihQIBih"
TELEMETRY = Struct("<IIQB" + READING_FORMAT * 2 + "II")
DIAGNOSTIC = Struct("<BQBBihh")
SNAPSHOT = Struct("<IBBB21i")
COMMAND = Struct("<IBB21i")
MAX_CHUNK = 126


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
