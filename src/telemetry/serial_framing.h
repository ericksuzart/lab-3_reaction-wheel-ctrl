#pragma once

#include <cstddef>
#include <cstdint>

#include "generated/telemetry_bp.h"

// COBS divide sequências de 254 bytes não nulos em blocos; capacidade limitada.
static constexpr std::size_t serial_packet_capacity = 384;
static constexpr std::size_t serial_payload_capacity = BYTES_LENGTH_SETTINGS_SNAPSHOT;
static_assert(serial_payload_capacity + 6 + (serial_payload_capacity + 6) / 254 + 3 <= serial_packet_capacity &&
                BYTES_LENGTH_ENCODER_TELEMETRY <= serial_payload_capacity &&
                BYTES_LENGTH_WIRE_MOTOR_DIAGNOSTIC <= serial_payload_capacity &&
                BYTES_LENGTH_WIRE_MOTOR_DRIVE_DIAGNOSTIC <= serial_payload_capacity,
              "Atualizar os buffers ao ampliar o protocolo");

struct SerialPacket
{
    uint8_t data[serial_packet_capacity]{};
    std::size_t length = 0;
};

inline uint16_t serial_crc(const uint8_t * data, std::size_t length)
{
    uint16_t crc = 0xffff;
    for (std::size_t index = 0; index < length; ++index)
    {
        crc ^= static_cast<uint16_t>(data[index]) << 8;
        for (int bit = 0; bit < 8; ++bit)
        {
            crc = static_cast<uint16_t>((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
        }
    }
    return crc;
}

inline SerialPacket frame_message(uint8_t type, const uint8_t * message, std::size_t length)
{
    SerialPacket packet;
    if (length > serial_payload_capacity)
    {
        return packet;
    }
    uint8_t payload[serial_payload_capacity + 6] = {'P', 'B', PROTOCOL_VERSION, type};
    for (std::size_t index = 0; index < length; ++index)
    {
        payload[4 + index] = message[index];
    }
    const uint16_t crc = serial_crc(payload, length + 4);
    payload[length + 4] = static_cast<uint8_t>(crc);
    payload[length + 5] = static_cast<uint8_t>(crc >> 8);
    // Zero inicial permite recuperar o primeiro quadro após logs de boot ou ruído.
    std::size_t code_index = 1;
    std::size_t output = 2;
    uint8_t code = 1;
    for (std::size_t index = 0; index < length + 6; ++index)
    {
        if (payload[index] == 0)
        {
            packet.data[code_index] = code;
            code_index = output++;
            code = 1;
        }
        else
        {
            packet.data[output++] = payload[index];
            ++code;
            if (code == 255)
            {
                packet.data[code_index] = code;
                code_index = output++;
                code = 1;
            }
        }
    }
    packet.data[code_index] = code;
    packet.data[output++] = 0;
    packet.length = output;
    return packet;
}

inline std::size_t unframe_message(const uint8_t * encoded, std::size_t length, uint8_t * payload)
{
    if (length == 0 || length > serial_packet_capacity - 2)
    {
        return 0;
    }
    std::size_t input = 0;
    std::size_t output = 0;
    while (input < length)
    {
        const uint8_t code = encoded[input++];
        if (code == 0 || input + code - 1 > length)
        {
            return 0;
        }
        for (uint8_t index = 1; index < code; ++index)
        {
            payload[output++] = encoded[input++];
        }
        if (code != 255 && input < length)
        {
            payload[output++] = 0;
        }
    }
    if (output < 6 || payload[0] != 'P' || payload[1] != 'B' || payload[2] != PROTOCOL_VERSION)
    {
        return 0;
    }
    const uint16_t crc = payload[output - 2] | (static_cast<uint16_t>(payload[output - 1]) << 8);
    return crc == serial_crc(payload, output - 2) ? output - 6 : 0;
}
