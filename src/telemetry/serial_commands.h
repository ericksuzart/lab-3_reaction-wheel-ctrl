#pragma once

#include <algorithm>
#include <array>

#include "config/bench_settings.h"
#include "serial_framing.h"

enum class SettingsAction
{
    GET,
    SET,
    SAVE
};

struct SettingsCommand
{
    SettingsAction action = SettingsAction::GET;
    uint32_t request_id = 0;
    BenchSettings settings;
};

class SerialCommandParser
{
   public:
    bool feed(uint8_t byte, SettingsCommand & command)
    {
        if (byte != 0)
        {
            if (length == sizeof(buffer))
            {
                discarding = true;
            }
            if (!discarding)
            {
                buffer[length++] = byte;
            }
            return false;
        }
        uint8_t payload[serial_packet_capacity]{};
        const std::size_t size = discarding ? 0 : unframe_message(buffer, length, payload);
        length = 0;
        discarding = false;
        if (size != BYTES_LENGTH_BENCH_COMMAND || payload[3] != MSG_COMMAND)
        {
            return false;
        }
        BenchCommand message{};
        DecodeBenchCommand(&message, payload + 4);
        if (message.action > static_cast<uint8_t>(SettingsAction::SAVE))
        {
            return false;
        }
        std::array<int32_t, 21> values{};
        std::copy(
          std::begin(message.settings.values), std::end(message.settings.values), values.begin());
        command = {static_cast<SettingsAction>(message.action),
                   message.request_id,
                   settings_from_values(static_cast<ReadMode>(message.settings.read_mode), values)};
        // SET recebe INVALID na task; GET/SAVE não dependem dos ajustes.
        return true;
    }

   private:
    uint8_t buffer[serial_packet_capacity]{};
    std::size_t length = 0;
    bool discarding = false;
};
