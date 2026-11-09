#pragma once

#include <algorithm>
#include <array>

#include "config/bench_settings.h"
#include "config/motor_command.h"
#include "serial_framing.h"

enum class SettingsAction
{
    GET,
    SET,
    SAVE,
    STATUS,
    ENABLE,
    DISABLE,
    CALIBRATE,
    HEARTBEAT,
    MEASURE_RL,
    MEASURE_KV,
    TEST_DRIVE,
    ARM,
    SPIN,
    MOTOR,
    BURST,        // Rajada de telemetria de alta taxa por 2 s (sem payload extra).
    SAVE_BALANCE  // Interno: não é aceito pelo parser de comandos da bancada.
};

struct SettingsCommand
{
    SettingsAction action = SettingsAction::GET;
    uint32_t request_id = 0;
    BenchSettings settings;
    MotorCommand motor{};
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
        if ((size != BYTES_LENGTH_BENCH_COMMAND && size != BYTES_LENGTH_BENCH_SETTINGS_COMMAND &&
             size != BYTES_LENGTH_BENCH_MOTOR_COMMAND) ||
            payload[3] != MSG_COMMAND)
        {
            return false;
        }
        BenchCommand header{};
        DecodeBenchCommand(&header, payload + 4);
        const auto action = static_cast<SettingsAction>(header.action);
        const bool set = action == SettingsAction::SET;
        const bool motor = action == SettingsAction::MOTOR;
        // SAVE_BALANCE é interno e fica acima de BURST; STATUS não vem da bancada.
        if (action > SettingsAction::BURST || action == SettingsAction::STATUS ||
            size != (set ? BYTES_LENGTH_BENCH_SETTINGS_COMMAND :
                     motor ? BYTES_LENGTH_BENCH_MOTOR_COMMAND : BYTES_LENGTH_BENCH_COMMAND))
        {
            return false;
        }
        command = {};
        command.action = action;
        command.request_id = header.request_id;
        if (motor)
        {
            BenchMotorCommand message{};
            DecodeBenchMotorCommand(&message, payload + 4);
            const auto & value = message.motor;
            command.motor = {static_cast<MotorMode>(value.mode), value.torque_unm,
                value.speed_mrad_s, value.position_mrad, value.torque_limit_unm,
                value.speed_limit_mrad_s, value.velocity_kp_micro, value.velocity_ki_micro,
                value.position_kp_milli};
            return true;
        }
        if (!set)
            return true;
        BenchSettingsCommand message{};
        DecodeBenchSettingsCommand(&message, payload + 4);
        std::array<int32_t, 48> values{};
        std::copy(
          std::begin(message.settings.values), std::end(message.settings.values), values.begin());
        command.settings =
          settings_from_values(static_cast<ReadMode>(message.settings.read_mode), values);
        std::copy(std::begin(message.settings.motor_adc_correction_mv),
                  std::end(message.settings.motor_adc_correction_mv),
                  command.settings.motor_adc_correction_mv.begin());
        std::copy(std::begin(message.settings.pendulum_adc_correction_mv),
                  std::end(message.settings.pendulum_adc_correction_mv),
                  command.settings.pendulum_adc_correction_mv.begin());
        // SET recebe INVALID na task; GET/SAVE não dependem dos ajustes.
        return true;
    }

   private:
    uint8_t buffer[serial_packet_capacity]{};
    std::size_t length = 0;
    bool discarding = false;
};
