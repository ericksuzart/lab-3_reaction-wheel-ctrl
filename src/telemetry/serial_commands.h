#pragma once

#include <cstddef>
#include <cstdint>

#include "config/bench_settings.h"
#include "config/motor_command.h"
#include "encoders/encoder_calibration.h"
#include "telemetry/serial_framing.h"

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
    CALIBRATION,  // Encoder, modo, iniciar/cancelar e gravação condicionada.
    BURST,        // Rajada de telemetria de alta taxa por 2 s (sem payload extra).
    SAVE_BALANCE  // Interno: não é aceito pelo parser de comandos da bancada.
};

// Ações aceitas pela UART da bancada; STATUS e SAVE_BALANCE são internos.
inline bool is_wire_action(SettingsAction action)
{
    return action == SettingsAction::GET || action == SettingsAction::SET ||
           action == SettingsAction::SAVE || action == SettingsAction::ENABLE ||
           action == SettingsAction::DISABLE || action == SettingsAction::CALIBRATE ||
           action == SettingsAction::HEARTBEAT || action == SettingsAction::MEASURE_RL ||
           action == SettingsAction::MEASURE_KV || action == SettingsAction::TEST_DRIVE ||
           action == SettingsAction::ARM || action == SettingsAction::SPIN ||
           action == SettingsAction::MOTOR || action == SettingsAction::CALIBRATION ||
           action == SettingsAction::BURST;
}

struct SettingsCommand
{
    SettingsAction action = SettingsAction::GET;
    uint32_t request_id = 0;
    BenchSettings settings;
    MotorCommand motor{};
    EncoderCalibrationRequest calibration{};
};

class SerialCommandParser
{
   public:
    bool feed(uint8_t byte, SettingsCommand & command);

   private:
    static std::size_t expected_command_size(SettingsAction action);

    static void decode_motor_command(uint8_t * payload, SettingsCommand & command);

    static bool decode_calibration_command(uint8_t * payload, SettingsCommand & command);

    static void decode_settings_command(uint8_t * payload, SettingsCommand & command);

    // Montagem do quadro atual; discarding descarta o restante após overflow.
    uint8_t buffer[serial_packet_capacity]{};
    std::size_t length = 0;
    bool discarding = false;
};
