#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <iterator>
#include <vector>

#include "telemetry/serial_commands.h"
#include "telemetry/serial_protocol.h"

static SerialPacket command_packet(uint8_t action, uint32_t request, const BenchSettings & settings)
{
    BenchSettingsCommand message{};
    message.command.action = action;
    message.command.request_id = request;
    message.settings.read_mode = static_cast<uint8_t>(settings.read_mode);
    const auto values = settings_values(settings);
    std::copy(values.begin(), values.end(), message.settings.values);
    uint8_t bytes[BYTES_LENGTH_BENCH_SETTINGS_COMMAND]{};
    EncodeBenchSettingsCommand(&message, bytes);
    return frame_message(
      MSG_COMMAND, bytes, action == 1 ? sizeof(bytes) : BYTES_LENGTH_BENCH_COMMAND);
}

static SerialPacket calibration_packet(
  uint8_t action, uint32_t request, uint8_t encoder, uint8_t mode, uint8_t calibration_action)
{
    EncoderCalibrationCommand message{};
    message.command.action = action;
    message.command.request_id = request;
    message.encoder = encoder;
    message.mode = mode;
    message.action = calibration_action;
    uint8_t bytes[BYTES_LENGTH_ENCODER_CALIBRATION_COMMAND]{};
    EncodeEncoderCalibrationCommand(&message, bytes);
    return frame_message(MSG_COMMAND, bytes, sizeof(bytes));
}

static bool feed_packet(SerialCommandParser & parser,
                        const SerialPacket & packet,
                        SettingsCommand & command)
{
    bool accepted = false;
    for (std::size_t index = 0; index < packet.length; ++index)
    {
        accepted = parser.feed(packet.data[index], command) || accepted;
    }
    return accepted;
}

static void write_packet(const SerialPacket & packet)
{
    assert(packet.length > 0 && packet.length <= serial_packet_capacity);
    assert(std::fwrite(packet.data, 1, packet.length, stdout) == packet.length);
}

int main(int argc, char ** argv)
{
    if (argc == 2 && std::strcmp(argv[1], "emit-stages") == 0)
    {
        // Uma amostra por nome de etapa, mais um nome fora da tabela (código 0).
        static const char * const stages[] = {"INIT",
                                              "OK",
                                              "CONFIG_READ",
                                              "CONFIG_WRITE",
                                              "CONFIG_VERIFY",
                                              "SETTLING",
                                              "ADC",
                                              "STATUS_READ",
                                              "MAGNET",
                                              "ANGLE_READ",
                                              "ADC_RANGE",
                                              "ADC_SATURATED",
                                              "UNKNOWN"};
        for (const char * stage : stages)
        {
            AngleSample sample;
            sample.time_us = 1000;
            sample.valid = true;
            // A bancada só aceita OK com erro zero; as demais etapas exigem erro.
            sample.error = std::strcmp(stage, "OK") == 0 ? ESP_OK : ESP_ERR_INVALID_STATE;
            sample.stage = stage;
            write_packet(encode_diagnostic(sample, ReadMode::ANALOG, false));
        }
        return 0;
    }
    if (argc == 2 && std::strcmp(argv[1], "echo-motion") == 0)
    {
        const std::vector<uint8_t> input{std::istreambuf_iterator<char>(std::cin), {}};
        SerialCommandParser parser;
        SettingsCommand command;
        for (uint8_t byte : input)
            if (parser.feed(byte, command) && command.action == SettingsAction::MOTOR)
            {
                BenchSettings settings;
                settings.torque_constant_unm_a = 100000;
                if (!valid_motor_command(command.motor, settings))
                    continue;
                ControlFrame frame;
                frame.time_us = command.request_id;
                frame.motion = command.motor;
                frame.motor_position_rad = 12.5F;
                frame.motor_speed_rad_s = -3.5F;
                frame.motor_torque_nm = -0.002F;
                write_packet(encode_motion(frame));
            }
        return 0;
    }
    if (argc == 2 && std::strcmp(argv[1], "emit-invalid") == 0)
    {
        TelemetryFrame frame;
        frame.samples.pendulum.error = frame.samples.pendulum.i2c_error = ESP_OK;
        write_packet(encode_telemetry(frame));
        return 0;
    }
    if (argc == 2 && std::strcmp(argv[1], "echo-telemetry") == 0)
    {
        const std::vector<uint8_t> input{std::istreambuf_iterator<char>(std::cin), {}};
        assert(input.size() > 2 && input.front() == 0 && input.back() == 0);
        uint8_t payload[serial_packet_capacity]{};
        assert(unframe_message(input.data() + 1, input.size() - 2, payload) ==
               BYTES_LENGTH_ENCODER_TELEMETRY);
        EncoderTelemetry message{};
        DecodeEncoderTelemetry(&message, payload + 3);
        uint8_t bytes[BYTES_LENGTH_ENCODER_TELEMETRY]{};
        EncodeEncoderTelemetry(&message, bytes);
        write_packet(frame_message(MSG_TELEMETRY, bytes, sizeof(bytes)));
        return 0;
    }
    if (argc == 2 && std::strcmp(argv[1], "emit") == 0)
    {
        TelemetryFrame frame;
        frame.sequence = UINT32_MAX;
        frame.samples.sequence = 27;
        frame.time_us = 10000000123LL;
        frame.samples.pendulum = {1.0F, 1.05F, 10000000000LL, true, 0, 525, "OK", 0, -1};
        frame.samples.motor = {0.0F, 0.0F, 9999999990LL, false, 259, -1, "CONFIG_READ", -1, -1};
        frame.samples.pendulum.i2c_angle_rad = 1.15F;
        frame.samples.pendulum.i2c_time_us = 10000000050LL;
        frame.samples.pendulum.i2c_valid = true;
        frame.samples.pendulum.i2c_error = ESP_OK;
        frame.samples.pendulum.magnet_status = 0x33;  // Ímã fraco, com leitura disponível.
        frame.samples.motor.i2c_time_us = 9999999995LL;
        frame.samples.motor.i2c_error = ESP_ERR_INVALID_RESPONSE;
        frame.samples.pendulum_missed_periods = 3;
        frame.samples.motor_missed_periods = 7;
        write_packet(encode_telemetry(frame));
        write_packet(encode_diagnostic(frame.samples.motor, ReadMode::ANALOG, true));
        auto settings = BenchSettings{};
        settings.motor_supply_mv = 24000;
        settings.motor_filter_cutoff_hz = 60;
        write_packet(encode_settings(3, 0, 0, settings));
        ControlFrame control;
        control.time_us = 10000000123LL;
        control.state = {-0.05F, 0.2F, -3.0F, 0.004F, true, true, ControlFault::NONE};
        control.calibrated = true;
        control.target_current_a = 0.04F;
        control.current_q_a = 0.039F;
        write_packet(encode_control(control));
        MotorIdentification identification;
        identification.stage = 10;
        identification.progress = 100;
        identification.pole_pairs = 7;
        identification.resistance_mohm = 5300;
        identification.inductance_d_uh = 1200;
        identification.inductance_q_uh = 1300;
        identification.kv_milli = 140000;
        identification.torque_constant_unm_a = 102300;
        write_packet(encode_motor(identification, control.time_us));
        MotorDiagnostic diagnostic;
        diagnostic.time_us = 10000000111LL;
        diagnostic.fault = MotorFault::CURRENT_LIMIT;
        diagnostic.stage = 2;
        diagnostic.error = ESP_ERR_INVALID_STATE;
        diagnostic.sample_age_us = 5200;
        diagnostic.sample_interval_us = 0;
        diagnostic.control_interval_us = 500;
        diagnostic.sample_limit_us = 7500;
        diagnostic.currents_valid = true;
        diagnostic.phase_a_a = 0.27F;
        diagnostic.phase_b_a = -0.16F;
        diagnostic.phase_c_a = -0.11F;
        diagnostic.current_limit_a = 0.25F;
        write_packet(encode_motor_diagnostic(diagnostic));
        MotorDriveDiagnostic drive;
        drive.time_us = 10000000111;
        drive.enable_requested = drive.enable_level = true;
        drive.duty_a = 1100;
        drive.duty_b = drive.duty_c = 986;
        drive.voltage_d_v = 0.5F;
        drive.voltage_q_v = -0.02F;
        drive.previous_sample_time_us = 9999995000;
        drive.previous_angle_rad = 0.2F;
        drive.sample_angle_rad = 0.1F;
        drive.speed_rad_s = -20;
        drive.sample_valid = true;
        write_packet(encode_motor_drive(drive));
        const WireSystemDiagnostic system{
          10000000123, 5, 7, 7, 200000, 180000, 3072, 1500, 1024, 42, 88, 17, 25};
        write_packet(encode_system_diagnostic(system));
        diagnostic.adc_voltage_a_mv = 1785;
        diagnostic.adc_voltage_b_mv = 1730;
        diagnostic.offset_a_mv = diagnostic.offset_b_mv = 1650;
        write_packet(encode_current_sense(diagnostic));
        diagnostic.inductance.axis = 1;
        diagnostic.inductance.status = InductanceStatus::SETTLED;
        diagnostic.inductance.attempts = 8;
        diagnostic.inductance.batches = 0;
        diagnostic.inductance.delay_us = 100;
        diagnostic.inductance.pulse_us = 108;
        diagnostic.inductance.baseline_a = -0.002F;
        diagnostic.inductance.response_a = 0.15F;
        diagnostic.inductance.ratio = 0.93F;
        write_packet(encode_inductance(diagnostic));
        // Rajada de telemetria: último quadro para não deslocar os anteriores.
        // Velocidade e torque acima do limite de 16 bits provam os campos de 32.
        const BurstTelemetry burst{7, 123456, 250, 50000, 75000};
        write_packet(encode_burst(burst));
        const EncoderCalibrationStatus status{CalibrationEncoder::PENDULUM,
                                              CalibrationMode::CENTER,
                                              CalibrationState::COLLECTING,
                                              42,
                                              31,
                                              883,
                                              ESP_OK};
        write_packet(encode_calibration(status, 10000000200LL));
        return 0;
    }
    if (argc == 2 && std::strcmp(argv[1], "echo") == 0)
    {
        const std::vector<uint8_t> input{std::istreambuf_iterator<char>(std::cin), {}};
        SerialCommandParser parser;
        SettingsCommand command;
        for (uint8_t byte : input)
        {
            if (parser.feed(byte, command))
            {
                const uint8_t status =
                  command.action == SettingsAction::CALIBRATION || valid_settings(command.settings)
                    ? 0
                    : 2;
                write_packet(encode_settings(static_cast<uint8_t>(command.action),
                                             command.request_id,
                                             status,
                                             command.settings));
            }
        }
        return 0;
    }
    SerialCommandParser parser;
    SettingsCommand command;
    BenchSettings settings;
    assert(is_wire_action(SettingsAction::GET));
    assert(is_wire_action(SettingsAction::BURST));
    assert(!is_wire_action(SettingsAction::STATUS));
    assert(!is_wire_action(SettingsAction::SAVE_BALANCE));
    for (uint8_t action = 0; action <= 2; ++action)
    {
        const auto packet = command_packet(action, UINT32_MAX, settings);
        assert(feed_packet(parser, packet, command));
        assert(command.request_id == UINT32_MAX && static_cast<uint8_t>(command.action) == action);
        assert(valid_settings(command.settings));
    }
    for (uint8_t action = 4; action <= 12; ++action)
    {
        assert(feed_packet(parser, command_packet(action, 123, settings), command));
        assert(static_cast<uint8_t>(command.action) == action);
    }
    // BURST não exige payload; SAVE_BALANCE é interno e não entra pela serial.
    assert(feed_packet(parser, command_packet(15, 124, settings), command));
    assert(static_cast<uint8_t>(command.action) == static_cast<uint8_t>(SettingsAction::BURST));
    assert(feed_packet(parser, calibration_packet(14, 125, 1, 1, 1), command));
    assert(command.calibration.encoder == CalibrationEncoder::PENDULUM);
    assert(command.calibration.mode == CalibrationMode::CENTER);
    assert(command.calibration.action == CalibrationAction::START);
    assert(feed_packet(parser, calibration_packet(14, 129, 0, 0, 0), command));
    assert(command.calibration.encoder == CalibrationEncoder::MOTOR);
    assert(command.calibration.mode == CalibrationMode::CURVE);
    assert(command.calibration.action == CalibrationAction::CANCEL);
    assert(feed_packet(parser, calibration_packet(14, 131, 1, 0, 2), command));
    assert(command.calibration.action == CalibrationAction::FINISH);
    assert(!feed_packet(parser, command_packet(3, 1, settings), command));
    assert(!feed_packet(parser, command_packet(13, 1, settings), command));
    assert(!feed_packet(parser, command_packet(16, 1, settings), command));
    assert(!feed_packet(parser, command_packet(17, 1, settings), command));
    assert(!feed_packet(parser, command_packet(255, 1, settings), command));
    assert(!feed_packet(parser, calibration_packet(14, 126, 2, 0, 1), command));
    assert(!feed_packet(parser, calibration_packet(14, 127, 1, 2, 1), command));
    assert(!feed_packet(parser, calibration_packet(14, 130, 1, 3, 1), command));
    assert(!feed_packet(parser, calibration_packet(14, 132, 1, 0, 3), command));
    assert(!feed_packet(parser, command_packet(14, 128, settings), command));
    auto packet = command_packet(1, 42, settings);
    packet.data[12] ^= 1;
    assert(!feed_packet(parser, packet, command));
    for (unsigned index = 0; index < 400; ++index)
    {
        assert(!parser.feed(0x55, command));
    }
    assert(feed_packet(parser, command_packet(0, 7, settings), command));
    assert(command.request_id == 7);
    packet = command_packet(0, 8, settings);
    for (std::size_t index = 0; index < packet.length / 2; ++index)
    {
        assert(!parser.feed(packet.data[index], command));
    }
    assert(feed_packet(parser, command_packet(2, 9, settings), command));
    assert(command.request_id == 9);
    settings.motor_supply_mv = 11999;
    assert(feed_packet(parser, command_packet(1, 10, settings), command));
    assert(!valid_settings(command.settings));
    const uint8_t check[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    assert(serial_crc(check, sizeof(check)) == 0x29b1);
}
