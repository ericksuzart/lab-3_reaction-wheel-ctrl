#include "serial_commands.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <iterator>

/**
 * @brief Consome um byte e devolve verdadeiro quando completa um comando válido.
 * @param byte Byte recebido da UART; zero encerra o quadro em montagem.
 * @param[out] command Comando decodificado quando o retorno é verdadeiro.
 * @return Verdadeiro quando o quadro completo é aceito.
 */
bool SerialCommandParser::feed(uint8_t byte, SettingsCommand & command)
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
         size != BYTES_LENGTH_BENCH_MOTOR_COMMAND &&
         size != BYTES_LENGTH_ENCODER_CALIBRATION_COMMAND) ||
        payload[2] != MSG_COMMAND)
    {
        return false;
    }
    BenchCommand header{};
    DecodeBenchCommand(&header, payload + 3);
    const auto action = static_cast<SettingsAction>(header.action);
    // SAVE_BALANCE é interno e STATUS não vem da bancada.
    if (!is_wire_action(action) || size != expected_command_size(action))
    {
        return false;
    }
    command = {};
    command.action = action;
    command.request_id = header.request_id;
    switch (action)
    {
        case SettingsAction::MOTOR:
            decode_motor_command(payload + 3, command);
            return true;
        case SettingsAction::CALIBRATION:
            return decode_calibration_command(payload + 3, command);
        case SettingsAction::SET:
            // SET recebe INVALID na task; GET/SAVE não dependem dos ajustes.
            decode_settings_command(payload + 3, command);
            return true;
        default:
            return true;
    }
}

/**
 * @brief Tamanho do quadro exigido por cada ação que carrega payload próprio.
 * @param action Ação decodificada do cabeçalho do quadro.
 * @return Tamanho do quadro em bytes.
 */
std::size_t SerialCommandParser::expected_command_size(SettingsAction action)
{
    switch (action)
    {
        case SettingsAction::SET:
            return BYTES_LENGTH_BENCH_SETTINGS_COMMAND;
        case SettingsAction::MOTOR:
            return BYTES_LENGTH_BENCH_MOTOR_COMMAND;
        case SettingsAction::CALIBRATION:
            return BYTES_LENGTH_ENCODER_CALIBRATION_COMMAND;
        default:
            return BYTES_LENGTH_BENCH_COMMAND;
    }
}

/**
 * @brief Decodifica o comando manual do motor a partir do cabeçalho do quadro.
 * @param payload Bytes da mensagem do comando no quadro.
 * @param[in,out] command Comando com o movimento decodificado.
 */
void SerialCommandParser::decode_motor_command(uint8_t * payload, SettingsCommand & command)
{
    BenchMotorCommand message{};
    DecodeBenchMotorCommand(&message, payload);
    const auto & value = message.motor;
    command.motor = {static_cast<MotorMode>(value.mode),
                     value.torque_unm,
                     value.speed_mrad_s,
                     value.position_mrad,
                     value.torque_limit_unm,
                     value.speed_limit_mrad_s,
                     value.velocity_kp_micro,
                     value.velocity_ki_micro,
                     value.position_kp_milli};
}

/**
 * @brief Decodifica o comando de calibração e rejeita campos fora da faixa.
 * @param payload Bytes da mensagem do comando no quadro.
 * @param[in,out] command Comando com a calibração decodificada.
 * @return Verdadeiro quando encoder, modo e start estão na faixa.
 */
bool SerialCommandParser::decode_calibration_command(uint8_t * payload, SettingsCommand & command)
{
    EncoderCalibrationCommand message{};
    DecodeEncoderCalibrationCommand(&message, payload);
    if (message.encoder > 1 || message.mode > 1 || message.action > 2)
        return false;
    command.calibration = {static_cast<CalibrationEncoder>(message.encoder),
                           static_cast<CalibrationMode>(message.mode),
                           static_cast<CalibrationAction>(message.action)};
    return true;
}

/**
 * @brief Decodifica os 48 ajustes e as curvas ADC de um SET.
 * @param payload Bytes da mensagem do comando no quadro.
 * @param[in,out] command Comando com os ajustes decodificados.
 */
void SerialCommandParser::decode_settings_command(uint8_t * payload, SettingsCommand & command)
{
    BenchSettingsCommand message{};
    DecodeBenchSettingsCommand(&message, payload);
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
}
