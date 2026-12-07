#include "serial_protocol.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

/**
 * @brief Garante que a amostra inválida leve um erro diferente de zero.
 * @param valid Indica se a leitura foi validada pelo driver.
 * @param error Código de erro da operação.
 * @return Erro original ou ESP_ERR_INVALID_STATE quando a flag indica falha sem código.
 */
static int32_t wire_error(bool valid, esp_err_t error)
{
    // Uma amostra inválida nunca pode virar válida ao omitir a flag redundante.
    return !valid && error == ESP_OK ? ESP_ERR_INVALID_STATE : error;
}

/**
 * @brief Converte a amostra e sua referência para as unidades do protocolo.
 * @param sample Amostra angular usada na operação.
 * @return Leitura serializável com ângulos em microrradianos.
 */
static EncoderReading wire_reading(const AngleSample & sample)
{
    return {static_cast<uint64_t>(sample.time_us),
            static_cast<uint32_t>(std::lround(sample.angle_rad * 1000000.0)),
            static_cast<uint32_t>(std::lround(sample.raw_angle_rad * 1000000.0)),
            wire_error(sample.valid, sample.error),
            static_cast<int16_t>(sample.voltage_mv),
            {static_cast<uint64_t>(sample.i2c_time_us),
             static_cast<uint32_t>(std::lround(sample.i2c_angle_rad * 1000000.0)),
             wire_error(sample.i2c_valid, sample.i2c_error),
             static_cast<int16_t>(sample.magnet_status)}};
}

/**
 * @brief Serializa os ângulos dos encoders e a contagem de períodos perdidos.
 * @param frame Quadro recebido da tarefa produtora.
 * @return Quadro binário de telemetria dos encoders.
 */
SerialPacket encode_telemetry(const TelemetryFrame & frame)
{
    const EncoderSamples & samples = frame.samples;
    EncoderTelemetry message{frame.sequence,
                             samples.sequence,
                             static_cast<uint64_t>(frame.time_us),
                             static_cast<uint8_t>(samples.read_mode),
                             wire_reading(samples.pendulum),
                             wire_reading(samples.motor),
                             samples.pendulum_missed_periods,
                             samples.motor_missed_periods};
    uint8_t payload[BYTES_LENGTH_ENCODER_TELEMETRY]{};
    EncodeEncoderTelemetry(&message, payload);
    return frame_message(MSG_TELEMETRY, payload, sizeof(payload));
}

/**
 * @brief Converte o nome da etapa do encoder para o código do protocolo.
 * @param stage Nome da etapa publicado pelo driver.
 * @return Código na ordem do esquema Bitproto; zero (INIT) quando o nome é desconhecido.
 */
static uint8_t encoder_stage_code(const char * stage)
{
    struct Entry
    {
        const char * name;
        uint8_t code;
    };
    // A ordem dos códigos é o contrato do campo EncoderStatus.stage.
    static constexpr Entry stages[] = {{"INIT", 0},
                                       {"OK", 1},
                                       {"CONFIG_READ", 2},
                                       {"CONFIG_WRITE", 3},
                                       {"CONFIG_VERIFY", 4},
                                       {"SETTLING", 5},
                                       {"ADC", 6},
                                       {"STATUS_READ", 7},
                                       {"MAGNET", 8},
                                       {"ANGLE_READ", 9},
                                       {"ADC_RANGE", 10},
                                       {"ADC_SATURATED", 11}};
    for (const Entry & entry : stages)
    {
        if (std::strcmp(stage, entry.name) == 0)
            return entry.code;
    }
    return 0;
}

/**
 * @brief Serializa a etapa, a configuração e o erro de um encoder.
 * @param sample Amostra angular usada na operação.
 * @param mode Modo de leitura ativo dos encoders.
 * @param motor Verdadeiro para o encoder do motor e falso para o da haste.
 * @return Quadro binário de diagnóstico do encoder.
 */
SerialPacket encode_diagnostic(const AngleSample & sample, ReadMode mode, bool motor)
{
    const uint8_t stage = encoder_stage_code(sample.stage);
    EncoderStatus message{static_cast<uint8_t>(motor),
                          static_cast<uint64_t>(sample.time_us),
                          static_cast<uint8_t>(mode),
                          stage,
                          sample.error,
                          static_cast<int16_t>(sample.config_register),
                          static_cast<int16_t>(sample.magnet_status)};
    uint8_t payload[BYTES_LENGTH_ENCODER_STATUS]{};
    EncodeEncoderStatus(&message, payload);
    return frame_message(MSG_DIAGNOSTIC, payload, sizeof(payload));
}

/**
 * @brief Serializa os ajustes confirmados e o resultado do pedido.
 * @param action Identificador da ação pedida pela bancada.
 * @param request_id Identificador atribuído ao pedido pela bancada.
 * @param status Código de resultado do pedido.
 * @param settings Ajustes a usar na operação.
 * @return Quadro binário de ajustes.
 */
SerialPacket encode_settings(uint8_t action,
                             uint32_t request_id,
                             uint8_t status,
                             const BenchSettings & settings)
{
    SettingsSnapshot message{};
    message.request_id = request_id;
    message.action = action;
    message.status = status;
    message.settings.read_mode = static_cast<uint8_t>(settings.read_mode);
    const auto values = settings_values(settings);
    std::copy(values.begin(), values.end(), message.settings.values);
    std::copy(settings.motor_adc_correction_mv.begin(),
              settings.motor_adc_correction_mv.end(),
              message.settings.motor_adc_correction_mv);
    std::copy(settings.pendulum_adc_correction_mv.begin(),
              settings.pendulum_adc_correction_mv.end(),
              message.settings.pendulum_adc_correction_mv);
    uint8_t payload[BYTES_LENGTH_SETTINGS_SNAPSHOT]{};
    EncodeSettingsSnapshot(&message, payload);
    return frame_message(MSG_SETTINGS, payload, sizeof(payload));
}

/**
 * @brief Converte unidades e arredonda o valor no intervalo assinado de 32 bits.
 * @param value Valor de entrada da operação.
 * @param scale Fator de conversão para a unidade transmitida.
 * @return Valor saturado ou zero para uma entrada não finita.
 */
static int32_t wire_signed(float value, double scale)
{
    if (!std::isfinite(value))
        return 0;
    const double scaled = std::clamp(value * scale,
                                     static_cast<double>(std::numeric_limits<int32_t>::min()),
                                     static_cast<double>(std::numeric_limits<int32_t>::max()));
    return static_cast<int32_t>(std::lround(scaled));
}

/**
 * @brief Serializa o estado estimado, o torque e as correntes do controle.
 * @param frame Quadro recebido da tarefa produtora.
 * @return Quadro binário de estado do controle.
 */
SerialPacket encode_control(const ControlFrame & frame)
{
    ControlTelemetry message{};
    message.time_us = frame.time_us;
    message.enabled = frame.state.enabled;
    message.calibrating = frame.calibrating;
    message.calibrated = frame.calibrated;
    message.state_ready = frame.state.ready;
    message.fault = static_cast<uint8_t>(frame.state.fault);
    message.driver_error = frame.driver_error;
    message.pendulum_angle_urad = wire_signed(frame.state.pendulum_angle_rad, 1000000.0);
    message.pendulum_speed_urad_s = wire_signed(frame.state.pendulum_speed_rad_s, 1000000.0);
    message.wheel_speed_urad_s = wire_signed(frame.state.wheel_speed_rad_s, 1000000.0);
    message.torque_unm = wire_signed(frame.state.torque_nm, 1000000.0);
    message.target_current_ma = wire_signed(frame.target_current_a, 1000.0);
    message.current_d_ma = wire_signed(frame.current_d_a, 1000.0);
    message.current_q_ma = wire_signed(frame.current_q_a, 1000.0);
    message.missed_periods = frame.missed_periods;
    uint8_t payload[BYTES_LENGTH_CONTROL_TELEMETRY]{};
    EncodeControlTelemetry(&message, payload);
    return frame_message(MSG_CONTROL, payload, sizeof(payload));
}

/**
 * @brief Serializa referência manual, posição, velocidade e torque atuais.
 * @param frame Quadro recebido da tarefa produtora.
 * @return Quadro binário de movimento.
 */
SerialPacket encode_motion(const ControlFrame & frame)
{
    const auto & command = frame.motion;
    MotionTelemetry message{static_cast<uint64_t>(frame.time_us),
                            {static_cast<uint8_t>(command.mode),
                             command.torque_unm,
                             command.speed_mrad_s,
                             command.position_mrad,
                             command.torque_limit_unm,
                             command.speed_limit_mrad_s,
                             command.velocity_kp_micro,
                             command.velocity_ki_micro,
                             command.position_kp_milli},
                            wire_signed(frame.motor_position_rad, 1000),
                            wire_signed(frame.motor_speed_rad_s, 1000),
                            wire_signed(frame.motor_torque_nm, 1000000)};
    uint8_t payload[BYTES_LENGTH_MOTION_TELEMETRY]{};
    EncodeMotionTelemetry(&message, payload);
    return frame_message(MSG_MOTION, payload, sizeof(payload));
}

/**
 * @brief Serializa os resultados e a etapa de identificação do motor.
 * @param identification Resultados e etapa atual da identificação do motor.
 * @param time_us Instante da identificação em microssegundos.
 * @return Quadro binário de identificação.
 */
SerialPacket encode_motor(const MotorIdentification & identification, int64_t time_us)
{
    WireMotorIdentification message{};
    message.time_us = time_us;
    message.stage = identification.stage;
    message.progress = identification.progress;
    message.error = identification.error;
    message.pole_pairs = identification.pole_pairs;
    message.resistance_mohm = identification.resistance_mohm;
    message.inductance_d_uh = identification.inductance_d_uh;
    message.inductance_q_uh = identification.inductance_q_uh;
    message.kv_milli = identification.kv_milli;
    message.torque_constant_unm_a = identification.torque_constant_unm_a;
    uint8_t payload[BYTES_LENGTH_WIRE_MOTOR_IDENTIFICATION]{};
    EncodeWireMotorIdentification(&message, payload);
    return frame_message(MSG_MOTOR, payload, sizeof(payload));
}

/**
 * @brief Serializa falhas, prazos e correntes da ponte.
 * @param diagnostic Dados medidos e estado de diagnóstico.
 * @return Quadro binário de diagnóstico do motor.
 */
SerialPacket encode_motor_diagnostic(const MotorDiagnostic & diagnostic)
{
    WireMotorDiagnostic message{};
    message.time_us = diagnostic.time_us;
    message.fault = static_cast<uint8_t>(diagnostic.fault);
    message.stage = diagnostic.stage;
    message.error = diagnostic.error;
    message.sample_age_us = diagnostic.sample_age_us;
    message.sample_interval_us = diagnostic.sample_interval_us;
    message.control_interval_us = diagnostic.control_interval_us;
    message.sample_limit_us = diagnostic.sample_limit_us;
    message.currents_valid = diagnostic.currents_valid;
    message.phase_a_ua = wire_signed(diagnostic.phase_a_a, 1000000.0);
    message.phase_b_ua = wire_signed(diagnostic.phase_b_a, 1000000.0);
    message.phase_c_ua = wire_signed(diagnostic.phase_c_a, 1000000.0);
    message.current_limit_ua = wire_signed(diagnostic.current_limit_a, 1000000.0);
    uint8_t payload[BYTES_LENGTH_WIRE_MOTOR_DIAGNOSTIC]{};
    EncodeWireMotorDiagnostic(&message, payload);
    return frame_message(MSG_MOTOR_DIAGNOSTIC, payload, sizeof(payload));
}

/**
 * @brief Serializa o nível de habilitação, o PWM e a última leitura do motor.
 * @param diagnostic Dados medidos e estado de diagnóstico.
 * @return Quadro binário do acionamento.
 */
SerialPacket encode_motor_drive(const MotorDriveDiagnostic & diagnostic)
{
    WireMotorDriveDiagnostic message{};
    message.time_us = diagnostic.time_us;
    message.enable_requested = diagnostic.enable_requested;
    message.enable_level = diagnostic.enable_level;
    message.duty_a = diagnostic.duty_a;
    message.duty_b = diagnostic.duty_b;
    message.duty_c = diagnostic.duty_c;
    message.voltage_d_mv = wire_signed(diagnostic.voltage_d_v, 1000);
    message.voltage_q_mv = wire_signed(diagnostic.voltage_q_v, 1000);
    message.previous_sample_time_us = diagnostic.previous_sample_time_us;
    message.previous_angle_urad = wire_signed(diagnostic.previous_angle_rad, 1000000);
    message.sample_angle_urad = wire_signed(diagnostic.sample_angle_rad, 1000000);
    message.speed_urad_s = wire_signed(diagnostic.speed_rad_s, 1000000);
    message.sample_valid = diagnostic.sample_valid;
    uint8_t payload[BYTES_LENGTH_WIRE_MOTOR_DRIVE_DIAGNOSTIC]{};
    EncodeWireMotorDriveDiagnostic(&message, payload);
    return frame_message(MSG_MOTOR_DRIVE, payload, sizeof(payload));
}

/**
 * @brief Serializa reset, memória e tempos de trabalho das tarefas.
 * @param diagnostic Dados medidos e estado de diagnóstico.
 * @return Quadro binário de diagnóstico do sistema.
 */
SerialPacket encode_system_diagnostic(WireSystemDiagnostic diagnostic)
{
    uint8_t payload[BYTES_LENGTH_WIRE_SYSTEM_DIAGNOSTIC]{};
    EncodeWireSystemDiagnostic(&diagnostic, payload);
    return frame_message(MSG_SYSTEM_DIAGNOSTIC, payload, sizeof(payload));
}

/**
 * @brief Serializa as tensões de leitura e os offsets de corrente.
 * @param diagnostic Dados medidos e estado de diagnóstico.
 * @return Quadro binário de medição de corrente.
 */
SerialPacket encode_current_sense(const MotorDiagnostic & diagnostic)
{
    WireCurrentSenseDiagnostic message{};
    message.time_us = diagnostic.time_us;
    message.currents_valid = diagnostic.currents_valid;
    message.adc_voltage_a_mv = diagnostic.adc_voltage_a_mv;
    message.adc_voltage_b_mv = diagnostic.adc_voltage_b_mv;
    message.offset_a_mv = diagnostic.offset_a_mv;
    message.offset_b_mv = diagnostic.offset_b_mv;
    uint8_t payload[BYTES_LENGTH_WIRE_CURRENT_SENSE_DIAGNOSTIC]{};
    EncodeWireCurrentSenseDiagnostic(&message, payload);
    return frame_message(MSG_CURRENT_SENSE, payload, sizeof(payload));
}

/**
 * @brief Serializa as medidas e o resultado dos pulsos de indutância.
 * @param diagnostic Dados medidos e estado de diagnóstico.
 * @return Quadro binário do ensaio de indutância.
 */
SerialPacket encode_inductance(const MotorDiagnostic & diagnostic)
{
    const auto & pulse = diagnostic.inductance;
    WireInductanceDiagnostic message{};
    message.time_us = diagnostic.time_us;
    message.axis = pulse.axis;
    message.status = static_cast<uint8_t>(pulse.status);
    message.attempts = pulse.attempts;
    message.batches = pulse.batches;
    message.delay_us = pulse.delay_us;
    message.pulse_us = pulse.pulse_us;
    message.baseline_ua = wire_signed(pulse.baseline_a, 1e6);
    message.response_ua = wire_signed(pulse.response_a, 1e6);
    message.ratio_ppm = wire_signed(pulse.ratio, 1e6);
    uint8_t payload[BYTES_LENGTH_WIRE_INDUCTANCE_DIAGNOSTIC]{};
    EncodeWireInductanceDiagnostic(&message, payload);
    return frame_message(MSG_INDUCTANCE, payload, sizeof(payload));
}

/**
 * @brief Serializa uma amostra da rajada de alta taxa.
 * @param burst Amostra de alta taxa capturada no ciclo de controle.
 * @return Quadro binário de rajada.
 */
SerialPacket encode_burst(const BurstTelemetry & burst)
{
    BurstTelemetry message = burst;
    uint8_t payload[BYTES_LENGTH_BURST_TELEMETRY]{};
    EncodeBurstTelemetry(&message, payload);
    return frame_message(MSG_BURST, payload, sizeof(payload));
}

/**
 * @brief Serializa estado, progresso e erro da calibração dos encoders.
 * @param status Estado publicado pela máquina de calibração.
 * @param time_us Instante da publicação em microssegundos.
 * @return Quadro binário de calibração.
 */
SerialPacket encode_calibration(const EncoderCalibrationStatus & status, int64_t time_us)
{
    EncoderCalibrationTelemetry message{};
    message.time_us = static_cast<uint64_t>(time_us);
    message.encoder = static_cast<uint8_t>(status.encoder);
    message.mode = static_cast<uint8_t>(status.mode);
    message.state = static_cast<uint8_t>(status.state);
    message.progress = status.progress;
    message.coverage_deg = status.coverage_deg;
    message.samples = status.samples;
    message.error = status.error;
    uint8_t payload[BYTES_LENGTH_ENCODER_CALIBRATION_TELEMETRY]{};
    EncodeEncoderCalibrationTelemetry(&message, payload);
    return frame_message(MSG_CALIBRATION, payload, sizeof(payload));
}

/**
 * @brief Serializa as referências e o estado de gravação do equilíbrio.
 * @param frame Quadro recebido da tarefa produtora.
 * @return Quadro binário de equilíbrio adaptativo.
 */
SerialPacket encode_balance(const ControlFrame & frame)
{
    BalanceTelemetry message{};
    message.time_us = frame.time_us;
    message.reference_urad = wire_signed(frame.state.balance_reference_rad, 1000000);
    message.validated_reference_urad =
      wire_signed(frame.state.balance_validated_reference_rad, 1000000);
    message.wheel_mean_urad_s = wire_signed(frame.state.balance_wheel_mean_rad_s, 1000000);
    message.wheel_rms_urad_s = wire_signed(frame.state.balance_wheel_rms_rad_s, 1000000);
    message.phase = frame.state.balance_phase;
    message.save_state = frame.balance_save_state;
    message.save_error = frame.balance_save_error;
    uint8_t payload[BYTES_LENGTH_BALANCE_TELEMETRY]{};
    EncodeBalanceTelemetry(&message, payload);
    return frame_message(MSG_BALANCE, payload, sizeof(payload));
}
