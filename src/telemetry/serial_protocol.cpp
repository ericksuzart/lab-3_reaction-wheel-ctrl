#include "serial_protocol.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

static int32_t wire_error(bool valid, esp_err_t error)
{
    // Uma amostra inválida nunca pode virar válida ao omitir a flag redundante.
    return !valid && error == ESP_OK ? ESP_ERR_INVALID_STATE : error;
}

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

SerialPacket encode_diagnostic(const AngleSample & sample, ReadMode mode, bool motor)
{
    static constexpr const char * stages[] = {"INIT",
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
                                              "ADC_SATURATED"};
    uint8_t stage = 0;
    for (std::size_t index = 0; index < sizeof(stages) / sizeof(stages[0]); ++index)
    {
        if (std::strcmp(sample.stage, stages[index]) == 0)
        {
            stage = static_cast<uint8_t>(index);
            break;
        }
    }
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
    std::copy(settings.motor_adc_correction_mv.begin(), settings.motor_adc_correction_mv.end(),
              message.settings.motor_adc_correction_mv);
    std::copy(settings.pendulum_adc_correction_mv.begin(), settings.pendulum_adc_correction_mv.end(),
              message.settings.pendulum_adc_correction_mv);
    uint8_t payload[BYTES_LENGTH_SETTINGS_SNAPSHOT]{};
    EncodeSettingsSnapshot(&message, payload);
    return frame_message(MSG_SETTINGS, payload, sizeof(payload));
}

static int32_t wire_signed(float value, double scale)
{
    if (!std::isfinite(value))
        return 0;
    const double scaled = std::clamp(value * scale,
                                     static_cast<double>(std::numeric_limits<int32_t>::min()),
                                     static_cast<double>(std::numeric_limits<int32_t>::max()));
    return static_cast<int32_t>(std::lround(scaled));
}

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

SerialPacket encode_motion(const ControlFrame & frame)
{
    const auto & command = frame.motion;
    MotionTelemetry message{static_cast<uint64_t>(frame.time_us),
        {static_cast<uint8_t>(command.mode), command.torque_unm, command.speed_mrad_s,
         command.position_mrad, command.torque_limit_unm, command.speed_limit_mrad_s,
         command.velocity_kp_micro, command.velocity_ki_micro, command.position_kp_milli},
        wire_signed(frame.motor_position_rad, 1000), wire_signed(frame.motor_speed_rad_s, 1000),
        wire_signed(frame.motor_torque_nm, 1000000)};
    uint8_t payload[BYTES_LENGTH_MOTION_TELEMETRY]{};
    EncodeMotionTelemetry(&message, payload);
    return frame_message(MSG_MOTION, payload, sizeof(payload));
}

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

SerialPacket encode_system_diagnostic(WireSystemDiagnostic diagnostic)
{
    uint8_t payload[BYTES_LENGTH_WIRE_SYSTEM_DIAGNOSTIC]{};
    EncodeWireSystemDiagnostic(&diagnostic, payload);
    return frame_message(MSG_SYSTEM_DIAGNOSTIC, payload, sizeof(payload));
}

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

SerialPacket encode_burst(const BurstTelemetry & burst)
{
    BurstTelemetry message = burst;
    uint8_t payload[BYTES_LENGTH_BURST_TELEMETRY]{};
    EncodeBurstTelemetry(&message, payload);
    return frame_message(MSG_BURST, payload, sizeof(payload));
}

SerialPacket encode_balance(const ControlFrame & frame)
{
    BalanceTelemetry message{};
    message.time_us = frame.time_us;
    message.reference_urad = wire_signed(frame.state.balance_reference_rad, 1000000);
    message.validated_reference_urad = wire_signed(frame.state.balance_validated_reference_rad, 1000000);
    message.wheel_mean_urad_s = wire_signed(frame.state.balance_wheel_mean_rad_s, 1000000);
    message.wheel_rms_urad_s = wire_signed(frame.state.balance_wheel_rms_rad_s, 1000000);
    message.phase = frame.state.balance_phase;
    message.save_state = frame.balance_save_state;
    message.save_error = frame.balance_save_error;
    uint8_t payload[BYTES_LENGTH_BALANCE_TELEMETRY]{};
    EncodeBalanceTelemetry(&message, payload);
    return frame_message(MSG_BALANCE, payload, sizeof(payload));
}
