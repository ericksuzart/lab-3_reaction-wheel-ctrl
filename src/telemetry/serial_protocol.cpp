#include "serial_protocol.h"

#include <algorithm>
#include <cmath>
#include <cstring>

static EncoderReading wire_reading(const AngleSample & sample)
{
    return {static_cast<uint64_t>(sample.time_us),
            static_cast<uint32_t>(std::lround(sample.angle_rad * 1000000.0)),
            static_cast<uint32_t>(std::lround(sample.raw_angle_rad * 1000000.0)),
            static_cast<uint8_t>(sample.valid),
            sample.error,
            static_cast<int16_t>(sample.voltage_mv),
            {static_cast<uint64_t>(sample.i2c_time_us),
             static_cast<uint32_t>(std::lround(sample.i2c_angle_rad * 1000000.0)),
             static_cast<uint8_t>(sample.i2c_valid),
             sample.i2c_error,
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
                                              "ANGLE_READ"};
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
    uint8_t payload[BYTES_LENGTH_SETTINGS_SNAPSHOT]{};
    EncodeSettingsSnapshot(&message, payload);
    return frame_message(MSG_SETTINGS, payload, sizeof(payload));
}
