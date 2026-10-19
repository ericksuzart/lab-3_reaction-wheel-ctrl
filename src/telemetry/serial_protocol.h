#pragma once

#include "encoders/angle_sample.h"
#include "serial_commands.h"

SerialPacket encode_telemetry(const TelemetryFrame & frame);
SerialPacket encode_diagnostic(const AngleSample & sample, ReadMode mode, bool motor);
SerialPacket encode_settings(uint8_t action,
                             uint32_t request_id,
                             uint8_t status,
                             const BenchSettings & settings);
