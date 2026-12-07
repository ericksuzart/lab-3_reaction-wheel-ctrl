#pragma once

#include "config/bench_settings.h"
#include "control/control_sample.h"
#include "encoders/encoder_calibration.h"
#include "telemetry/serial_framing.h"

SerialPacket encode_telemetry(const TelemetryFrame & frame);
SerialPacket encode_diagnostic(const AngleSample & sample, ReadMode mode, bool motor);
SerialPacket encode_settings(uint8_t action,
                             uint32_t request_id,
                             uint8_t status,
                             const BenchSettings & settings);

SerialPacket encode_control(const ControlFrame & frame);
SerialPacket encode_motion(const ControlFrame & frame);
SerialPacket encode_balance(const ControlFrame & frame);
SerialPacket encode_motor(const MotorIdentification & identification, int64_t time_us);

SerialPacket encode_motor_diagnostic(const MotorDiagnostic & diagnostic);
SerialPacket encode_motor_drive(const MotorDriveDiagnostic & diagnostic);
SerialPacket encode_system_diagnostic(WireSystemDiagnostic diagnostic);
SerialPacket encode_current_sense(const MotorDiagnostic & diagnostic);
SerialPacket encode_inductance(const MotorDiagnostic & diagnostic);
SerialPacket encode_burst(const BurstTelemetry & burst);
SerialPacket encode_calibration(const EncoderCalibrationStatus & status, int64_t time_us);
