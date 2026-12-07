#pragma once

#include <esp_timer.h>

#include "encoders/AS5600_driver.h"
#include "encoders/encoder_calibration.h"
#include "firmware/firmware_channels.h"

class EncoderAcquisition
{
   public:
    EncoderAcquisition(const FirmwareChannels & shared,
                       AS5600_driver & motor,
                       AS5600_driver & pendulum,
                       EncoderCalibration & calibration);

    void init(const BenchSettings & initial_settings);
    void step();
    void wait_for_next_acquisition() const;

   private:
    static void acquisition_tick(void * argument);
    void publish_angle(AS5600_driver & encoder, AngleSample & sample);
    bool apply_encoder_settings(const BenchSettings & requested);
    void publish_calibration_status();
    void receive_settings_command();
    void receive_calibration_command();
    void receive_calibration_result();
    void service_encoders() const;
    void refresh_calibration_reference();
    void update_calibration();
    void publish_pending_reply();
    void publish_telemetry();

    const FirmwareChannels & channels;
    AS5600_driver & motor_encoder;
    AS5600_driver & pendulum_encoder;
    EncoderCalibration & encoder_calibration;
    TaskHandle_t task_handle = nullptr;
    BenchSettings settings;
    EncoderSamples samples;
    int64_t next_motor_us = 0;
    int64_t next_pendulum_us = 0;
    int64_t next_telemetry_us = 0;
    uint32_t telemetry_sequence = 0;
    uint32_t telemetry_missed_periods = 0;
    int64_t next_calibration_status_us = 0;
    bool reply_pending = false;
    SettingsReply pending_reply{};
    esp_timer_handle_t timer = nullptr;
};
