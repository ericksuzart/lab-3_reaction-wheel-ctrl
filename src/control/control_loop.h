#pragma once

#include <esp_timer.h>

#include <array>

#include "control/LqrController.h"
#include "control/MotorController.h"
#include "firmware/firmware_channels.h"
#include "telemetry/burst_capture.h"

#if defined(ESP_PLATFORM)
#include "sdkconfig.h"
#endif

struct FirmwareSettings;

// Período do FOC e do laço de controle (configurado via Kconfig/sdkconfig).
#ifndef CONTROL_TICK_US
#ifdef CONFIG_CONTROL_TICK_US
#define CONTROL_TICK_US CONFIG_CONTROL_TICK_US
#else
#define CONTROL_TICK_US 100
#endif
#endif
inline constexpr int64_t control_tick_us = CONTROL_TICK_US;

class ControlLoop
{
   public:
    explicit ControlLoop(FirmwareChannels & shared);
    void init(const FirmwareSettings & initial);
    bool step();
    void wait_next_tick(bool active);

   private:
    enum class AutonomousLqr
    {
        INHIBITED,
        WAITING_FOR_LIFT,
        WAITING_FOR_CAPTURE,
        ACTIVE
    };

    void request_calibration_cancel();
    void complete_balance_save();
    void handle_stop_request();
    void handle_acquisition_reply(int64_t now_us);
    bool heartbeat_ok(int64_t now_us) const;
    bool enable_lqr();
    void try_autonomous_lqr(int64_t now_us);
    bool prepare_settings_command(const SettingsCommand & command);
    bool handle_calibration_command(const SettingsCommand & command, int64_t now_us);
    bool handle_save_or_disable();
    bool handle_active_command(const SettingsCommand & command, int64_t now_us);
    void send_command_reply(const SettingsCommand & command, bool applied);
    void handle_control_command(int64_t now_us);
    bool handle_connection_timeout(int64_t now_us);
    void update_motor(int64_t now_us);
    void publish_control_frame(int64_t now_us,
                               const BalanceCalibration & learned_balance,
                               bool balance_dirty);
    void record_control_work(int64_t work_started_us);

    FirmwareChannels & channels;
    BenchSettings settings;
    LqrController controller;
    MotorController motor;
    std::array<BalanceCalibration, 2> saved_balance{};
    BalanceCalibration submitted_balance;
    unsigned submitted_balance_mode = 0;
    uint32_t balance_generation = 0;
    uint32_t balance_pending_generation = 0;
    esp_err_t last_balance_save_error = ESP_OK;
    bool balance_save_requested = false;
    esp_err_t driver_error = ESP_OK;
    bool driver_initialized = false;
    bool applying_settings = false;
    bool calibration_active = false;
    bool stop_inhibit = false;
    unsigned work_measure_skip_ticks = 0;
    bool armed = false;
    AutonomousLqr autonomous_lqr = AutonomousLqr::INHIBITED;
    int64_t capture_since_us = 0;
    EncoderSamples samples;
    int64_t controller_not_before_us = 0;
    uint32_t missed_periods = 0;
    int64_t last_wake_us = 0;
    int64_t next_telemetry_us = 0;
    int64_t last_wdt_feed_us = 0;
    BurstCapture burst;
    esp_timer_handle_t timer = nullptr;
};
