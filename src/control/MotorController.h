#pragma once

#if defined(ESP_PLATFORM)
#include <esp_attr.h>
#else
#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif
#endif

#include "config/motor_command.h"
#include "control/control_sample.h"
#include "encoders/angle_sample.h"
#include "motor/MotorCalibration.h"
#include "motor/MotorDriver.h"
#include "motor/motor_alignment.h"

// Coordena hardware, FOC, movimento e calibração. Aplica as proteções de
// amostra, giro, corrente e prazos.
class MotorController
{
   public:
    // Ciclo de vida e ajustes.
    esp_err_t init(const BenchSettings & initial_settings);
    esp_err_t prepare_settings(const BenchSettings & requested);
    void cancel_settings();
    void apply_settings(const BenchSettings & requested);
    bool restore_alignment(const MotorAlignment & stored);
    const MotorAlignment & get_alignment() const { return calibration.get_alignment(); }

    // Operação normal e movimento manual.
    bool arm();
    bool enable();
    IRAM_ATTR void disable();
    IRAM_ATTR esp_err_t update(const AngleSample & sample, int64_t now_us);
    IRAM_ATTR void set_torque(float torque_nm);
    bool command_motion(const MotorCommand & command, const AngleSample & sample, int64_t now_us);

    // Ensaios de identificação e calibração.
    bool calibrate(const AngleSample & sample, int64_t now_us);
    bool measure_rl(const AngleSample & sample, int64_t now_us);
    bool test_drive(const AngleSample & sample, int64_t now_us);
    bool spin(const AngleSample & sample, int64_t now_us);
    bool measure_kv(const AngleSample & sample, int64_t now_us);

    // Consulta do movimento e do acionamento.
    const MotorCommand & get_motion_command() const { return motion; }
    float get_position_rad() const { return motion_position_rad; }
    float get_speed_rad_s() const { return motion_speed_rad_s; }
    IRAM_ATTR float get_torque_nm() const;  // Estimativa pela corrente alvo e Kt.
    float get_target_current_a() const { return foc_target_current_a; }
    float get_applied_current_a() const { return foc_applied_current_a; }
    float get_current_d_a() const { return foc_current_d_a; }
    float get_current_q_a() const { return foc_current_q_a; }
    bool is_enabled() const { return enabled; }
    bool is_calibrating() const { return calibration.is_active(); }
    bool is_calibrated() const { return calibration.is_calibrated(); }
    bool current_offsets_ready() const { return driver.offsets_ready(); }

    // Diagnóstico e resultado da identificação.
    const MotorIdentification & get_identification() const
    {
        return calibration.get_identification();
    }
    const MotorDiagnostic & get_diagnostic() const { return diagnostic; }
    const MotorDriveDiagnostic & get_drive_diagnostic() const { return drive_diagnostic; }

   private:
    bool start_test(const AngleSample & sample, int64_t now_us, CalibrationStage stage);
    bool start_bridge();
    IRAM_ATTR esp_err_t fail(esp_err_t error, MotorFault fault);

    // Amostra, prazos e diagnóstico do ciclo.
    IRAM_ATTR MotorFault check_sample(const AngleSample & sample, int64_t now_us) const;
    IRAM_ATTR bool valid_sample_interval(int64_t interval_us) const;
    IRAM_ATTR void record_timing(const AngleSample & sample, int64_t now_us);
    IRAM_ATTR esp_err_t validate_sample(
      const AngleSample & sample, int64_t now_us, bool active, bool first_instance, bool & stop);
    IRAM_ATTR esp_err_t integrate_sample(
      const AngleSample & sample, int64_t now_us, bool active, bool first_instance, bool & stop);
    IRAM_ATTR esp_err_t handle_sample_gap(
      const AngleSample & sample, int64_t now_us, bool active, bool first_instance, bool & stop);

    static constexpr unsigned max_skipped_samples = 3;

    // Laço FOC em corrente.
    void apply_foc_settings(const BenchSettings & requested);
    void reset_foc();
    void set_foc_direction(float direction) { foc_sensor_direction = direction; }
    IRAM_ATTR void set_foc_torque(float torque_nm, bool enabled);
    IRAM_ATTR void update_foc_currents(float phase_a, float phase_b, float electrical_angle_rad);
    IRAM_ATTR esp_err_t update_foc(MotorDriver & driver, int64_t now_us, int64_t elapsed_us);
    IRAM_ATTR float get_foc_torque_nm(float direction) const;
    IRAM_ATTR bool is_foc_voltage_saturated() const;

    // Modos manuais de torque, velocidade e posição sobre amostras aceitas.
    void apply_motion_settings(const BenchSettings & requested);
    void reset_motion();
    bool is_motion_active() const { return motion.mode != MotorMode::DISABLED; }
    void set_motion_command(const MotorCommand & command,
                            const AngleSample & sample,
                            bool starting);
    IRAM_ATTR bool update_motion(const AngleSample & sample,
                                 float raw_speed_rad_s,
                                 bool voltage_saturated,
                                 float & torque_nm);

    // Ajustes ativos e estado do acionamento.
    BenchSettings settings;
    MotorDriver driver;
    MotorCalibration calibration;
    bool enabled = false;

    // Laço FOC: limites, ganhos, alvo, integradores, rampa e ângulo do ciclo.
    float foc_torque_limit_nm = 0.0F;
    float foc_current_limit_a = 0.0F;
    float foc_torque_constant_nm_a = 0.0F;
    float foc_inverse_torque_constant_a_nm = 0.0F;
    float wheel_limit_rad_s = 0.0F;
    int64_t max_valid_sample_interval_us = 0;
    float foc_current_kp = 0.0F;
    float foc_current_ki = 0.0F;
    float foc_resistance_ohm = 0.0F;
    float foc_target_current_a = 0.0F;
    float foc_applied_current_a = 0.0F;
    float foc_current_d_a = 0.0F;
    float foc_current_q_a = 0.0F;
    float foc_integral_d_v = 0.0F;
    float foc_integral_q_v = 0.0F;
    float foc_ramp_from_current_a = 0.0F;
    float foc_ramp_target_current_a = 0.0F;
    int64_t foc_ramp_start_us = 0;
    int64_t foc_ramp_period_us = 5000;
    float foc_control_period_inverse_us = 1.0F / 5000.0F;
    float foc_voltage_limit_v = 0.0F;
    float foc_sensor_direction = 1.0F;
    float foc_cosine = 0.0F;
    float foc_sine = 0.0F;
    float foc_applied_voltage_d_v = 0.0F;
    float foc_applied_voltage_q_v = 0.0F;

    // Modos manuais: referência, posição multivoltas e integrador de velocidade.
    MotorCommand motion;
    float motion_torque_constant_nm_a = 0.0F;
    float motion_current_limit_a = 0.0F;
    float motion_rate_cutoff_hz = 0.0F;
    float motion_position_rad = 0;
    float motion_speed_rad_s = 0.0F;
    float motion_integral_nm = 0;
    AngleSample motion_previous_sample;

    // Amostra e prazos do ciclo.
    AngleSample previous_sample;
    int64_t last_sample_us = 0;
    int64_t previous_update_us = 0;
    unsigned skipped_samples = 0;
    float raw_speed_rad_s = 0.0F;
    float foc_extrapolation_speed_rad_s = 0.0F;
    float foc_speed_filter_weight = 1.0F;

    // Diagnóstico publicado ao fim de cada ciclo.
    MotorDiagnostic diagnostic;
    MotorDriveDiagnostic drive_diagnostic;
};
