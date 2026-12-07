#pragma once

#include <cstdint>

#include "config/bench_settings.h"
#include "control/control_sample.h"
#include "encoders/angle_sample.h"
#include "motor/motor_alignment.h"

class MotorDriver;

// Etapas dos ensaios, publicadas em MotorIdentification.
enum class CalibrationStage : uint8_t
{
    IDLE = 0,
    READY = 1,
    ALIGN_HOLD = 2,
    ALIGN_FORWARD = 3,
    ALIGN_RETURN = 4,
    ALIGNED = 5,
    MEASURE_RESISTANCE = 6,
    MEASURE_INDUCTANCE_D = 7,
    MEASURE_INDUCTANCE_Q = 8,
    MEASURE_KV = 9,
    MEASURED = 10,
    FAILED = 11,
    CANCELED = 12,
    DRIVE_TEST = 13,
    DRIVE_TEST_DONE = 14,
    SPIN_ENCODER = 15,
    SPIN_ENCODER_DONE = 16,
};

// Etapas que regulam a tensão de alinhamento.
constexpr bool is_alignment_stage(CalibrationStage stage)
{
    switch (stage)
    {
        case CalibrationStage::ALIGN_HOLD:
        case CalibrationStage::ALIGN_FORWARD:
        case CalibrationStage::ALIGN_RETURN:
            return true;
        default:
            return false;
    }
}

// Etapas de medição de R/L com o rotor parado.
constexpr bool is_rl_measurement_stage(CalibrationStage stage)
{
    switch (stage)
    {
        case CalibrationStage::MEASURE_RESISTANCE:
        case CalibrationStage::MEASURE_INDUCTANCE_D:
        case CalibrationStage::MEASURE_INDUCTANCE_Q:
            return true;
        default:
            return false;
    }
}

// Alinhamento elétrico, identificação R/L/KV, spin e teste de acionamento.
// Mantém etapa, resultados e acumuladores; usa o MotorDriver para excitar a ponte.
class MotorCalibration
{
   public:
    void apply_settings(const BenchSettings & requested);
    bool restore_alignment(const MotorAlignment & stored);
    const MotorAlignment & get_alignment() const { return alignment; }
    bool is_calibrated() const { return calibrated; }
    float get_sensor_direction() const { return sensor_direction; }
    bool is_active() const { return step != CalibrationStage::IDLE; }
    bool is_drive_test() const { return step == CalibrationStage::DRIVE_TEST; }
    bool is_finished() const { return finished; }
    MotorFault get_fault() const { return last_fault; }
    uint8_t get_stage() const { return static_cast<uint8_t>(step); }
    const MotorIdentification & get_identification() const { return identification; }

    // Início e preparação dos ensaios.
    void begin(CalibrationStage stage, int64_t now_us);
    void begin_timing(int64_t now_us);
    void start_alignment_test();
    void start_drive_test();
    void start_kv_test(int64_t now_us);
    void mark_offsets_ready(bool alignment_valid);

    // Dados do ciclo de controle usados pelo ensaio (inline para o caminho quente em IRAM).
    void add_travel(double difference_rad) { travel_rad += difference_rad; }
    void record_speed(float speed_rad_s, int64_t interval_us)
    {
        if (step != CalibrationStage::SPIN_ENCODER)
            return;
        const float weight =
          static_cast<float>(interval_us) / (100000.0F + static_cast<float>(interval_us));
        spin_speed_rad_s += weight * (speed_rad_s - spin_speed_rad_s);
    }
    float electrical_angle(float angle_rad) const
    {
        return sensor_direction * static_cast<float>(identification.pole_pairs) * angle_rad -
               electrical_zero_rad;
    }

    esp_err_t update(MotorDriver & driver,
                     const AngleSample & sample,
                     int64_t now_us,
                     int64_t control_interval_us,
                     float current_d_a,
                     float current_q_a,
                     MotorDiagnostic & diagnostic);

    // Encerramento do ensaio ativo.
    void cancel();
    void fail(esp_err_t error);

    static uint32_t encoder_signature(const BenchSettings & settings);
    static uint32_t legacy_encoder_signature(const BenchSettings & settings, ReadMode mode);

   private:
    void finish(CalibrationStage stage, uint8_t progress);
    void reset_inductance_axis();
    unsigned select_inductance_channel(bool q_axis, float electrical, float & projection) const;
    esp_err_t read_inductance_baseline(MotorDriver & driver,
                                       unsigned channel,
                                       float projection,
                                       MotorDiagnostic & diagnostic);
    bool wait_voltage_loaded(const MotorDriver & driver, int64_t command_us) const;
    esp_err_t measure_inductance_pulse(MotorDriver & driver,
                                       bool q_axis,
                                       float voltage,
                                       float electrical,
                                       unsigned channel,
                                       float projection,
                                       MotorDiagnostic & diagnostic);
    esp_err_t process_inductance_batch(bool q_axis, float voltage, MotorDiagnostic & diagnostic);
    esp_err_t finish_inductance_axis(bool q_axis, MotorDiagnostic & diagnostic);
    esp_err_t update_inductance(MotorDriver & driver,
                                int64_t now_us,
                                float voltage,
                                float electrical,
                                MotorDiagnostic & diagnostic);

    // Corpos dos ensaios despachados por update().
    void ramp_calibration_voltage(const MotorDiagnostic & diagnostic,
                                  float voltage,
                                  int64_t control_interval_us);
    esp_err_t run_drive_test(MotorDriver & driver, int64_t elapsed_us);
    esp_err_t run_spin_encoder(MotorDriver & driver,
                               int64_t elapsed_us,
                               int64_t control_interval_us);
    esp_err_t run_alignment(MotorDriver & driver,
                            const AngleSample & sample,
                            int64_t elapsed_us,
                            MotorDiagnostic & diagnostic);
    esp_err_t run_rl_measurement(MotorDriver & driver,
                                 int64_t now_us,
                                 int64_t elapsed_us,
                                 float voltage,
                                 float electrical,
                                 float current_d_a,
                                 MotorDiagnostic & diagnostic);
    esp_err_t run_kv_measurement(MotorDriver & driver,
                                 int64_t now_us,
                                 int64_t elapsed_us,
                                 float voltage,
                                 float electrical,
                                 float current_q_a);

    // Ajustes derivados necessários depois do apply_settings.
    uint32_t alignment_voltage_mv = 0;
    int32_t configured_pole_pairs = 0;
    uint32_t encoder_signature_value = 0;
    uint32_t legacy_analog_signature_value = 0;
    uint32_t legacy_i2c_signature_value = 0;
    MotorAlignment alignment;
    MotorIdentification identification;
    float electrical_zero_rad = 0.0F;
    float sensor_direction = 1.0F;
    bool calibrated = false;

    // Etapa e acumuladores dos ensaios.
    CalibrationStage step = CalibrationStage::IDLE;
    int64_t calibration_start_us = 0;
    float calibration_voltage_v = 0.0F;
    double travel_rad = 0.0;
    double forward_travel_rad = 0.0;
    double alignment_start_rad = 0;
    double alignment_sum_rad = 0;
    unsigned alignment_count = 0;
    int64_t alignment_last_sample_us = 0;
    double test_sum = 0.0;
    double test_phase_b_sum = 0.0;
    unsigned test_count = 0;
    int64_t next_test_us = 0;
    float spin_electrical_rate_rad_s = 1.0F;
    float spin_angle_rad = 0.0F;
    float spin_speed_rad_s = 0.0F;
    unsigned inductance_delay_us = 100;
    unsigned inductance_attempts = 0;
    unsigned inductance_batch_count = 0;
    unsigned inductance_batches = 0;
    double inductance_baseline_sum = 0;
    double inductance_response_sum = 0;
    double inductance_time_sum = 0;
    double inductance_ratio_square_sum = 0;
    double inductance_square_sum = 0;
    double window_start_rad = 0.0;
    float previous_window_speed = 0.0F;
    bool finished = false;
    MotorFault last_fault = MotorFault::NONE;
};
