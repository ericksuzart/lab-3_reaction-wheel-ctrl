#pragma once

#if defined(ESP_PLATFORM)
#include <esp_attr.h>
#else
#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif
#endif

#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_continuous.h>

#include "control/control_sample.h"
#include "config/motor_command.h"
#include "motor_alignment.h"

// Uma instância, acessada somente por control_task. PWM e ADC não usam a UART.
class MotorDriver
{
   public:
    esp_err_t init(const BenchSettings & initial_settings);
    esp_err_t prepare_settings(const BenchSettings & requested);
    void cancel_settings();
    void apply_settings(const BenchSettings & requested);
    bool restore_alignment(const MotorAlignment & stored);
    const MotorAlignment & get_alignment() const { return alignment; }
    // Os ensaios usam raw_angle_rad da aquisição ativa, seja ADC ou I2C.
    bool calibrate(const AngleSample & sample, int64_t now_us);
    bool measure_rl(const AngleSample & sample, int64_t now_us);
    bool test_drive(const AngleSample & sample, int64_t now_us);
    // Gira o rotor em malha aberta para a bancada calibrar o encoder do motor.
    bool spin(const AngleSample & sample, int64_t now_us);
    bool measure_kv(const AngleSample & sample, int64_t now_us);
    // Armado: ponte ligada com alvo zero, sem exigir Kt nem ganhos do LQR.
    bool arm();
    bool enable();
    IRAM_ATTR void disable();
    IRAM_ATTR void set_torque(float torque_nm);
    bool command_motion(const MotorCommand & command, const AngleSample & sample, int64_t now_us);
    MotorMode get_mode() const { return motion.mode; }
    float get_position_rad() const { return motion_position_rad; }
    float get_speed_rad_s() const { return motion_speed_rad_s; }
    float get_torque_nm() const
    {
        const float direction = motion.mode == MotorMode::DISABLED ? 1.0F :
                                sensor_direction;
        return direction * target_current_a * settings.torque_constant_unm_a / 1000000.0F;
    }
    const MotorCommand & get_motion_command() const { return motion; }
    IRAM_ATTR esp_err_t update(const AngleSample & sample, int64_t now_us);
    bool is_enabled() const { return enabled; }
    bool is_calibrating() const { return calibration_step != 0; }
    bool is_calibrated() const { return calibrated; }
    float get_target_current_a() const { return target_current_a; }
    // Alvo efetivamente entregue ao PI neste tick, após a rampa entre as
    // atualizações do controle (first-order hold). Diverge de
    // get_target_current_a() durante a transição.
    float get_applied_current_a() const { return applied_current_a; }
    float get_current_d_a() const { return current_d_a; }
    float get_current_q_a() const { return current_q_a; }
    const MotorIdentification & get_identification() const { return identification; }
    const MotorDiagnostic & get_diagnostic() const { return diagnostic; }
    const MotorDriveDiagnostic & get_drive_diagnostic() const { return drive_diagnostic; }

   private:
    IRAM_ATTR esp_err_t read_currents(float & phase_a, float & phase_b,
                                     bool offsets_only = false,
                                     int64_t * sample_times_us = nullptr);
    IRAM_ATTR esp_err_t set_voltage(float voltage_d, float voltage_q,
                                   float electrical_angle_rad);
    // Variante usada no laço do FOC: recebe o cosseno/seno já calculados no Park,
    // evitando repetir as duas chamadas trigonométricas no inverso de Park.
    IRAM_ATTR esp_err_t set_voltage_rotation(float voltage_d, float voltage_q,
                                            float cosine, float sine);
    esp_err_t enable_bridge();
    bool start_bridge();
    IRAM_ATTR esp_err_t fail(esp_err_t error, MotorFault fault);
    IRAM_ATTR MotorFault check_sample(const AngleSample & sample, int64_t now_us) const;
    bool valid_sample_interval(int64_t interval_us) const;
    IRAM_ATTR void record_timing(const AngleSample & sample, int64_t now_us);
    IRAM_ATTR void record_bridge();
    IRAM_ATTR bool record_currents(float phase_a, float phase_b);
    bool start_test(const AngleSample & sample, int64_t now_us, unsigned step);
    void reset_inductance_axis();
    esp_err_t update_inductance(float voltage, float electrical, int64_t now_us);
    esp_err_t update_identification(const AngleSample & sample, int64_t now_us);
    IRAM_ATTR void update_motion(const AngleSample & sample);

    // Uma leitura perdida não interrompe o ensaio: a amostra é descartada e a
    // anterior permanece como referência. Só uma sequência longa é falha real.
    static constexpr unsigned max_skipped_samples = 3;

    BenchSettings settings;
    MotorCommand motion;
    MotorAlignment alignment;
    float motion_position_rad = 0;
    float motion_speed_rad_s = 0;
    float velocity_integral_nm = 0;
    AngleSample motion_previous_sample;
    // ADC1 contínuo (DMA) para as correntes: a conversão fica em segundo plano
    // e o tick do FOC só drena os frames prontos, sem busy-wait de ~150 us por
    // canal do controlador RTC oneshot.
    adc_continuous_handle_t adc_handle = nullptr;
    // Buffer de drenagem múltiplo do frame de 4 bytes (2 canais x 2 bytes).
    uint8_t adc_drain_buffer[32]{};
    // Instante da última drenagem, usado para estimar o carimbo das conversões.
    int64_t adc_last_read_us = 0;
    // Última amostra válida: o mesmo tick pode ler as correntes duas vezes
    // (baseline e pulso da identificação de indutância); sem frame novo,
    // reutiliza o valor em vez de falhar.
    int current_raw[2] = {-1, -1};
    int64_t current_time_us[2] = {0, 0};
    int64_t adc_last_sample_us = 0;
    bool current_sample_valid = false;
    adc_cali_handle_t adc_calibration = nullptr;
    adc_cali_handle_t pending_adc_calibration = nullptr;
    adc_channel_t current_channels[2]{};
    float offsets_mv[2]{};
    float offset_sums_mv[2]{};
    unsigned offset_count = 0;
    // Offsets arredondados uma vez, quando a calibração de 128 amostras fecha.
    int16_t offset_a_mv = -1;
    int16_t offset_b_mv = -1;
    // Limite do vetor de tensão em volts, derivado de apply_settings.
    float voltage_limit_v = 0.0F;
    bool initialized = false;
    bool enabled = false;
    bool calibrated = false;
    bool bridge_enabled = false;
    unsigned calibration_step = 0;
    int64_t calibration_start_us = 0;
    int64_t previous_update_us = 0;
    float electrical_zero_rad = 0.0F;
    float sensor_direction = 1.0F;
    float target_current_a = 0.0F;
    // Rampa de corrente no tick do FOC: o alvo final (target_current_a) muda
    // em degraus a cada control_period_us (200 Hz no padrão). O PI e o
    // feedforward R·Iq usam applied_current_a, que interpola linearmente do
    // valor anterior até o novo alvo ao longo desse período. O atraso médio
    // (~meio período) é o mesmo do ZOH, mas sem degraus repetidos em 200 Hz.
    float applied_current_a = 0.0F;
    float ramp_from_current_a = 0.0F;
    float ramp_target_current_a = 0.0F;
    int64_t ramp_start_us = 0;
    // 1/control_period_us: a fração da rampa usa multiplicação (o ESP32 não tem
    // divisão float em hardware) e é recalculada em apply_settings.
    float control_period_inverse_us = 1.0F / 5000.0F;
    float current_d_a = 0.0F;
    float current_q_a = 0.0F;
    float integral_d_v = 0.0F;
    float integral_q_v = 0.0F;
    float calibration_voltage_v = 0.0F;
    float spin_electrical_rate_rad_s = 1.0F;
    float spin_angle_rad = 0.0F;
    float spin_speed_rad_s = 0.0F;
    uint32_t voltage_duties[3]{};
    float applied_voltage_d_v = 0;
    float applied_voltage_q_v = 0;
    MotorIdentification identification;
    MotorDiagnostic diagnostic;
    MotorDriveDiagnostic drive_diagnostic;
    AngleSample previous_sample;
    // Última leitura avaliada, válida ou não, para não contar a mesma amostra
    // descartada em cada ciclo de controle.
    int64_t last_sample_us = 0;
    unsigned skipped_samples = 0;
    float raw_speed_rad_s = 0.0F;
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
};
