#pragma once

#include <array>
#include <cstdint>

#include "config/bench_settings.h"
#include "encoders/angle_sample.h"

enum class CalibrationEncoder : uint8_t
{
    MOTOR,
    PENDULUM
};

enum class CalibrationMode : uint8_t
{
    CURVE,   // Volta completa, por setores de 10°, com alinhamento rígido I2C.
    CENTER,  // Refinamento local, por setores de 1° perto do centro.
};

enum class CalibrationState : uint8_t
{
    IDLE,
    COLLECTING,
    READY,
    APPLIED,
    ERROR
};

enum class CalibrationAction : uint8_t
{
    CANCEL,  // Descarta a coleta sem aplicar.
    START,   // Inicia a coleta.
    FINISH   // Conclui agora a coleta atual, se a cobertura permitir.
};

struct EncoderCalibrationRequest
{
    CalibrationEncoder encoder = CalibrationEncoder::MOTOR;
    CalibrationMode mode = CalibrationMode::CURVE;
    CalibrationAction action = CalibrationAction::START;
};

struct EncoderCalibrationStatus
{
    CalibrationEncoder encoder = CalibrationEncoder::MOTOR;
    CalibrationMode mode = CalibrationMode::CURVE;
    CalibrationState state = CalibrationState::IDLE;
    uint8_t progress = 0;
    uint16_t coverage_deg = 0;
    uint32_t samples = 0;
    int32_t error = 0;
};

// Sinais internos entre a task de controle e a aquisição.
struct EncoderCalibrationSignal
{
    EncoderCalibrationRequest request{};
};

struct EncoderCalibrationResult
{
    esp_err_t error = ESP_OK;
};

// Coleta, cálculo e aplicação da calibração do encoder: curva completa com 31
// correções e alinhamento rígido médio contra a referência I2C, e refinamento
// local perto do centro. A aquisição alimenta as amostras; o cálculo ocorre
// quando a cobertura termina ou no timeout. Só o comando SAVE grava na NVS.
class EncoderCalibration
{
   public:
    enum class Event : uint8_t
    {
        NONE,
        READY,
        APPLIED,
        FAILED,
        CANCELED
    };

    // Ponto medido da curva; detalhe do .cpp compartilhado com os testes.
    struct Point
    {
        float fraction = 0.0F;
        float voltage = 0.0F;
    };

    // Inicia a coleta com o conjunto ativo. Devolve falso para combinações
    // inválidas e deixa o diagnóstico em get_status().error.
    bool start(const EncoderCalibrationRequest & request,
               const BenchSettings & settings,
               int64_t now_us);
    Event update(const EncoderSamples & samples, int64_t now_us);
    Event cancel();
    Event confirm_applied(esp_err_t error);
    // Pede para fechar a coleta no próximo update(), sem esperar a cobertura
    // total de 180° (o anteparo da haste limita o curso).
    void request_finish() { finish_requested = true; }

    bool is_active() const
    {
        return state == CalibrationState::COLLECTING || state == CalibrationState::READY;
    }
    bool is_collecting() const { return state == CalibrationState::COLLECTING; }
    CalibrationEncoder encoder() const { return request.encoder; }
    CalibrationMode mode() const { return request.mode; }
    const EncoderCalibrationStatus & get_status() const { return status; }
    const BenchSettings & proposed_settings() const { return proposed; }

    // Coletas por modo; a máquina de estados escolhe uma. Os testes as
    // exercitam isoladamente, por isso continuam públicas.
    void begin_curve(const BenchSettings & settings, bool motor, bool near_center);
    bool add_curve(const AngleSample & sample);
    bool ready_curve() const;
    uint8_t progress_curve() const;
    uint16_t coverage_curve_deg() const;
    uint32_t samples_curve() const { return curve_sample_count; }
    esp_err_t calculate_curve(BenchSettings & proposed);

   private:
    struct Bin
    {
        float fraction_sum = 0.0F;
        float voltage_sum = 0.0F;
        uint16_t count = 0;
    };

    static constexpr unsigned curve_max_bins = 360;
    static constexpr unsigned curve_full_bins = 36;

    Event fail(esp_err_t error);
    esp_err_t calculate();
    void refresh_status();

    // Etapas da curva e alinhamento rígido médio.
    unsigned curve_collect_points() const;
    uint16_t curve_coverage(unsigned count) const;
    bool curve_ready_full(unsigned count) const;
    bool curve_ready_center(unsigned count) const;
    esp_err_t curve_calculate_full(BenchSettings & proposed);
    esp_err_t curve_calculate_center(BenchSettings & proposed);

    // Máquina de estados e conjunto proposto.
    EncoderCalibrationRequest request;
    EncoderCalibrationStatus status;
    BenchSettings proposed;
    CalibrationState state = CalibrationState::IDLE;
    int64_t started_us = 0;
    int64_t timeout_us = 0;
    bool finish_requested = false;

    // Coleta da curva: setores, pontos e cobertura.
    BenchSettings curve_settings;
    bool curve_motor = false;
    bool curve_near_center = false;
    std::array<Bin, curve_max_bins> curve_bins{};
    mutable std::array<Point, curve_max_bins> curve_points{};
    std::array<uint16_t, curve_max_bins> curve_forward_counts{};
    std::array<uint16_t, curve_max_bins> curve_backward_counts{};
    uint32_t curve_sample_count = 0;
    bool curve_has_previous = false;
    int64_t curve_previous_time_us = 0;
    float curve_previous_angle_rad = 0.0F;
    double curve_travel_rad = 0.0;
    double curve_minimum_travel_rad = 0.0;
    double curve_maximum_travel_rad = 0.0;
};
