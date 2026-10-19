#pragma once

#include <array>
#include <cstdint>

enum class FilterType : uint32_t
{
    IIR,
    FIR
};

// IIR Butterworth (ordens 1..3) ou FIR sinc com janela Hamming (ordens 2..64).
// O corte é o ponto de meia potência (-3,0103 dB), com ganho unitário em DC.
// Cada chamada representa um período nominal; o chamador faz reset após lacunas.
class LowPassFilter
{
   public:
    static constexpr uint32_t maximum_fir_order = 64;

    static bool can_configure(FilterType type,
                              uint32_t order,
                              double cutoff_hz,
                              uint32_t sample_period_us);

    // Uma configuração inválida conserva os coeficientes e o estado anteriores.
    bool configure(FilterType type, uint32_t order, double cutoff_hz, uint32_t sample_period_us);
    void reset();

    // O primeiro ponto preenche o histórico, evitando um transiente artificial.
    // Entradas não finitas são ignoradas e retornam a última saída válida.
    double process(double value);

   private:
    struct Section
    {
        double b0 = 0.0;
        double b1 = 0.0;
        double b2 = 0.0;
        double a1 = 0.0;
        double a2 = 0.0;
        double state_1 = 0.0;
        double state_2 = 0.0;
    };

    bool design_iir(uint32_t order, double normalized_cutoff);
    bool design_fir(uint32_t order, double normalized_cutoff);
    void prime(double value);

    FilterType type_ = FilterType::IIR;
    std::array<Section, 2> sections_{};
    std::array<double, maximum_fir_order + 1> coefficients_{};
    std::array<double, maximum_fir_order + 1> history_{};
    uint32_t section_count_ = 0;
    uint32_t tap_count_ = 0;
    uint32_t history_index_ = 0;
    double last_output_ = 0.0;
    bool configured_ = false;
    bool initialized_ = false;
};
