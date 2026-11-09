#pragma once

#include <array>
#include <cstdint>

enum class FilterType : uint32_t
{
    IIR,
    FIR
};

// IIR Butterworth (ordens 1..10) em cascata de seções ou FIR sinc com janela
// Hamming (ordens 2..64). O corte é o ponto de meia potência (-3,0103 dB), com
// ganho unitário em DC. Cada chamada representa um período nominal; o chamador
// faz reset após lacunas.
class LowPassFilter
{
   public:
    static constexpr uint32_t maximum_fir_order = 64;
    // Ordem máxima do IIR: 5 seções de 2ª ordem (ou uma de 1ª + quatro de 2ª).
    static constexpr uint32_t maximum_iir_order = 10;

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
    // Forma direta II transposta, conforme o algoritmo da seção de 2ª ordem do
    // livro (Cap. 13 §13.4.1); a primeira ordem usa só b0, b1 e a1.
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

    // Projeto do IIR por transformação bilinear com prewarping (k=tan(pi*f_norm))
    // e cascata de seções: ordem ímpar usa uma seção de 1ª ordem, H(s)=1/(s+1),
    // seguida de seções de 2ª ordem; ordem par usa só seções de 2ª ordem.
    // Livro: Ibrahim & Ibrahim, "Practical Audio DSP Projects with the ESP32",
    // Cap. 11 §11.4.1 (bilinear/prewarping) e §11.8.2 (cascata); Cap. 13 §13.3
    // (cascata para qualquer ordem) e §13.4.1 (algoritmo da seção).
    bool design_iir(uint32_t order, double normalized_cutoff);
    bool design_fir(uint32_t order, double normalized_cutoff);
    void prime(double value);

    FilterType type_ = FilterType::IIR;
    std::array<Section, maximum_iir_order / 2> sections_{};
    std::array<double, maximum_fir_order + 1> coefficients_{};
    std::array<double, maximum_fir_order + 1> history_{};
    uint32_t section_count_ = 0;
    uint32_t tap_count_ = 0;
    uint32_t history_index_ = 0;
    double last_output_ = 0.0;
    bool configured_ = false;
    bool initialized_ = false;
};
