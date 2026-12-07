#pragma once

#if defined(ESP_PLATFORM)
#include <esp_attr.h>
#else
#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif
#endif

#include <array>
#include <cstdint>

enum class FilterType : uint32_t
{
    IIR,
    FIR,
    NONE
};

class LowPassFilter
{
   public:
    // Limites de projeto.
    static constexpr uint32_t maximum_fir_order = 64;
    // Ordem máxima do IIR: até 2 seções (uma de 1ª ordem + uma de 2ª ordem).
    static constexpr uint32_t maximum_iir_order = 3;

    // Consulta e configuração.
    static bool can_configure(FilterType type,
                              uint32_t order,
                              double cutoff_hz,
                              uint32_t sample_period_us);
    bool configure(FilterType type, uint32_t order, double cutoff_hz, uint32_t sample_period_us);
    void reset();

    // Processamento por amostra.
    IRAM_ATTR float process(float value);

   private:
    // Seção em forma direta II transposta.
    struct Section
    {
        float b0 = 0.0F;
        float b1 = 0.0F;
        float b2 = 0.0F;
        float a1 = 0.0F;
        float a2 = 0.0F;
        float state_1 = 0.0F;
        float state_2 = 0.0F;
    };

    // Projeto dos coeficientes.
    bool design_iir(uint32_t order, double normalized_cutoff);
    bool design_fir(uint32_t order, double normalized_cutoff);
    IRAM_ATTR void prime(float value);

    // Configuração ativa.
    FilterType type_ = FilterType::IIR;
    bool configured_ = false;
    bool initialized_ = false;

    // Coeficientes e estado do IIR em cascata.
    std::array<Section, (maximum_iir_order + 1) / 2> sections_{};
    uint32_t section_count_ = 0;

    // Coeficientes e histórico do FIR.
    std::array<float, maximum_fir_order + 1> coefficients_{};
    std::array<float, maximum_fir_order + 1> history_{};
    uint32_t tap_count_ = 0;
    uint32_t history_index_ = 0;

    // Última saída válida.
    float last_output_ = 0.0F;
};
