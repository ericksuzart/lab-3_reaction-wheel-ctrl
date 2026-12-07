#include <cassert>
#include <cmath>
#include <complex>
#include <cstdint>
#include <limits>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "filters/low_pass_filter.h"

namespace
{
constexpr uint32_t measurement_block_samples = 20000;

// O filtro armazena e processa em float. As tolerâncias de resposta foram
// medidas no erro real contra a curva analítica: abaixo de 3,5e-7 nos cortes
// usuais e até 2,4e-3 em fc/fs=0,001, onde os polos de ordem alta ficam
// próximos do círculo unitário e o ganho DC de cada seção depende de 1+a1+a2.
std::complex<double> measure_response(LowPassFilter filter,
                                      double normalized_frequency,
                                      double settling_tolerance)
{
    // Blocos de 20000 amostras dão ciclos inteiros nas frequências usadas
    // abaixo, evitando vazamento espectral. O transiente é descartado por
    // blocos: mede-se até dois blocos consecutivos concordarem. Isso cobre
    // ordens altas em cortes pequenos, em que o polo mais lento fica próximo
    // do círculo unitário e leva dezenas de milhares de amostras para decair.
    constexpr uint32_t maximum_blocks = 8;
    std::complex<double> previous{};
    for (uint32_t block = 0; block < maximum_blocks; ++block)
    {
        std::complex<double> response{};
        for (uint32_t offset = 0; offset < measurement_block_samples; ++offset)
        {
            const uint32_t index = block * measurement_block_samples + offset;
            const double phase = 2.0 * M_PI * normalized_frequency * index;
            const float output = filter.process(static_cast<float>(std::cos(phase)));
            assert(std::isfinite(output));
            response +=
              static_cast<double>(output) * std::complex<double>(std::cos(phase), -std::sin(phase));
        }
        response *= 2.0 / static_cast<double>(measurement_block_samples);
        if (block > 0 && std::abs(response - previous) < settling_tolerance)
            return response;
        previous = response;
    }
    assert(false);  // Sem convergência: o settling adaptativo precisa de mais blocos.
    return previous;
}

void test_iir_frequency_response()
{
    struct Parameters
    {
        double cutoff_hz;
        uint32_t period_us;
        // Tolerância da resposta medida com o filtro em float.
        double response_tolerance;
        // Piso de convergência do settling adaptativo. Em fc/fs=0,001 o ruído
        // de arredondamento entre blocos fica em ~1e-5 e nunca chega a 1e-7.
        double settling_tolerance;
    };
    constexpr Parameters cases[] = {{1.0, 1000, 5e-3, 1e-4},
                                    {20.0, 5000, 2e-6, 1e-7},
                                    {45.0, 10000, 2e-6, 1e-7}};
    for (uint32_t order = 1; order <= LowPassFilter::maximum_iir_order; ++order)
    {
        for (const auto & parameters : cases)
        {
            LowPassFilter filter;
            assert(
              filter.configure(FilterType::IIR, order, parameters.cutoff_hz, parameters.period_us));
            const double cutoff = parameters.cutoff_hz * parameters.period_us / 1e6;
            // Butterworth de ordem N: |H|²=1/(1+(tan(pi*f)/tan(pi*fc))^(2N)).
            // O prewarping do projeto coloca -3 dB exatamente no corte pedido.
            assert(std::abs(std::abs(measure_response(filter, cutoff,
                                                      parameters.settling_tolerance)) -
                            M_SQRT1_2) < parameters.response_tolerance);
            for (const double frequency : {cutoff / 2.0, (cutoff + 0.5) / 2.0})
            {
                const double ratio = std::tan(M_PI * frequency) / std::tan(M_PI * cutoff);
                const double expected = 1.0 / std::sqrt(1.0 + std::pow(ratio, 2.0 * order));
                assert(std::abs(std::abs(measure_response(filter, frequency,
                                                          parameters.settling_tolerance)) -
                                expected) < parameters.response_tolerance);
            }
        }
    }
}

void test_book_example_response()
{
    // Exemplo 11.2 do livro (Ibrahim & Ibrahim): Butterworth de 2ª ordem com
    // corte 100 Hz e fs=1000 Hz (Cap. 11 §11.4.1, passos 1..7). O livro publica
    // H(z)=(0.067+0.135 z^-1+0.067 z^-2)/(1-1.1429 z^-1+0.4127 z^-2); o
    // Exemplo 11.3 confirma os mesmos valores com o MATLAB butter
    // (0.0675/0.1349/0.0675 e -1.1430/0.4128). O arredondamento de 0.067
    // (exato 0.067455) desloca a magnitude em até ~3e-3; 5e-3 cobre o
    // arredondamento em todos os pontos comparados.
    constexpr double b0 = 0.067;
    constexpr double b1 = 0.135;
    constexpr double b2 = 0.067;
    constexpr double a1 = -1.1429;
    constexpr double a2 = 0.4127;
    constexpr double tolerance = 5e-3;
    LowPassFilter filter;
    assert(filter.configure(FilterType::IIR, 2, 100.0, 1000));
    for (const double frequency : {0.01, 0.02, 0.05, 0.1, 0.15, 0.2, 0.25, 0.3})
    {
        const auto unit_delay = std::polar(1.0, -2.0 * M_PI * frequency);
        const auto expected =
          std::abs((b0 + b1 * unit_delay + b2 * unit_delay * unit_delay) /
                   (1.0 + a1 * unit_delay + a2 * unit_delay * unit_delay));
        const double measured = std::abs(measure_response(filter, frequency, 1e-7));
        assert(std::abs(measured - expected) < tolerance);
    }
}

void test_fir_cutoff_and_linear_phase()
{
    struct Parameters
    {
        uint32_t order;
        double cutoff;
    };
    constexpr Parameters cases[] = {{3, 0.22},
                                    {4, 0.30},
                                    {8, 0.10},
                                    {15, 0.10},
                                    {16, 0.05},
                                    {32, 0.025},
                                    {63, 0.10},
                                    {64, 0.025}};
    for (const auto & parameters : cases)
    {
        LowPassFilter filter;
        assert(filter.configure(FilterType::FIR, parameters.order, parameters.cutoff * 1000, 1000));
        const auto response = measure_response(filter, parameters.cutoff, 1e-9);
        assert(std::abs(std::abs(response) - M_SQRT1_2) < 5e-7);
        // Simetria dos coeficientes implica atraso order/2, inclusive meio
        // período para ordens ímpares. Retirar essa fase deixa resposta real;
        // a tolerância de 2e-7 cobre o erro residual em float.
        const auto delay_correction = std::polar(1.0, M_PI * parameters.cutoff * parameters.order);
        const auto corrected = response * delay_correction;
        assert(std::abs(corrected.imag()) < 2e-7);
        assert(std::abs(corrected.real() - M_SQRT1_2) < 5e-7);
        assert(std::abs(measure_response(filter, (parameters.cutoff + 0.5) / 2.0, 1e-9)) <
               M_SQRT1_2);

        filter.reset();
        assert(filter.process(0.0) == 0.0);
        std::vector<double> impulse;
        for (uint32_t index = 0; index <= parameters.order; ++index)
            impulse.push_back(filter.process(index == 0 ? 1.0 : 0.0));
        // Os coeficientes simétricos ficam idênticos após a conversão para
        // float; a margem cobre arredondamento de algumas unidades de epsilon.
        for (uint32_t index = 0; index <= parameters.order; ++index)
            assert(std::abs(impulse[index] - impulse[parameters.order - index]) < 5e-7);
        for (uint32_t index = 0; index < 10; ++index) assert(filter.process(0.0) == 0.0);
    }
}

void test_validation_and_preserved_configuration()
{
    for (const auto type : {FilterType::IIR, FilterType::FIR})
    {
        const uint32_t order = type == FilterType::IIR ? 2 : 16;
        for (const double cutoff : {0.0,
                                    -1.0,
                                    500.0,
                                    501.0,
                                    std::numeric_limits<double>::infinity(),
                                    std::numeric_limits<double>::quiet_NaN()})
            assert(!LowPassFilter::can_configure(type, order, cutoff, 1000));
        assert(!LowPassFilter::can_configure(type, order, 10.0, 0));
        assert(!LowPassFilter::can_configure(type, 0, 100.0, 1000));
    }
    assert(!LowPassFilter::can_configure(static_cast<FilterType>(3), 2, 100.0, 1000));
    assert(LowPassFilter::can_configure(FilterType::IIR, LowPassFilter::maximum_iir_order,
                                        100.0, 1000));
    assert(!LowPassFilter::can_configure(FilterType::IIR, LowPassFilter::maximum_iir_order + 1,
                                         100.0, 1000));
    assert(!LowPassFilter::can_configure(FilterType::FIR, 65, 100.0, 1000));
    assert(!LowPassFilter::can_configure(FilterType::FIR, 2, 100.0, 1000));
    assert(!LowPassFilter::can_configure(FilterType::FIR, 8, 10.0, 1000));
    assert(!LowPassFilter::can_configure(FilterType::FIR, 15, 490.0, 1000));

    LowPassFilter filter;
    assert(filter.configure(FilterType::IIR, 3, 100.0, 1000));
    for (int index = 0; index < 15; ++index) filter.process(index % 3);
    LowPassFilter unchanged = filter;
    assert(!filter.configure(FilterType::FIR, 4, 1.0, 1000));
    for (int index = 0; index < 50; ++index)
        assert(filter.process(index % 7) == unchanged.process(index % 7));
}

void test_dc_reset_and_invalid_samples()
{
    for (const auto type : {FilterType::IIR, FilterType::FIR})
    {
        const uint32_t last_order =
          type == FilterType::IIR ? LowPassFilter::maximum_iir_order : 64;
        const uint32_t first_order = type == FilterType::IIR ? 1 : 8;
        for (uint32_t order = first_order; order <= last_order; ++order)
        {
            LowPassFilter filter;
            assert(filter.configure(type, order, 100.0, 1000));
            assert(filter.process(73.25) == 73.25);
            // Em float o repouso de DC acumula alguns ulps em 73,25 (~9e-6 por
            // operação); a tolerância de 5e-4 cobre o acúmulo nas ordens 1..3.
            for (int index = 0; index < 1000; ++index)
                assert(std::abs(filter.process(73.25) - 73.25) < 5e-4);
            LowPassFilter uninterrupted = filter;
            const double previous = filter.process(std::numeric_limits<double>::quiet_NaN());
            assert(std::abs(previous - 73.25) < 5e-4);
            assert(filter.process(std::numeric_limits<double>::infinity()) == previous);
            assert(filter.process(12.0) == uninterrupted.process(12.0));
            filter.reset();
            assert(filter.process(-42.75) == -42.75);
            for (int index = 0; index < 100; ++index)
                assert(std::abs(filter.process(-42.75) + 42.75) < 5e-4);
        }
    }
}

void test_orders_and_stability()
{
    for (uint32_t order = 2; order <= 64; ++order)
    {
        for (const double cutoff : {1.0, 10.0, 25.0, 100.0, 220.0, 300.0, 490.0})
        {
            LowPassFilter filter;
            const bool feasible =
              LowPassFilter::can_configure(FilterType::FIR, order, cutoff, 1000);
            assert(filter.configure(FilterType::FIR, order, cutoff, 1000) == feasible);
        }
    }

    // IIR: 1..3 aceitas nos cortes típicos; 0, 4 e 11 rejeitadas. A decisão
    // ímpar/par cobre a seção de 1ª ordem das ordens ímpares.
    assert(LowPassFilter::maximum_iir_order == 3);
    for (uint32_t order = 1; order <= 3; ++order)
    {
        for (const double cutoff : {1.0, 10.0, 25.0, 100.0, 220.0, 300.0, 490.0})
            assert(LowPassFilter::can_configure(FilterType::IIR, order, cutoff, 1000));
        for (const double cutoff : {1.0, 20.0, 100.0, 490.0})
        {
            LowPassFilter filter;
            assert(filter.configure(FilterType::IIR, order, cutoff, 1000));
            assert(filter.process(0.0) == 0.0);
            for (uint32_t index = 0; index < 200000; ++index)
            {
                const double input = index < 100000 ? (index % 2 == 0 ? 1.0 : -1.0) : 0.0;
                const double output = filter.process(input);
                assert(std::isfinite(output));
                assert(std::abs(output) < 2.0);
            }
            assert(std::abs(filter.process(0.0)) < 1e-10);
        }
    }
    // A 3ª ordem ocupa duas seções (uma de 1ª ordem e uma de 2ª ordem),
    // exigindo capacidade para duas entradas em sections_.
    LowPassFilter third_order;
    assert(third_order.configure(FilterType::IIR, 3, 100.0, 1000));
    for (uint32_t index = 0; index < 10000; ++index)
        assert(std::isfinite(third_order.process(index % 2 == 0 ? 1.0 : -1.0)));
    assert(!LowPassFilter::can_configure(FilterType::IIR, 0, 100.0, 1000));
    assert(!LowPassFilter::can_configure(FilterType::IIR, 4, 100.0, 1000));
    assert(!LowPassFilter::can_configure(FilterType::IIR, 11, 100.0, 1000));
}

void test_no_filter_bypass()
{
    // FilterType::NONE é o bypass usado para comparar o equilíbrio sem filtro.
    LowPassFilter filter;
    assert(LowPassFilter::can_configure(FilterType::NONE, 1, 10.0, 1000));
    assert(LowPassFilter::can_configure(FilterType::NONE, 64, 490.0, 1000));
    assert(!LowPassFilter::can_configure(FilterType::NONE, 0, 10.0, 1000));
    assert(filter.configure(FilterType::NONE, 1, 10.0, 1000));
    for (int index = 0; index < 1000; ++index)
    {
        const float value = index % 2 == 0 ? 12.5F : -12.5F;
        assert(filter.process(value) == value);
    }
    // Voltar para IIR filtra de novo; voltar para NONE volta ao bypass puro.
    assert(filter.configure(FilterType::IIR, 1, 10.0, 1000));
    assert(filter.process(0.0F) == 0.0F);
    const float filtered = filter.process(10.0F);
    assert(filtered > 0.0F && filtered < 10.0F);
    assert(filter.configure(FilterType::NONE, 1, 10.0, 1000));
    assert(filter.process(10.0F) == 10.0F);
}

void test_unconfigured_filter()
{
    static_assert(std::is_trivially_copyable<LowPassFilter>::value,
                  "O driver prepara e troca configurações por cópia sem alocação");
    static_assert(std::is_same<decltype(std::declval<LowPassFilter &>().process(0.0F)), float>::value,
                  "O caminho quente do filtro usa float, sem soft-float de double");
    LowPassFilter filter;
    assert(filter.process(std::numeric_limits<double>::quiet_NaN()) == 0.0);
    assert(filter.process(4.5) == 4.5);
    assert(filter.process(-2.25) == -2.25);
    assert(filter.process(std::numeric_limits<double>::infinity()) == -2.25);
}
}  // namespace

int main(int argument_count, char ** arguments)
{
    const std::string selected = argument_count > 1 ? arguments[1] : "all";
    if (selected == "all" || selected == "iir")
        test_iir_frequency_response();
    if (selected == "all" || selected == "book")
        test_book_example_response();
    if (selected == "all" || selected == "fir")
        test_fir_cutoff_and_linear_phase();
    if (selected == "all" || selected == "validation")
        test_validation_and_preserved_configuration();
    if (selected == "all" || selected == "dc")
        test_dc_reset_and_invalid_samples();
    if (selected == "all" || selected == "stability")
        test_orders_and_stability();
    if (selected == "all" || selected == "none")
        test_no_filter_bypass();
    if (selected == "all" || selected == "unconfigured")
        test_unconfigured_filter();
}
