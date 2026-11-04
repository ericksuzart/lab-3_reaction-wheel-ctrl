#include <cassert>
#include <cmath>
#include <complex>
#include <cstdint>
#include <limits>
#include <string>
#include <type_traits>
#include <vector>

#include "filters/low_pass_filter.h"

namespace
{
std::complex<double> measure_response(LowPassFilter filter, double normalized_frequency)
{
    // Janelas com ciclos inteiros nas frequências usadas abaixo evitam
    // vazamento espectral; descartar o início elimina o transiente real.
    constexpr uint32_t settling_samples = 20000;
    constexpr uint32_t measured_samples = 20000;
    std::complex<double> response{};
    for (uint32_t index = 0; index < settling_samples + measured_samples; ++index)
    {
        const double phase = 2.0 * M_PI * normalized_frequency * index;
        const double output = filter.process(std::cos(phase));
        assert(std::isfinite(output));
        if (index >= settling_samples)
            response += output * std::complex<double>(std::cos(phase), -std::sin(phase));
    }
    return 2.0 * response / static_cast<double>(measured_samples);
}

void test_iir_frequency_response()
{
    struct Parameters
    {
        double cutoff_hz;
        uint32_t period_us;
    };
    constexpr Parameters cases[] = {{1.0, 1000}, {20.0, 5000}, {45.0, 10000}};
    for (uint32_t order = 1; order <= 3; ++order)
    {
        for (const auto & parameters : cases)
        {
            LowPassFilter filter;
            assert(
              filter.configure(FilterType::IIR, order, parameters.cutoff_hz, parameters.period_us));
            const double cutoff = parameters.cutoff_hz * parameters.period_us / 1e6;
            assert(std::abs(std::abs(measure_response(filter, cutoff)) - M_SQRT1_2) < 1e-8);
            for (const double frequency : {cutoff / 2.0, (cutoff + 0.5) / 2.0})
            {
                const double ratio = std::tan(M_PI * frequency) / std::tan(M_PI * cutoff);
                const double expected = 1.0 / std::sqrt(1.0 + std::pow(ratio, 2.0 * order));
                assert(std::abs(std::abs(measure_response(filter, frequency)) - expected) < 1e-8);
            }
        }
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
        const auto response = measure_response(filter, parameters.cutoff);
        assert(std::abs(std::abs(response) - M_SQRT1_2) < 1e-8);
        // Simetria dos coeficientes implica atraso order/2, inclusive meio
        // período para ordens ímpares. Retirar essa fase deixa resposta real.
        const auto delay_correction = std::polar(1.0, M_PI * parameters.cutoff * parameters.order);
        const auto corrected = response * delay_correction;
        assert(std::abs(corrected.imag()) < 1e-8);
        assert(std::abs(corrected.real() - M_SQRT1_2) < 1e-8);
        assert(std::abs(measure_response(filter, (parameters.cutoff + 0.5) / 2.0)) <
               M_SQRT1_2);

        filter.reset();
        assert(filter.process(0.0) == 0.0);
        std::vector<double> impulse;
        for (uint32_t index = 0; index <= parameters.order; ++index)
            impulse.push_back(filter.process(index == 0 ? 1.0 : 0.0));
        for (uint32_t index = 0; index <= parameters.order; ++index)
            assert(std::abs(impulse[index] - impulse[parameters.order - index]) < 1e-12);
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
    assert(!LowPassFilter::can_configure(static_cast<FilterType>(2), 2, 100.0, 1000));
    assert(!LowPassFilter::can_configure(FilterType::IIR, 4, 100.0, 1000));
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
        const uint32_t last_order = type == FilterType::IIR ? 3 : 64;
        const uint32_t first_order = type == FilterType::IIR ? 1 : 8;
        for (uint32_t order = first_order; order <= last_order; ++order)
        {
            LowPassFilter filter;
            assert(filter.configure(type, order, 100.0, 1000));
            assert(filter.process(73.25) == 73.25);
            for (int index = 0; index < 1000; ++index)
                assert(std::abs(filter.process(73.25) - 73.25) < 1e-10);
            LowPassFilter uninterrupted = filter;
            const double previous = filter.process(std::numeric_limits<double>::quiet_NaN());
            assert(std::abs(previous - 73.25) < 1e-10);
            assert(filter.process(std::numeric_limits<double>::infinity()) == previous);
            assert(filter.process(12.0) == uninterrupted.process(12.0));
            filter.reset();
            assert(filter.process(-42.75) == -42.75);
            for (int index = 0; index < 100; ++index)
                assert(std::abs(filter.process(-42.75) + 42.75) < 1e-10);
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
    for (uint32_t order = 1; order <= 3; ++order)
    {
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
}

void test_unconfigured_filter()
{
    static_assert(std::is_trivially_copyable<LowPassFilter>::value,
                  "O driver prepara e troca configurações por cópia sem alocação");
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
    if (selected == "all" || selected == "fir")
        test_fir_cutoff_and_linear_phase();
    if (selected == "all" || selected == "validation")
        test_validation_and_preserved_configuration();
    if (selected == "all" || selected == "dc")
        test_dc_reset_and_invalid_samples();
    if (selected == "all" || selected == "stability")
        test_orders_and_stability();
    if (selected == "all" || selected == "unconfigured")
        test_unconfigured_filter();
}
