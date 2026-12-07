#include "low_pass_filter.h"

#include <cmath>

namespace
{
constexpr double feasibility_tolerance = 1e-10;

/**
 * @brief Calcula o amortecimento de um par de polos de Butterworth.
 * @details O par p de um Butterworth de ordem N tem ζ = sin((2p+1)π/(2N));
 * esta função devolve 2ζ.
 * @param pair Índice do par de polos conjugados.
 * @param order Ordem do filtro.
 * @return Amortecimento do par na forma 2ζ.
 */
double butterworth_damping(uint32_t pair, uint32_t order)
{
    return 2.0 * std::sin((2.0 * pair + 1.0) * M_PI / (2.0 * order));
}

/**
 * @brief Calcula a função sinc normalizada, incluindo o limite na origem.
 * @param value Valor de entrada da operação.
 * @return Seno de π vezes a entrada dividido por π vezes a entrada.
 */
double sinc(double value)
{
    return value == 0.0 ? 1.0 : std::sin(M_PI * value) / (M_PI * value);
}

/**
 * @brief Calcula o peso de um coeficiente FIR com janela Hamming.
 * @param index Índice do coeficiente no filtro.
 * @param order Ordem do filtro.
 * @param design_cutoff Frequência de projeto em ciclos por amostra.
 * @return Peso antes da normalização do ganho em contínuo.
 */
double fir_weight(uint32_t index, uint32_t order, double design_cutoff)
{
    const double centered_index = static_cast<double>(index) - order / 2.0;
    const double window = 0.54 - 0.46 * std::cos(2.0 * M_PI * index / order);
    // O fator 2*design_cutoff desaparece na normalização em DC. Essa forma
    // também permite avaliar seu limite em zero, a menor banda realizável.
    return window * sinc(2.0 * design_cutoff * centered_index);
}

/**
 * @brief Avalia a magnitude da resposta do FIR em uma frequência.
 * @param order Ordem do filtro.
 * @param design_cutoff Frequência de projeto em ciclos por amostra.
 * @param frequency Frequência de avaliação em ciclos por amostra.
 * @return Ganho relativo ao ganho em frequência zero.
 */
double fir_gain(uint32_t order, double design_cutoff, double frequency)
{
    double coefficient_sum = 0.0;
    double response = 0.0;
    for (uint32_t index = 0; index <= order; ++index)
    {
        const double coefficient = fir_weight(index, order, design_cutoff);
        const double centered_index = static_cast<double>(index) - order / 2.0;
        coefficient_sum += coefficient;
        response += coefficient * std::cos(2.0 * M_PI * frequency * centered_index);
    }
    return std::abs(response / coefficient_sum);
}

/**
 * @brief Confere se os parâmetros respeitam os limites de tipo, ordem e amostragem.
 * @param type Família do filtro ou seleção de leitura direta.
 * @param order Ordem do filtro.
 * @param cutoff_hz Frequência de corte em hertz.
 * @param sample_period_us Período nominal entre leituras em microssegundos.
 * @return Verdadeiro para parâmetros dentro dos limites.
 */
bool valid_parameters(FilterType type, uint32_t order, double cutoff_hz, uint32_t sample_period_us)
{
    if (type == FilterType::NONE)
        return order >= 1 && order <= LowPassFilter::maximum_fir_order;

    if (!std::isfinite(cutoff_hz) || cutoff_hz <= 0.0 || sample_period_us == 0)
        return false;

    const double normalized_cutoff = cutoff_hz * sample_period_us / 1e6;

    if (!std::isfinite(normalized_cutoff) || normalized_cutoff <= 0.0 || normalized_cutoff >= 0.5)
        return false;

    return (type == FilterType::IIR && order >= 1 && order <= LowPassFilter::maximum_iir_order) ||
           (type == FilterType::FIR && order >= 2 && order <= LowPassFilter::maximum_fir_order);
}

/**
 * @brief Testa se a ordem FIR pode atingir o ponto de meia potência pedido.
 * @param order Ordem do filtro.
 * @param normalized_cutoff Corte normalizado em ciclos por amostra.
 * @return Verdadeiro se o corte pode ser realizado.
 */
bool fir_feasible(uint32_t order, double normalized_cutoff)
{
    // Ordens pequenas podem não alcançar o corte pedido. Ordens ímpares
    // também têm um zero em Nyquist, limitando cortes próximos desse ponto.
    const double minimum_gain = fir_gain(order, 0.0, normalized_cutoff);
    const double maximum_gain = fir_gain(order, 0.5, normalized_cutoff);

    return minimum_gain <= M_SQRT1_2 + feasibility_tolerance &&
           maximum_gain >= M_SQRT1_2 - feasibility_tolerance;
}

/**
 * @brief Testa se as seções do IIR têm polos dentro do círculo unitário.
 * @param order Ordem do filtro.
 * @param normalized_cutoff Corte normalizado em ciclos por amostra.
 * @return Verdadeiro se todas as seções são estáveis.
 */
bool iir_feasible(uint32_t order, double normalized_cutoff)
{
    const double k = std::tan(M_PI * normalized_cutoff);

    // Ordem ímpar: seção de 1ª ordem com o polo real de Butterworth.
    if (order % 2 != 0)
    {
        const double a1 = (k - 1.0) / (k + 1.0);

        if (!(a1 > -1.0 && a1 < 1.0))
            return false;
    }

    // Uma seção de 2ª ordem por par de polos conjugados.
    for (uint32_t pair = 0; pair < order / 2; ++pair)
    {
        const double damping = butterworth_damping(pair, order);
        const double denominator = 1.0 + damping * k + k * k;
        const double a1 = 2.0 * (k * k - 1.0) / denominator;
        const double a2 = (1.0 - damping * k + k * k) / denominator;

        // Critério de Jury para polos estritamente dentro do círculo unitário.
        if (!(a2 < 1.0 && a2 > -1.0 && 1.0 + a1 + a2 > 0.0 && 1.0 - a1 + a2 > 0.0))
            return false;
    }
    return true;
}
}  // namespace

/**
 * @brief Verifica se o filtro pedido pode ser configurado com o período nominal.
 * @param type Família do filtro ou seleção de leitura direta.
 * @param order Ordem do filtro.
 * @param cutoff_hz Frequência de corte em hertz.
 * @param sample_period_us Período nominal entre leituras em microssegundos.
 * @return Verdadeiro se o filtro é realizável.
 */
bool LowPassFilter::can_configure(FilterType type,
                                  uint32_t order,
                                  double cutoff_hz,
                                  uint32_t sample_period_us)
{
    if (!valid_parameters(type, order, cutoff_hz, sample_period_us))
        return false;

    if (type == FilterType::NONE)
        return true;

    const double normalized_cutoff = cutoff_hz * sample_period_us / 1e6;

    if (type == FilterType::FIR)
        return fir_feasible(order, normalized_cutoff);

    return iir_feasible(order, normalized_cutoff);
}

/**
 * @brief Configura um filtro candidato e aplica só quando o projeto é válido.
 * @details O corte é o ponto de meia potência, em −3,0103 dB. O projeto usa
 * double. Os coeficientes e o processamento por amostra usam float.
 * @param type Família do filtro ou seleção de leitura direta.
 * @param order Ordem do filtro.
 * @param cutoff_hz Frequência de corte em hertz.
 * @param sample_period_us Período nominal entre leituras em microssegundos.
 * @return Verdadeiro se a nova configuração foi aplicada.
 */
bool LowPassFilter::configure(FilterType type,
                              uint32_t order,
                              double cutoff_hz,
                              uint32_t sample_period_us)
{
    if (!valid_parameters(type, order, cutoff_hz, sample_period_us))
        return false;

    LowPassFilter candidate;
    if (type == FilterType::NONE)
    {
        candidate.type_ = FilterType::NONE;
        candidate.configured_ = true;
        *this = candidate;
        return true;
    }

    const double normalized_cutoff = cutoff_hz * sample_period_us / 1e6;
    const bool designed = type == FilterType::IIR ? candidate.design_iir(order, normalized_cutoff)
                                                  : candidate.design_fir(order, normalized_cutoff);
    if (!designed)
        return false;

    candidate.type_ = type;
    candidate.configured_ = true;
    *this = candidate;
    return true;
}

/**
 * @brief Calcula os coeficientes das seções Butterworth por transformação bilinear.
 * @see Ibrahim e Ibrahim, Practical Audio DSP Projects with the ESP32,
 * seções 11.4.1, 11.8.2, 13.3 e 13.4.1.
 * @param order Ordem do filtro.
 * @param normalized_cutoff Corte normalizado em ciclos por amostra.
 * @return Verdadeiro se as seções são realizáveis.
 */
bool LowPassFilter::design_iir(uint32_t order, double normalized_cutoff)
{
    if (!iir_feasible(order, normalized_cutoff))
        return false;

    // Transformação bilinear com prewarping: k=tan(pi*fc/fs). Cada seção tem
    // ganho unitário em DC, então o ganho da cascata também é unitário em DC.
    const double k = std::tan(M_PI * normalized_cutoff);
    section_count_ = 0;

    // Ordem ímpar: o polo real de Butterworth ocupa uma seção de 1ª ordem.
    if (order % 2 != 0)
    {
        Section & section = sections_[section_count_++];
        const double b0 = k / (1.0 + k);
        section.b0 = static_cast<float>(b0);
        section.b1 = section.b0;
        section.a1 = static_cast<float>((k - 1.0) / (k + 1.0));
    }

    // Seções de 2ª ordem em ordem crescente de amortecimento; a ordem das
    // seções não altera a resposta da cascata, só a numeração documentada.
    // O projeto fica em double e só os coeficientes finais são convertidos.
    for (uint32_t pair = 0; pair < order / 2; ++pair)
    {
        Section & section = sections_[section_count_++];
        const double damping = butterworth_damping(pair, order);
        const double denominator = 1.0 + damping * k + k * k;
        const double b0 = k * k / denominator;
        section.b0 = static_cast<float>(b0);
        section.b1 = static_cast<float>(2.0 * b0);
        section.b2 = section.b0;
        section.a1 = static_cast<float>(2.0 * (k * k - 1.0) / denominator);
        section.a2 = static_cast<float>((1.0 - damping * k + k * k) / denominator);
    }
    return true;
}

/**
 * @brief Busca os coeficientes Hamming que atingem o corte de meia potência.
 * @param order Ordem do filtro.
 * @param normalized_cutoff Corte normalizado em ciclos por amostra.
 * @return Verdadeiro se o filtro foi projetado.
 */
bool LowPassFilter::design_fir(uint32_t order, double normalized_cutoff)
{
    if (!fir_feasible(order, normalized_cutoff))
        return false;

    double lower_cutoff = 0.0;
    double upper_cutoff = 0.5;
    // A janela desloca o ponto de meia potência. Ajustar o sinc conserva
    // o corte solicitado; não equipara a ordem ou o atraso ao Butterworth.
    for (uint32_t iteration = 0; iteration < 48; ++iteration)
    {
        const double midpoint = (lower_cutoff + upper_cutoff) / 2.0;
        if (fir_gain(order, midpoint, normalized_cutoff) < M_SQRT1_2)
            lower_cutoff = midpoint;
        else
            upper_cutoff = midpoint;
    }
    const double design_cutoff = (lower_cutoff + upper_cutoff) / 2.0;
    if (std::abs(fir_gain(order, design_cutoff, normalized_cutoff) - M_SQRT1_2) > 1e-8)
        return false;

    tap_count_ = order + 1;
    double coefficient_sum = 0.0;
    for (uint32_t index = 0; index < tap_count_; ++index)
    {
        coefficients_[index] = static_cast<float>(fir_weight(index, order, design_cutoff));
        coefficient_sum += coefficients_[index];
    }
    for (uint32_t index = 0; index < tap_count_; ++index)
        coefficients_[index] = static_cast<float>(coefficients_[index] / coefficient_sum);
    return true;
}

/**
 * @brief Descarta o estado acumulado sem recalcular os coeficientes.
 */
void LowPassFilter::reset()
{
    initialized_ = false;
    history_index_ = 0;
    last_output_ = 0.0F;
    history_.fill(0.0F);
    for (Section & section : sections_)
    {
        section.state_1 = 0.0F;
        section.state_2 = 0.0F;
    }
}

/**
 * @brief Inicializa o histórico para uma entrada constante igual à primeira leitura.
 * @param value Valor de entrada da operação.
 */
void LowPassFilter::prime(float value)
{
    history_.fill(value);
    // Estado de repouso de cada seção ativa para entrada constante. Como todas
    // têm ganho unitário em DC, a entrada de todas é o próprio valor.
    for (uint32_t index = 0; index < section_count_; ++index)
    {
        Section & section = sections_[index];
        section.state_1 = value * (1.0F - section.b0);
        section.state_2 = value * (section.b2 - section.a2);
    }
    initialized_ = true;
    last_output_ = value;
}

/**
 * @brief Processa uma amostra pelo filtro ativo.
 * @details A primeira amostra preenche o histórico. Entradas não finitas
 * mantêm a última saída válida.
 * @param value Valor de entrada da operação.
 * @return Saída filtrada ou entrada quando o filtro está desativado.
 */
float LowPassFilter::process(float value)
{
    // Todo o processamento é float: no ESP32, double cai em soft-float e uma
    // seção IIR custaria centenas de instruções por amostra.
    if (!std::isfinite(value))
        return last_output_;
    if (!configured_)
    {
        last_output_ = value;
        return value;
    }
    if (type_ == FilterType::NONE)
    {
        // Bypass real: nenhuma memória, nenhum atraso, nenhuma atenuação.
        last_output_ = value;
        return value;
    }
    if (!initialized_)
    {
        prime(value);
        return value;
    }

    float output = value;
    bool finite_state = true;
    if (type_ == FilterType::IIR)
    {
        // Forma direta II transposta em seções de primeira/segunda ordem.
        for (uint32_t index = 0; index < section_count_; ++index)
        {
            Section & section = sections_[index];
            const float input = output;
            output = section.b0 * input + section.state_1;
            section.state_1 = section.b1 * input - section.a1 * output + section.state_2;
            section.state_2 = section.b2 * input - section.a2 * output;
            finite_state =
              finite_state && std::isfinite(section.state_1) && std::isfinite(section.state_2);
        }
    }
    else
    {
        history_[history_index_] = value;
        output = 0.0F;
        uint32_t history_position = history_index_;
        for (uint32_t index = 0; index < tap_count_; ++index)
        {
            output += coefficients_[index] * history_[history_position];
            history_position = history_position == 0 ? tap_count_ - 1 : history_position - 1;
        }
        if (++history_index_ >= tap_count_)
            history_index_ = 0;
    }

    if (!std::isfinite(output) || !finite_state)
    {
        reset();
        prime(value);
        return value;
    }
    last_output_ = output;
    return output;
}
