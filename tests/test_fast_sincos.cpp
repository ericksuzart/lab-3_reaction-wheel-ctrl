// Verifica o erro da tabela de seno/cosseno contra o libm e o tratamento de NaN.
#include <cmath>
#include <cstdio>
#include <limits>

#include "motor/fast_sincos.h"

namespace
{
int failures = 0;

void check(bool condition, const char * description)
{
    if (!condition)
    {
        std::printf("FALHOU: %s\n", description);
        ++failures;
    }
}
}  // namespace

int main()
{
    // Varre várias voltas, incluindo ângulos grandes e negativos.
    double worst_sine = 0.0;
    double worst_cosine = 0.0;
    for (double angle = -40.0 * M_PI; angle <= 40.0 * M_PI; angle += 0.0007)
    {
        float sine = 0.0F;
        float cosine = 0.0F;
        fast_sincos::evaluate(static_cast<float>(angle), sine, cosine);
        worst_sine = std::max(worst_sine, std::abs(static_cast<double>(sine) - std::sin(angle)));
        worst_cosine = std::max(worst_cosine, std::abs(static_cast<double>(cosine) - std::cos(angle)));
    }
    std::printf("erro maximo: sin=%.3e cos=%.3e\n", worst_sine, worst_cosine);
    check(worst_sine < 2.0e-4, "seno dentro de 2e-4");
    check(worst_cosine < 2.0e-4, "cosseno dentro de 2e-4");

    // Ângulos exatos da tabela e quadros.
    float sine = 0.0F;
    float cosine = 0.0F;
    fast_sincos::evaluate(0.0F, sine, cosine);
    check(std::abs(sine) < 1e-6F && std::abs(cosine - 1.0F) < 1e-6F, "zero");
    fast_sincos::evaluate(static_cast<float>(2.0 * M_PI), sine, cosine);
    check(std::abs(sine) < 1e-5F && std::abs(cosine - 1.0F) < 1e-5F, "uma volta");
    fast_sincos::evaluate(static_cast<float>(M_PI), sine, cosine);
    check(std::abs(sine) < 1e-5F && std::abs(cosine + 1.0F) < 1e-5F, "meia volta");
    fast_sincos::evaluate(-static_cast<float>(M_PI / 2.0), sine, cosine);
    check(std::abs(sine + 1.0F) < 1e-5F && std::abs(cosine) < 1e-5F, "menos pi/2");

    // NaN propaga.
    fast_sincos::evaluate(std::numeric_limits<float>::quiet_NaN(), sine, cosine);
    check(std::isnan(sine) && std::isnan(cosine), "NaN propaga");

    if (failures == 0)
        std::printf("OK\n");
    return failures == 0 ? 0 : 1;
}
