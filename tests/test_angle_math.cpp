#include <cassert>
#include <cmath>
#include <initializer_list>

#include "encoders/angle_math.h"

int main()
{
    assert(wrap_angle(0.0) == 0.0F);
    assert(wrap_angle(full_turn_rad) == 0.0F);
    assert(wrap_angle(-full_turn_rad) == 0.0F);
    assert(std::abs(wrap_angle(-0.01) - (full_turn_rad - 0.01)) < 1e-6);
    assert(std::abs(wrap_angle(1000 * full_turn_rad + 0.3) - 0.3) < 1e-6);
    // O arredondamento para float perto de 2pi não pode devolver 2pi.
    assert(wrap_angle(full_turn_rad - 1e-10) < static_cast<float>(full_turn_rad));
    const double last_rad = full_turn_rad - 0.01;
    const double first_rad = 0.01;
    assert(std::abs(angle_difference(first_rad, last_rad) - 0.02) < 1e-9);
    assert(std::abs(angle_difference(last_rad, first_rad) + 0.02) < 1e-9);
    // A média circular usada no ADC deve ficar em zero, mesmo cruzando uma volta.
    const float average_rad = wrap_angle(last_rad + angle_difference(first_rad, last_rad) / 2);
    assert(std::abs(angle_difference(average_rad, 0.0)) < 1e-6);

    // Versões em float usadas no caminho de aquisição: sem fmod/remainder.
    // As tolerâncias abaixo foram medidas: a aritmética é de precisão simples
    // (epsilon ~1,2e-7) e as reduções envolvem ângulos de várias voltas.
    constexpr float float_turn = static_cast<float>(full_turn_rad);
    assert(wrap_angle(0.0F) == 0.0F);
    assert(wrap_angle(float_turn) == 0.0F);
    assert(wrap_angle(-static_cast<float>(full_turn_rad)) == 0.0F);
    assert(std::abs(wrap_angle(-0.01F) - (6.2731855F)) < 2e-6);
    // Negativos minúsculos: -1e-9F + float(2π) arredonda para float(2π); o
    // wrap precisa devolver 0 e nunca uma volta exata (contrato [0, 2π)).
    assert(wrap_angle(-1e-9F) == 0.0F);
    assert(wrap_angle(-1e-7F) == 0.0F);
    assert(wrap_angle(-2.0e-7F) == 0.0F);
    assert(wrap_angle(-1e-30F) == 0.0F);
    for (const float just_below_turn : {-4.0e-7F, -5.0e-7F})
    {
        const float wrapped = wrap_angle(just_below_turn);
        assert(wrapped >= 0.0F && wrapped < float_turn);
    }
    // Uma volta não basta: o ângulo desembrulhado do filtro pode ter mais.
    assert(std::abs(wrap_angle(10.0F * float_turn + 0.3F) - 0.3F) < 2e-5);
    assert(std::abs(wrap_angle(-7.5F) - 5.066371F) < 2e-6);
    for (const float input : {-100.0F, -float_turn, 0.0F, float_turn, 7.5F, 100.0F})
    {
        const float wrapped = wrap_angle(input);
        assert(wrapped >= 0.0F && wrapped < float_turn);
    }
    const float last_float = float_turn - 0.01F;
    const float first_float = 0.01F;
    assert(std::abs(angle_difference(first_float, last_float) - 0.02F) < 2e-6);
    assert(std::abs(angle_difference(last_float, first_float) + 0.02F) < 2e-6);
    const float float_average = wrap_angle(last_float + angle_difference(first_float, last_float) / 2.0F);
    assert(std::abs(angle_difference(float_average, 0.0F)) < 1e-6);
    // Chamadas com tipos mistos continuam na versão double, preservada.
    assert(std::abs(angle_difference(0.01F, full_turn_rad - 0.01) - 0.02) < 1e-9);
}
