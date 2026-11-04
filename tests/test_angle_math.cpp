#include <cassert>
#include <cmath>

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
}
