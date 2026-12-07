#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include "control/LqrController.h"
#include "encoders/angle_math.h"
#include "filters/low_pass_filter.h"

static uint32_t balance_signature(const BenchSettings & settings)
{
    uint32_t signature = 2166136261U;
    const auto add = [&](uint32_t value) { signature = (signature ^ value) * 16777619U; };
    add(static_cast<uint32_t>(settings.read_mode));
    add(settings.pendulum_zero_mdeg);
    add(settings.pendulum_reverse);
    if (settings.read_mode == ReadMode::ANALOG)
    {
        add(settings.adc_vref_mv);
        add(static_cast<uint32_t>(settings.pendulum_min_mv));
        add(static_cast<uint32_t>(settings.pendulum_max_mv));
        for (const auto correction : settings.pendulum_adc_correction_mv)
            add(static_cast<uint32_t>(correction));
    }
    return signature;
}

static void recover(ReadMode mode, double real_balance_deg, bool reversed, bool noisy = false,
                    uint32_t window_ms = 15000, uint32_t max_rate_mdeg_s = 100)
{
    BenchSettings settings;
    settings.read_mode = mode;
    settings.motor_period_us = settings.pendulum_period_us = settings.control_period_us = 5000;
    settings.filter_order = 1;
    settings.motor_filter_cutoff_hz = 40;
    settings.pendulum_filter_cutoff_hz = 30;
    settings.motor_rate_cutoff_hz = 20;
    settings.pendulum_rate_cutoff_hz = 15;
    settings.torque_constant_unm_a = 125737;
    settings.current_limit_ma = 2000;
    settings.torque_limit_unm = 75000;
    settings.lqr_angle_gain_micro = -960298;
    settings.lqr_pendulum_rate_gain_micro = -113227;
    settings.lqr_wheel_rate_gain_micro = -1292;
    settings.balance_adaptation_enabled = 1;
    settings.balance_adaptation_time_ms = window_ms;
    settings.balance_max_rate_mdeg_s = max_rate_mdeg_s;
    settings.pendulum_reverse = reversed;
    if (reversed)
    {
        settings.lqr_angle_gain_micro *= -1;
        settings.lqr_pendulum_rate_gain_micro *= -1;
    }
    LqrController controller;
    controller.apply_settings(settings);
    EncoderSamples samples;
    samples.read_mode = mode;
    LowPassFilter rod_filter, wheel_filter;
    assert(rod_filter.configure(FilterType::IIR, 1, 30, 5000));
    assert(wheel_filter.configure(FilterType::IIR, 1, 40, 5000));
    const double real_balance = real_balance_deg * M_PI / 180;
    double angle = real_balance, speed = 0, wheel = 0, wheel_angle = 0;
    bool started = false;
    double initial_square = 0, final_square = 0;
    unsigned initial_count = 0, final_count = 0;
    uint32_t noise_state = 12345;
    for (int step = 0; step < static_cast<int>(window_ms * 60); ++step)
    {
        const int64_t now_us = 1000000 + step * 500LL;
        if (step % 10 == 0)
        {
            const auto noise = [&]() {
                noise_state=1664525U*noise_state+1013904223U;
                return noisy ? (static_cast<double>(noise_state)/4294967295.0-.5)*std::sqrt(12)*.15*M_PI/180 : 0;
            };
            const double rod_raw = (reversed ? -1 : 1) * std::round(angle * 4096 / full_turn_rad) * full_turn_rad / 4096 + noise();
            const double wheel_raw = std::round(wheel_angle * 4096 / full_turn_rad) * full_turn_rad / 4096 + noise();
            samples.pendulum = {wrap_angle(mode == ReadMode::ANALOG ? rod_filter.process(rod_raw) : rod_raw),
                                wrap_angle(rod_raw), now_us, true};
            samples.motor = {wrap_angle(mode == ReadMode::ANALOG ? wheel_filter.process(wheel_raw) : wheel_raw),
                             wrap_angle(wheel_raw), now_us, true};
        }
        controller.update(samples, now_us);
        if (!started && controller.get_state().ready)
        {
            assert(controller.enable());
            started = true;
        }
        const auto & state = controller.get_state();
        if (started && !state.enabled)
            std::fprintf(stderr,"mode %u step %d fault %u theta %.3f wheel %.2f ref %.3f\n",
                         static_cast<unsigned>(mode),step,static_cast<unsigned>(state.fault),angle*180/M_PI,wheel,state.balance_reference_rad*180/M_PI);
        assert(!started || state.enabled);
        assert(std::abs(state.balance_reference_rad) <=
               settings.pendulum_limit_mdeg * M_PI / 180000.0 + 1e-6);
        const double emf = .125737 / 1.5 * wheel;
        const double lower = (-6.928 - emf) / 11.278 * .125737;
        const double upper = (6.928 - emf) / 11.278 * .125737;
        const double torque = std::fmax(lower,std::fmin(upper,state.torque_nm));
        const double acceleration = 63.05314 * std::sin(angle-real_balance) + .0626649 * wheel - 183.6947 * torque;
        const double wheel_acceleration = -63.05314 * std::sin(angle-real_balance) - .552898 * wheel + 1620.754 * torque;
        angle += speed * .0005;
        speed += acceleration * .0005;
        wheel_angle += wheel * .0005;
        wheel += wheel_acceleration * .0005;
        if (step > 10000 && step < 20000) { initial_square+=wheel*wheel; ++initial_count; }
        if (step > static_cast<int>(window_ms * 60) - 40000) { final_square+=wheel*wheel; ++final_count; }
    }
    const auto learned = controller.get_balance_calibration();
    std::fprintf(stderr,"mode %u target %.2f ref %.3f valid %u rms %.2f -> %.2f phase %u\n",
                 static_cast<unsigned>(mode),real_balance_deg,controller.get_state().balance_reference_rad*180/M_PI,
                 learned.valid,std::sqrt(initial_square/initial_count),std::sqrt(final_square/final_count),controller.get_state().balance_phase);
    assert(learned.valid == 1);
    assert(std::abs(learned.reference_mdeg/1000.0-(reversed ? -1 : 1)*real_balance_deg)<.1);
    assert(std::sqrt(final_square/final_count)<(noisy ? 2.5 : .5));
    assert(std::sqrt(final_square/final_count)<std::sqrt(initial_square/initial_count)*(noisy ? .5 : .2));
    LqrController restored;
    restored.apply_settings(settings);
    assert(restored.restore_balance(learned));
    settings.pendulum_zero_mdeg=1000;
    restored.apply_settings(settings);
    assert(!restored.restore_balance(learned));
}

static void check_bounds_and_saturation()
{
    for (const double wheel_speed : {20.0,80.0})
    {
        BenchSettings settings;
        settings.motor_period_us=settings.pendulum_period_us=5000;
        settings.torque_constant_unm_a=125737;
        settings.current_limit_ma=2000;
        settings.torque_limit_unm=75000;
        settings.lqr_angle_gain_micro=-960298;
        settings.lqr_pendulum_rate_gain_micro=-113227;
        settings.lqr_wheel_rate_gain_micro=-1292;
        settings.balance_adaptation_enabled=1;
        settings.balance_adaptation_time_ms=5000;
        settings.pendulum_limit_mdeg=1000;
        settings.balance_max_rate_mdeg_s=1000;
        LqrController controller;
        controller.apply_settings(settings);
        EncoderSamples samples;
        bool started=false;
        float previous_reference=0;
        for (int step=0;step<10000;++step)
        {
            const int64_t now=1000000+step*5000LL;
            const float angle=controller.get_state().balance_reference_rad;
            samples.pendulum={wrap_angle(angle),wrap_angle(angle),now,true};
            samples.motor={wrap_angle(wheel_speed*step*.005),wrap_angle(wheel_speed*step*.005),now,true};
            controller.update(samples,now);
            if (!started && controller.get_state().ready) { assert(controller.enable()); started=true; }
            const auto & state=controller.get_state();
            assert(!started || state.enabled);
            assert(std::abs(state.balance_reference_rad)<=1.0*M_PI/180+1e-7);
            assert(std::abs(state.balance_reference_rad-previous_reference)<=1.0*M_PI/180*.005+1e-7);
            previous_reference=state.balance_reference_rad;
        }
        assert(controller.get_balance_calibration().valid==0);
        assert(controller.get_state().balance_phase==(wheel_speed==20 ? 4 : 5));
        if (wheel_speed==80) assert(controller.get_state().balance_reference_rad==0);
    }
}

static void check_fast_recovery_and_reversal(ReadMode mode, bool friction = false)
{
    BenchSettings settings;
    settings.read_mode=mode;
    settings.motor_period_us=settings.pendulum_period_us=settings.control_period_us=5000;
    settings.filter_order=1;
    settings.motor_filter_cutoff_hz=40;
    settings.pendulum_filter_cutoff_hz=30;
    settings.motor_rate_cutoff_hz=20;
    settings.pendulum_rate_cutoff_hz=15;
    settings.torque_constant_unm_a=125737;
    settings.current_limit_ma=2000;
    settings.torque_limit_unm=75000;
    settings.lqr_angle_gain_micro=-960298;
    settings.lqr_pendulum_rate_gain_micro=-113227;
    settings.lqr_wheel_rate_gain_micro=-1292;
    settings.balance_adaptation_enabled=1;
    LqrController controller;
    controller.apply_settings(settings);
    EncoderSamples samples;
    samples.read_mode=mode;
    LowPassFilter rod_filter,wheel_filter;
    assert(rod_filter.configure(FilterType::IIR,1,30,5000));
    assert(wheel_filter.configure(FilterType::IIR,1,40,5000));
    double angle=0,speed=0,wheel=-12,wheel_angle=0;
    double first_square=0,last_square=0;
    unsigned first_count=0,last_count=0;
    bool started=false,reversed=false;
    for(int step=0;step<400000;++step)
    {
        const double time_s=step*.0005;
        const double real_balance=(time_s<40 ? .5 : -.5)*M_PI/180;
        const int64_t now=1000000+step*500LL;
        if(step%10==0)
        {
            const double rod_raw=std::round(angle*4096/full_turn_rad)*full_turn_rad/4096;
            const double wheel_raw=std::round(wheel_angle*4096/full_turn_rad)*full_turn_rad/4096;
            samples.pendulum={wrap_angle(mode==ReadMode::ANALOG ? rod_filter.process(rod_raw) : rod_raw),wrap_angle(rod_raw),now,true};
            samples.motor={wrap_angle(mode==ReadMode::ANALOG ? wheel_filter.process(wheel_raw) : wheel_raw),wrap_angle(wheel_raw),now,true};
        }
        controller.update(samples,now);
        if(!started && controller.get_state().ready) { assert(controller.enable()); started=true; }
        const auto & state=controller.get_state();
        assert(!started || state.enabled);
        assert(std::abs(angle)<5*M_PI/180);
        const double emf=.125737/1.5*wheel;
        const double torque=std::clamp(static_cast<double>(state.torque_nm),(-6.928-emf)/11.278*.125737,(6.928-emf)/11.278*.125737);
        const double bearing_friction=friction ? 3*std::tanh(wheel/.2) : 0;
        const double acceleration=63.05314*std::sin(angle-real_balance)+.0626649*wheel-183.6947*torque+.11334*bearing_friction;
        const double wheel_acceleration=-63.05314*std::sin(angle-real_balance)-.552898*wheel+1620.754*torque-bearing_friction;
        angle+=speed*.0005; speed+=acceleration*.0005;
        wheel_angle+=wheel*.0005;wheel+=wheel_acceleration*.0005;
        if(time_s>40 && time_s<60 && wheel>.5)reversed=true;
        if(time_s>20 && time_s<35){first_square+=wheel*wheel;++first_count;}
        if(time_s>60 && time_s<75){last_square+=wheel*wheel;++last_count;}
    }
    std::fprintf(stderr,"fast mode %u friction %u reversed %u rms at 20s %.3f after bias reversal %.3f ref %.3f valid %u\n",
      static_cast<unsigned>(mode),friction,reversed,std::sqrt(first_square/first_count),std::sqrt(last_square/last_count),
      controller.get_state().balance_reference_rad*180/M_PI,controller.get_balance_calibration().valid);
    assert(reversed);
    // Com atrito seco, comparar a descarga do momento inicial de 12 rad/s;
    // o modelo não admite exigir a mesma ondulação do caso puramente viscoso.
    assert(std::sqrt(first_square/first_count)<(friction ? 2.5 : .75));
    assert(std::sqrt(last_square/last_count)<(friction ? 2.5 : .75));
    assert(std::abs(controller.get_state().balance_reference_rad*180/M_PI+.5)<(friction ? .2 : .1));
    assert(controller.get_balance_calibration().valid==1);
    assert(std::abs(controller.get_balance_calibration().reference_mdeg+500)<100);
}

static void check_validation_survives_short_torque_peaks(bool displaced)
{
    BenchSettings settings;
    settings.motor_period_us=settings.pendulum_period_us=settings.control_period_us=5000;
    settings.torque_constant_unm_a=125737;
    settings.current_limit_ma=2000;
    settings.torque_limit_unm=75000;
    settings.lqr_angle_gain_micro=-960298;
    settings.lqr_pendulum_rate_gain_micro=-113227;
    settings.lqr_wheel_rate_gain_micro=-1292;
    settings.balance_adaptation_enabled=1;
    LqrController controller;
    controller.apply_settings(settings);
    EncoderSamples samples;
    bool started=false,saturated=false;
    for(int step=0;step<24000;++step)
    {
        const int64_t now=1000000+step*5000LL;
        const bool pulse=step>0 && step%400==0;
        const float reference=controller.get_state().balance_reference_rad;
        // A regressão da velocidade espalha o pulso de uma amostra na janela;
        // degraus maiores produzem o mesmo pico de torque que a validação deve
        // ignorar.
        const float angle=reference+(pulse ? (displaced ? .055F : .025F) : 0);
        samples.pendulum={wrap_angle(angle),wrap_angle(angle),now,true};
        samples.motor={0,0,now,true};
        controller.update(samples,now);
        if(!started && controller.get_state().ready) { assert(controller.enable()); started=true; }
        const auto & state=controller.get_state();
        assert(!started || state.enabled);
        assert(std::abs(state.torque_nm)<=.075001F);
        saturated=saturated || std::abs(state.torque_nm)>.074F;
    }
    assert(saturated);
    assert(controller.get_balance_calibration().valid==(displaced ? 0U : 1U));
}

static void check_high_offset_adaptation(ReadMode mode)
{
    BenchSettings settings;
    settings.read_mode=mode;
    settings.motor_period_us=settings.pendulum_period_us=settings.control_period_us=5000;
    settings.filter_order=1;
    settings.motor_filter_cutoff_hz=40;
    settings.pendulum_filter_cutoff_hz=30;
    settings.motor_rate_cutoff_hz=20;
    settings.pendulum_rate_cutoff_hz=15;
    settings.torque_constant_unm_a=125737;
    settings.current_limit_ma=2000;
    settings.torque_limit_unm=75000;
    settings.lqr_angle_gain_micro=-960298;
    settings.lqr_pendulum_rate_gain_micro=-113227;
    settings.lqr_wheel_rate_gain_micro=-1292;
    settings.balance_adaptation_enabled=1;
    settings.balance_adaptation_time_ms=15000;
    settings.balance_max_rate_mdeg_s=3000;
    settings.pendulum_limit_mdeg=15000;
    LqrController controller;
    controller.apply_settings(settings);
    const BalanceCalibration calibration{1,balance_signature(settings),8000};
    assert(controller.restore_balance(calibration));
    EncoderSamples samples;
    samples.read_mode=mode;
    const double real_balance=8.0*M_PI/180;
    double angle=real_balance,speed=0,wheel=0,wheel_angle=0;
    bool started=false;
    for(int step=0;step<400000;++step)
    {
        const int64_t now=1000000+step*500LL;
        if(step%10==0)
        {
            samples.pendulum={wrap_angle(angle),wrap_angle(angle),now,true};
            samples.motor={wrap_angle(wheel_angle),wrap_angle(wheel_angle),now,true};
        }
        controller.update(samples,now);
        if(!started && controller.get_state().ready) { assert(controller.enable()); started=true; }
        const auto & state=controller.get_state();
        assert(!started || state.enabled);
        const double acceleration=63.05314*std::sin(angle-real_balance)+.0626649*wheel-183.6947*state.torque_nm;
        const double wheel_acceleration=-63.05314*std::sin(angle-real_balance)-.552898*wheel+1620.754*state.torque_nm;
        angle+=.0005*speed;
        speed+=.0005*acceleration;
        wheel_angle+=.0005*wheel;
        wheel+=.0005*wheel_acceleration;
    }
    const auto learned=controller.get_balance_calibration();
    std::fprintf(stderr,"high offset mode %u ref %.3f valid %u phase %u\n",
                 static_cast<unsigned>(mode),controller.get_state().balance_reference_rad*180/M_PI,
                 learned.valid,controller.get_state().balance_phase);
    assert(learned.valid==1);
    assert(std::abs(learned.reference_mdeg-8000)<100);
    assert(std::abs(controller.get_state().balance_reference_rad*180/M_PI-8.0)<.1);
}

static void check_validation_boundary_and_partial_batch_discard()
{
    BenchSettings settings;
    settings.motor_period_us = settings.pendulum_period_us = 1000;
    settings.control_period_us = 500;
    settings.torque_constant_unm_a = 100000;
    settings.current_limit_ma = 2000;
    settings.torque_limit_unm = 75000;
    settings.lqr_angle_gain_micro = -900000;
    settings.lqr_pendulum_rate_gain_micro = -100000;
    settings.lqr_wheel_rate_gain_micro = -1000;
    settings.balance_adaptation_enabled = 1;
    settings.balance_adaptation_time_ms = 10000;
    settings.balance_max_rate_mdeg_s = 1000;
    LqrController controller;
    controller.apply_settings(settings);
    EncoderSamples samples;
    samples.read_mode = settings.read_mode;

    int64_t now = 1000000;
    for (int step = 0; step < 6; ++step)
    {
        samples.pendulum = {0.0F, 0.0F, now, true};
        samples.motor = {0.0F, 0.0F, now, true};
        controller.update(samples, now);
        now += 1000;
    }
    assert(controller.enable());

    // Acumula um sublote parcial (< 32 ticks) e sai da faixa estável: o sublote
    // precisa ser descartado para que a validação exija uma janela cheia de 60 s.
    constexpr int ticks_per_window = 60000000 / 500;
    for (int step = 0; step < 15; ++step)
    {
        if (step % 2 == 0)
        {
            samples.pendulum = {0.0F, 0.0F, now, true};
            samples.motor = {0.0F, 0.0F, now, true};
        }
        controller.update(samples, now);
        now += 500;
    }
    samples.pendulum = {wrap_angle(0.05F), wrap_angle(0.05F), now, true};
    samples.motor = {0.0F, 0.0F, now, true};
    controller.update(samples, now);
    now += 500;

    // Volta à condição estável e executa exatamente ticks_per_window passos de 500 us.
    for (int step = 0; step < ticks_per_window - 1; ++step)
    {
        if (step % 2 == 0)
        {
            samples.pendulum = {0.0F, 0.0F, now, true};
            samples.motor = {0.0F, 0.0F, now, true};
        }
        controller.update(samples, now);
        assert(controller.get_balance_calibration().valid == 0);
        now += 500;
    }
    samples.pendulum = {0.0F, 0.0F, now, true};
    samples.motor = {0.0F, 0.0F, now, true};
    controller.update(samples, now);
    assert(controller.get_balance_calibration().valid == 1);
}

/**
 * @brief Verifica o limite direcional de tensão e o alívio do torque em saturação.
 */
static void check_voltage_anti_windup()
{
    BenchSettings settings;
    settings.motor_voltage_limit_mv = 6928;
    settings.motor_supply_mv = 14000;
    settings.motor_resistance_mohm = 11577;
    settings.motor_period_us = settings.pendulum_period_us = 5000;
    settings.torque_constant_unm_a = 91888;
    settings.torque_limit_unm = 75000;
    settings.current_limit_ma = 3000;
    settings.lqr_angle_gain_micro = -900000;
    settings.lqr_pendulum_rate_gain_micro = -100000;
    settings.lqr_wheel_rate_gain_micro = -800;
    settings.balance_adaptation_enabled = 1;

    for (const float rotation : {-1.0F, 1.0F})
    {
        for (const bool braking : {false, true})
        {
            LqrController controller;
            controller.apply_settings(settings);
            EncoderSamples samples;
            // A +60 rad/s há ~26 mN·m para acelerar e ~84 mN·m para frear.
            // Pede +48 mN·m ou -72 mN·m, conforme a posição da haste.
            const float angle_rad = braking ? -rotation * .134F : 0.0F;
            for (int step = 0; step < 60; ++step)
            {
                const int64_t now_us = 1000000 + step * 5000LL;
                const float wheel_rad = wrap_angle(rotation * step * .3F);
                samples.pendulum = {wrap_angle(angle_rad), wrap_angle(angle_rad), now_us, true};
                samples.motor = {wheel_rad, wheel_rad, now_us, true};
                controller.update(samples, now_us);
                if (step == 1)
                    assert(controller.enable());
            }
            const auto & state = controller.get_state();
            assert(state.enabled);
            assert(controller.get_balance_calibration().valid == 0);
            if (braking)
                assert(state.balance_reference_rad * rotation < 0.0F);
            else
            {
                assert(state.balance_phase == 5);
                assert(state.balance_reference_rad == 0.0F);
            }
        }
    }
}

/**
 * @brief Verifica a recuperação após a retirada de carga no modelo da bancada.
 * @param loaded_deg Ângulo de equilíbrio com a carga em graus.
 * @param noise_state Semente do ruído de posição dos encoders.
 */
static void check_load_release(double loaded_deg, uint32_t noise_state)
{
    BenchSettings settings;
    settings.motor_period_us = settings.pendulum_period_us = 1000;
    settings.control_period_us = 250;
    settings.pendulum_filter_cutoff_hz = settings.pendulum_rate_cutoff_hz = 12;
    settings.wheel_limit_mrad_s = 500000;
    settings.torque_constant_unm_a = 91888;
    settings.current_limit_ma = 3000;
    settings.torque_limit_unm = 1000000;
    settings.motor_supply_mv = 14000;
    settings.motor_voltage_limit_mv = 6928;
    settings.motor_resistance_mohm = 11577;
    settings.lqr_angle_gain_micro = -987467;
    settings.lqr_pendulum_rate_gain_micro = -325102;
    settings.lqr_wheel_rate_gain_micro = -6000;
    settings.balance_adaptation_enabled = 1;
    settings.balance_adaptation_time_ms = 1000;
    settings.balance_max_rate_mdeg_s = 3000;

    LqrController controller;
    controller.apply_settings(settings);
    const auto loaded_mdeg = static_cast<int32_t>(std::lround(loaded_deg * 1000));
    assert(controller.restore_balance({1, balance_signature(settings), loaded_mdeg}));
    LowPassFilter rod_filter, wheel_filter;
    assert(rod_filter.configure(FilterType::IIR, 1, 12, 1000));
    assert(wheel_filter.configure(FilterType::IIR, 1, 20, 1000));
    EncoderSamples samples;
    constexpr double dt_s = .00025;
    constexpr double degree = M_PI / 180.0;
    constexpr double rad_per_count = full_turn_rad / 4096.0;
    const auto noisy_sample = [&](double true_rad) {
        noise_state = 1664525U * noise_state + 1013904223U;
        const double noise = .65 * degree * std::sqrt(12) * (noise_state / 4294967295.0 - .5);
        return std::round(true_rad / rad_per_count) * rad_per_count + noise;
    };
    double angle_rad = loaded_deg * degree;
    double body_speed_rad_s = 0.0;
    double wheel_angle_rad = 0.0;
    double wheel_speed_rad_s = 0.0;
    double peak_angle_rad = 0.0;
    bool enabled = false;
    for (int step = 0; step < 40000; ++step)
    {
        const int64_t now_us = 1000000 + step * 250LL;
        if (step % 4 == 0)
        {
            const double body_raw = noisy_sample(angle_rad);
            const double wheel_raw = noisy_sample(wheel_angle_rad);
            samples.pendulum = {
              wrap_angle(rod_filter.process(body_raw)), wrap_angle(body_raw), now_us, true};
            samples.motor = {
              wrap_angle(wheel_filter.process(wheel_raw)), wrap_angle(wheel_raw), now_us, true};
        }
        controller.update(samples, now_us);
        const auto & state = controller.get_state();
        if (!enabled && state.ready)
        {
            assert(controller.enable());
            enabled = true;
        }
        assert(!enabled || state.enabled);

        // Equilíbrio carregado por um segundo e retirada em um passo, com
        // saturação aproximada por tensão, resistência e fem da roda.
        const double balance_rad = step < 4000 ? loaded_deg * degree : 0.0;
        const double emf_v = .091888 / 1.5 * wheel_speed_rad_s;
        const double torque_nm = std::clamp(static_cast<double>(state.torque_nm),
                                            (-6.928 - emf_v) * .091888 / 11.577,
                                            (6.928 - emf_v) * .091888 / 11.577);
        const double acceleration_rad_s2 = 63.05314 * std::sin(angle_rad - balance_rad) +
                                           .0626649 * wheel_speed_rad_s - 183.6947 * torque_nm;
        body_speed_rad_s += acceleration_rad_s2 * dt_s;
        angle_rad += body_speed_rad_s * dt_s;
        wheel_speed_rad_s +=
          (-acceleration_rad_s2 - .490233 * wheel_speed_rad_s + 1437.0593 * torque_nm) * dt_s;
        wheel_angle_rad += wheel_speed_rad_s * dt_s;
        peak_angle_rad = std::max(peak_angle_rad, std::abs(angle_rad));
    }
    const auto & state = controller.get_state();
    std::fprintf(stderr,
                 "load %.1f°, peak %.2f°, final %.2f°, reference %.2f°\n",
                 loaded_deg,
                 peak_angle_rad / degree,
                 angle_rad / degree,
                 state.balance_reference_rad / degree);
    assert(enabled);
    assert(peak_angle_rad < 8.0 * degree);
    assert(std::abs(angle_rad) < .8 * degree);
    assert(std::abs(state.balance_reference_rad) < .5 * degree);
    assert(controller.get_balance_calibration().reference_mdeg == loaded_mdeg);
}

int main()
{
    check_bounds_and_saturation();
    check_voltage_anti_windup();
    check_load_release(-5.5, 2345);
    check_load_release(5.5, 1821);
    check_validation_boundary_and_partial_batch_discard();
    check_validation_survives_short_torque_peaks(false);
    check_validation_survives_short_torque_peaks(true);
    check_fast_recovery_and_reversal(ReadMode::ANALOG);
    check_fast_recovery_and_reversal(ReadMode::I2C);
    check_fast_recovery_and_reversal(ReadMode::ANALOG,true);
    check_fast_recovery_and_reversal(ReadMode::I2C,true);
    for (const auto mode : {ReadMode::ANALOG,ReadMode::I2C})
        for (double offset : {-.5,.5})
            for (bool reversed : {false,true})
                recover(mode,offset,reversed);
    // Peso constante desloca o equilíbrio para perto do batente: a referência
    // precisa ser aceita acima de 5° e ficar dentro do limite de segurança.
    check_high_offset_adaptation(ReadMode::ANALOG);
    check_high_offset_adaptation(ReadMode::I2C);
    recover(ReadMode::ANALOG,.5,false,true);
    recover(ReadMode::ANALOG,.5,false,false,60000);
}
