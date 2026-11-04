#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "control/Controller.h"
#include "encoders/angle_math.h"
#include "filters/low_pass_filter.h"
#include "telemetry/serial_framing.h"

static void recover(ReadMode mode, double real_balance_deg, bool reversed, bool noisy = false, uint32_t window_ms = 15000)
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
    settings.pendulum_reverse = reversed;
    if (reversed)
    {
        settings.lqr_angle_gain_micro *= -1;
        settings.lqr_pendulum_rate_gain_micro *= -1;
    }
    Controller controller;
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
        assert(std::abs(state.balance_reference_rad) <= 2 * M_PI / 180 + 1e-6);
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
                 learned.version,std::sqrt(initial_square/initial_count),std::sqrt(final_square/final_count),controller.get_state().balance_phase);
    assert(learned.version == 1);
    assert(std::abs(learned.reference_mdeg/1000.0-(reversed ? -1 : 1)*real_balance_deg)<.1);
    assert(std::sqrt(final_square/final_count)<(noisy ? 2.5 : .5));
    assert(std::sqrt(final_square/final_count)<std::sqrt(initial_square/initial_count)*(noisy ? .5 : .2));
    Controller restored;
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
        settings.balance_max_offset_mdeg=100;
        settings.balance_max_rate_mdeg_s=10;
        Controller controller;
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
            assert(std::abs(state.balance_reference_rad)<=.1*M_PI/180+1e-7);
            assert(std::abs(state.balance_reference_rad-previous_reference)<=.01*M_PI/180*.005+1e-7);
            previous_reference=state.balance_reference_rad;
        }
        assert(controller.get_balance_calibration().version==0);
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
    Controller controller;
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
      controller.get_state().balance_reference_rad*180/M_PI,controller.get_balance_calibration().version);
    assert(reversed);
    // Com atrito seco, comparar a descarga do momento inicial de 12 rad/s;
    // o modelo não admite exigir a mesma ondulação do caso puramente viscoso.
    assert(std::sqrt(first_square/first_count)<(friction ? 2.5 : .75));
    assert(std::sqrt(last_square/last_count)<(friction ? 2.5 : .75));
    assert(std::abs(controller.get_state().balance_reference_rad*180/M_PI+.5)<(friction ? .2 : .1));
    assert(controller.get_balance_calibration().version==1);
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
    Controller controller;
    controller.apply_settings(settings);
    EncoderSamples samples;
    bool started=false,saturated=false;
    for(int step=0;step<24000;++step)
    {
        const int64_t now=1000000+step*5000LL;
        const bool pulse=step>0 && step%400==0;
        const float reference=controller.get_state().balance_reference_rad;
        const float angle=reference+(pulse ? (displaced ? .035F : .012F) : 0);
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
    assert(controller.get_balance_calibration().version==(displaced ? 0U : 1U));
}

int main()
{
    check_bounds_and_saturation();
    check_validation_survives_short_torque_peaks(false);
    check_validation_survives_short_torque_peaks(true);
    check_fast_recovery_and_reversal(ReadMode::ANALOG);
    check_fast_recovery_and_reversal(ReadMode::I2C);
    check_fast_recovery_and_reversal(ReadMode::ANALOG,true);
    check_fast_recovery_and_reversal(ReadMode::I2C,true);
    uint8_t payload[BYTES_LENGTH_SETTINGS_SNAPSHOT];
    std::memset(payload,1,sizeof(payload));
    const auto packet = frame_message(MSG_SETTINGS,payload,sizeof(payload));
    assert(packet.length>256 && packet.length<=serial_packet_capacity);
    uint8_t decoded[serial_packet_capacity]{};
    assert(unframe_message(packet.data+1,packet.length-2,decoded)==sizeof(payload));
    assert(std::memcmp(decoded+4,payload,sizeof(payload))==0);
    for (const auto mode : {ReadMode::ANALOG,ReadMode::I2C})
        for (double offset : {-.5,.5})
            for (bool reversed : {false,true})
                recover(mode,offset,reversed);
    recover(ReadMode::ANALOG,.5,false,true);
    recover(ReadMode::ANALOG,.5,false,false,60000);
}
