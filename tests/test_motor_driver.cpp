#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstring>
#include <cstdio>

#include "encoders/AS5600_driver.h"
#include "encoders/angle_math.h"
#include "motor/MotorDriver.h"
#include "motor_hal.h"

static int64_t clock_us = 100000;
static uint32_t duties[3]{};
static uint32_t pending_duties[3]{};
static unsigned adc_read_time_us = 0;
static unsigned adc_noise_reads = 0;
static unsigned adc_current_reads = 0;
static bool adc_freeze_current = false;
static int64_t duty_ready_us[3]{};
static bool pwm_stuck = false;
static int enable_level = 0;
static bool enable_stuck_low = false;
static esp_err_t adc_error = ESP_OK;
static esp_err_t adc_continuous_error = ESP_OK;
static bool adc_continuous_stalled = false;
static bool adc_continuous_started = false;
static uint8_t continuous_pending[512]{};
static uint32_t continuous_pending_bytes = 0;
static int64_t continuous_next_frame_us = 0;
// Atraso do primeiro frame depois do start: simula o DMA acordando no boot.
static unsigned continuous_first_frame_delay_us = 0;
static esp_err_t pwm_error = ESP_OK;
static int voltages_mv[2] = {1650, 1650};
static double rotor_angle = 1.3;
static double previous_field = 0;
static bool tracking = false;
static bool rl_model = false;
static bool kv_model = false;
static bool motion_model = false;
static double mechanical_speed_rad_s = 0;
static double kv_direction = 1;
static double current_alpha = 0;
static double current_beta = 0;
static int64_t electrical_time_us = clock_us;
static double electrical_zero = 0;
static double model_resistance_ohm = 5;
static double model_inductance_h = 0.005;
static FakeDevice encoder_device;
static uint8_t encoder_config_high = 0;
static bool encoder_adc_failed = false;
static unsigned encoder_adc_reads = 0;

esp_err_t i2c_new_master_bus(const i2c_master_bus_config_t *, i2c_master_bus_handle_t * out)
{
    *out = &encoder_device;
    return ESP_OK;
}
esp_err_t i2c_del_master_bus(i2c_master_bus_handle_t) { return ESP_OK; }
esp_err_t i2c_master_bus_add_device(i2c_master_bus_handle_t bus,
                                    const i2c_device_config_t *, i2c_master_dev_handle_t * out)
{
    *out = bus;
    return ESP_OK;
}
esp_err_t i2c_master_bus_rm_device(i2c_master_dev_handle_t) { return ESP_OK; }
esp_err_t i2c_master_bus_reset(i2c_master_bus_handle_t) { return ESP_OK; }
esp_err_t i2c_master_transmit_receive(i2c_master_dev_handle_t device, const uint8_t * reg,
                                      size_t, uint8_t * out, size_t size, int)
{
    if (*reg == 0x07)
    {
        assert(size == 2);
        out[0] = encoder_config_high;
        out[1] = device->config;
        return ESP_OK;
    }
    assert(*reg == 0x0b && size == 5);
    if (device->status_error != ESP_OK)
        return device->status_error;
    const unsigned angle = static_cast<unsigned>(wrap_angle(rotor_angle) * 4096 / full_turn_rad);
    out[0] = 0x20;
    out[1] = out[2] = 0;
    out[3] = static_cast<uint8_t>(angle >> 8);
    out[4] = static_cast<uint8_t>(angle);
    return ESP_OK;
}
esp_err_t i2c_master_transmit(i2c_master_dev_handle_t device, const uint8_t * data, size_t size, int)
{
    assert(size == 3 && data[0] == 0x07);
    encoder_config_high = data[1];
    device->config = data[2];
    ++device->writes;
    return ESP_OK;
}

static void evolve_currents()
{
    while (electrical_time_us < clock_us)
    {
        int64_t next_us = motion_model ? std::min(clock_us, electrical_time_us + 50) : clock_us;
        for (const auto ready_us : duty_ready_us)
            if (ready_us > electrical_time_us)
                next_us = std::min(next_us, ready_us);
        const double dt_s = (next_us - electrical_time_us) / 1e6;
        const double theta = rotor_angle * 7 - electrical_zero;
        const double back_emf = motion_model ? 0.1 / 1.5 * mechanical_speed_rad_s : 0;
        const double alpha_v = (2.0 * duties[0] - duties[1] - duties[2]) / 3 * 12 / 2047 + back_emf * std::sin(theta);
        const double beta_v = (duties[1] * 1.0 - duties[2]) / std::sqrt(3.0) * 12 / 2047 - back_emf * std::cos(theta);
        const double decay = std::exp(-dt_s * model_resistance_ohm / model_inductance_h);
        current_alpha = current_alpha * decay + alpha_v / model_resistance_ohm * (1 - decay);
        current_beta = current_beta * decay + beta_v / model_resistance_ohm * (1 - decay);
        if (motion_model)
        {
            const double torque = 0.1 * (-current_alpha * std::sin(theta) + current_beta * std::cos(theta));
            // Atrito de Coulomb e inércia; o alvo não entra na planta.
            const double friction = std::abs(mechanical_speed_rad_s) > 0.001
              ? std::copysign(0.003, mechanical_speed_rad_s) : std::clamp(torque, -0.003, 0.003);
            mechanical_speed_rad_s += (torque - friction - 0.0001 * mechanical_speed_rad_s) / 0.0001 * dt_s;
            rotor_angle += mechanical_speed_rad_s * dt_s;
        }
        electrical_time_us = next_us;
        for (unsigned index = 0; index < 3; ++index)
            if (duty_ready_us[index] <= electrical_time_us)
                duties[index] = pending_duties[index];
    }
}

esp_err_t gpio_set_level(gpio_num_t pin, int value)
{
    assert(pin == 22);
    if (value == 1)
        for (unsigned index = 0; index < 3; ++index)
        {
            assert(clock_us >= duty_ready_us[index]);
            assert(duties[index] == 1024);  // Ponte só habilita após os três PWMs neutros.
        }
    enable_level = value;
    return ESP_OK;
}
esp_err_t gpio_set_direction(gpio_num_t pin, int mode)
{
    assert(pin == 22 && mode == GPIO_MODE_INPUT_OUTPUT);
    return ESP_OK;
}
int gpio_get_level(gpio_num_t pin)
{
    assert(pin == 22);
    return enable_stuck_low ? 0 : enable_level;
}
esp_err_t ledc_timer_config(const ledc_timer_config_t * config)
{
    assert(config->freq_hz == 25000);
    return ESP_OK;
}
esp_err_t ledc_channel_config(const ledc_channel_config_t *)
{
    return ESP_OK;
}
esp_err_t ledc_set_duty(int, ledc_channel_t channel, uint32_t duty)
{
    assert(duty <= 2047);
    evolve_currents();
    pending_duties[channel] = duty;
    return pwm_error;
}
esp_err_t ledc_update_duty(int, ledc_channel_t channel)
{
    duty_ready_us[channel] = (clock_us / 40 + 1) * 40;
    return ESP_OK;
}
uint32_t ledc_get_duty(int, ledc_channel_t channel)
{
    evolve_currents();
    return pwm_stuck ? 0 : duties[channel];
}
esp_err_t adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t * config,
                               adc_oneshot_unit_handle_t * handle)
{
    assert(config->unit_id == ADC_UNIT_1);
    *handle = &clock_us;
    return ESP_OK;
}
esp_err_t adc_oneshot_io_to_channel(int pin, adc_unit_t * unit, adc_channel_t * channel)
{
    *unit = pin == 13 ? ADC_UNIT_2 : ADC_UNIT_1;
    *channel = pin == 13 ? 13 : (pin == 39 ? 0 : 1);
    return ESP_OK;
}
esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t,
                                     adc_channel_t,
                                     const adc_oneshot_chan_cfg_t *)
{
    return ESP_OK;
}
esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t, adc_channel_t channel, int * raw)
{
    if (channel == 13)
    {
        ++encoder_adc_reads;
        *raw = static_cast<int>(std::lround(400 + 2400 * wrap_angle(rotor_angle) / full_turn_rad));
        return encoder_adc_failed ? ESP_FAIL : ESP_OK;
    }
    if (rl_model || kv_model || tracking || motion_model)
    {
        clock_us += adc_read_time_us / 2;
        evolve_currents();
        const double theta = rotor_angle * 7 - electrical_zero;
        const double alpha = kv_model ? -kv_direction * 0.02 * std::sin(theta) : current_alpha;
        const double beta = kv_model ? kv_direction * 0.02 * std::cos(theta) : current_beta;
        const double current = channel == 0 ? alpha : -0.5 * alpha + std::sqrt(3.0) / 2 * beta;
        // V3.2 Plus medida: ambos os canais crescem com a corrente de fase.
        *raw = static_cast<int>(std::lround(1650 + current * 500));
        if (adc_noise_reads && ++adc_current_reads % adc_noise_reads == 0)
            *raw += 8;  // Surto isolado de 16 mA; não deve encerrar todo o ensaio.
        if (adc_freeze_current)
            *raw = 1650;
        clock_us += adc_read_time_us - adc_read_time_us / 2;
    }
    else
        *raw = voltages_mv[channel];
    return adc_error;
}
// Converte a corrente simulada no instante da conversão. As duas conversões de
// um frame acontecem 50 us apart, então o valor é avaliado no tempo de cada uma
// (a planta é integrada até esse instante e o relógio é restaurado).
static int continuous_current_raw_at(unsigned index, int64_t at_us)
{
    if (!(rl_model || kv_model || tracking || motion_model))
        return voltages_mv[index];
    const int64_t saved_clock_us = clock_us;
    if (at_us >= electrical_time_us)
    {
        clock_us = at_us;
        evolve_currents();
    }
    const double theta = rotor_angle * 7 - electrical_zero;
    const double alpha = kv_model ? -kv_direction * 0.02 * std::sin(theta) : current_alpha;
    const double beta = kv_model ? kv_direction * 0.02 * std::cos(theta) : current_beta;
    const double current = index == 0 ? alpha : -0.5 * alpha + std::sqrt(3.0) / 2 * beta;
    int raw = static_cast<int>(std::lround(1650 + current * 500));
    if (adc_noise_reads && ++adc_current_reads % adc_noise_reads == 0)
        raw += 8;  // Surto isolado de 16 mA; não deve encerrar todo o ensaio.
    if (adc_freeze_current)
        raw = 1650;
    clock_us = saved_clock_us;
    return raw;
}

// Fila do DMA: um frame (2 conversões = 4 B) a cada 100 us de relógio falso,
// coerente com 20 kHz de taxa total de conversão (50 us por conversão).
static void continuous_push_frame(int64_t frame_start_us)
{
    if (continuous_pending_bytes + 4 > sizeof(continuous_pending))
    {
        // Overrun: descarta o frame mais antigo (equivale a flush_pool).
        std::memmove(continuous_pending, continuous_pending + 4, continuous_pending_bytes - 4);
        continuous_pending_bytes -= 4;
    }
    // Cada canal e avaliado no instante da sua conversao dentro do frame: o
    // firmware carimba A uma conversao (50 us) antes de B. Assim os valores e os
    // carimbos ficam coerentes com o pattern alternado do ADC continuo.
    const int64_t conversion_b_us = frame_start_us + 50;
    uint16_t frame[2] = {
      static_cast<uint16_t>((3U << 12) |
                            static_cast<unsigned>(continuous_current_raw_at(0, frame_start_us))),
      static_cast<uint16_t>((0U << 12) |
                            static_cast<unsigned>(continuous_current_raw_at(1, conversion_b_us)))};
    std::memcpy(continuous_pending + continuous_pending_bytes, frame, sizeof(frame));
    continuous_pending_bytes += sizeof(frame);
}

static void continuous_produce_frames()
{
    if (!adc_continuous_started)
        return;
    if (clock_us - continuous_next_frame_us > 5000)
        continuous_next_frame_us = clock_us - 100 * 100;  // pula lacuna longa
    // Um frame fica pronto quando a segunda conversão (B, a +50 us) termina.
    while (continuous_next_frame_us + 50 <= clock_us)
    {
        continuous_push_frame(continuous_next_frame_us);
        continuous_next_frame_us += 100;
    }
}

esp_err_t adc_continuous_new_handle(const adc_continuous_handle_cfg_t * config,
                                    adc_continuous_handle_t * handle)
{
    assert(config->conv_frame_size == 4);
    assert(config->max_store_buf_size >= config->conv_frame_size);
    assert(config->flags.flush_pool == 1);
    *handle = &clock_us;
    adc_continuous_started = false;
    adc_continuous_stalled = false;
    adc_continuous_error = ESP_OK;
    continuous_pending_bytes = 0;
    continuous_next_frame_us = 0;
    return ESP_OK;
}
esp_err_t adc_continuous_io_to_channel(int pin, adc_unit_t * unit, adc_channel_t * channel)
{
    // ESP32: GPIO39 = ADC1_CH3 (OUT1_CS) e GPIO36 = ADC1_CH0 (OUT2_CS).
    *unit = ADC_UNIT_1;
    *channel = pin == CONFIG_M0_OUT1_CS_GPIO ? 3 : 0;
    return ESP_OK;
}
esp_err_t adc_continuous_config(adc_continuous_handle_t, const adc_continuous_config_t * config)
{
    assert(config->pattern_num == 2);
    assert(config->sample_freq_hz == 20000);
    assert(config->conv_mode == ADC_CONV_SINGLE_UNIT_1);
    assert(config->format == ADC_DIGI_OUTPUT_FORMAT_TYPE1);
    assert(config->adc_pattern[0].channel == 3 && config->adc_pattern[0].unit == ADC_UNIT_1 &&
           config->adc_pattern[0].atten == ADC_ATTEN_DB_12 &&
           config->adc_pattern[0].bit_width == ADC_BITWIDTH_12);
    assert(config->adc_pattern[1].channel == 0 && config->adc_pattern[1].unit == ADC_UNIT_1);
    return ESP_OK;
}
esp_err_t adc_continuous_start(adc_continuous_handle_t)
{
    adc_continuous_started = true;
    continuous_next_frame_us = clock_us + continuous_first_frame_delay_us;
    continuous_pending_bytes = 0;
    return ESP_OK;
}
esp_err_t adc_continuous_stop(adc_continuous_handle_t)
{
    adc_continuous_started = false;
    return ESP_OK;
}
esp_err_t adc_continuous_read(adc_continuous_handle_t,
                              uint8_t * buffer,
                              uint32_t length_max,
                              uint32_t * out_length,
                              uint32_t timeout_ms)
{
    *out_length = 0;
    if (!adc_continuous_started)
        return ESP_ERR_INVALID_STATE;
    if (adc_error != ESP_OK)
        return adc_error;
    if (adc_continuous_error != ESP_OK)
        return adc_continuous_error;
    if (adc_continuous_stalled)
        return ESP_ERR_TIMEOUT;
    continuous_produce_frames();
    if (continuous_pending_bytes == 0)
    {
        // Como no IDF, timeout_ms é convertido em ticks de 10 ms com divisão
        // inteira: abaixo de 10 ms NÃO bloqueia. O firmware não depende mais
        // desse bloqueio (espera em us com esp_rom_delay_us).
        if (timeout_ms < 10)
            return ESP_ERR_TIMEOUT;
        clock_us = continuous_next_frame_us + 50;
        continuous_produce_frames();
        if (continuous_pending_bytes == 0)
            return ESP_ERR_TIMEOUT;
    }
    uint32_t bytes = std::min<uint32_t>(length_max, continuous_pending_bytes);
    bytes -= bytes % 4;  // só entrega frames completos (2 canais)
    if (bytes == 0)
        return ESP_ERR_INVALID_ARG;
    std::memcpy(buffer, continuous_pending, bytes);
    std::memmove(continuous_pending, continuous_pending + bytes, continuous_pending_bytes - bytes);
    continuous_pending_bytes -= bytes;
    *out_length = bytes;
    return ESP_OK;
}
esp_err_t adc_cali_create_scheme_line_fitting(const adc_cali_line_fitting_config_t *,
                                              adc_cali_handle_t * handle)
{
    *handle = &clock_us;
    return ESP_OK;
}
esp_err_t adc_cali_delete_scheme_line_fitting(adc_cali_handle_t)
{
    return ESP_OK;
}
esp_err_t adc_cali_raw_to_voltage(adc_cali_handle_t, int raw, int * value)
{
    *value = raw;
    return ESP_OK;
}
int64_t esp_timer_get_time()
{
    return clock_us;
}
void esp_rom_delay_us(uint32_t duration)
{
    clock_us += duration;
}

static void advance_rotor()
{
    if (motion_model)
        evolve_currents();
    if (kv_model && enable_level)
        rotor_angle += kv_direction * 5 * 0.0005;
    if (tracking && enable_level)
    {
        const double alpha = (2.0 * duties[0] - duties[1] - duties[2]) / 3;
        const double beta = (duties[1] * 1.0 - duties[2]) / std::sqrt(3.0);
        if (std::hypot(alpha, beta) > 1)
        {
            const double field = std::atan2(beta, alpha);
            rotor_angle += angle_difference(field, previous_field) / 7;
            previous_field = field;
        }
    }
}

static AngleSample sample()
{
    advance_rotor();
    return {wrap_angle(rotor_angle), wrap_angle(rotor_angle), clock_us, true};
}

static void test_first_frame_after_start()
{
    // O DMA pode levar ~200 us para entregar o primeiro frame depois do start.
    // O timeout do adc_continuous_read é em ticks de 10 ms e não bloquearia; o
    // firmware precisa esperar em microssegundos com polling.
    MotorDriver driver;
    BenchSettings settings;
    settings.torque_constant_unm_a = 100000;
    continuous_first_frame_delay_us = 150;
    assert(driver.init(settings) == ESP_OK);
    continuous_first_frame_delay_us = 0;
    assert(continuous_pending_bytes == 0);  // nenhum frame disponível ainda
    const int64_t before_us = clock_us;
    clock_us += 20;
    assert(driver.update(sample(), clock_us) == ESP_OK);
    assert(clock_us - before_us >= 200);  // esperou o primeiro frame em us
}

static void offsets(MotorDriver & driver)
{
    for (int index = 0; index < 128; ++index)
    {
        clock_us += 500;
        assert(driver.update(sample(), clock_us) == ESP_OK);
        assert(enable_level == 0);
    }
}

static void test_motion(MotorDriver & driver, const BenchSettings & settings)
{
    MotorCommand command;
    command.mode = MotorMode::VELOCITY;
    command.speed_mrad_s = 10000;
    command.speed_limit_mrad_s = 50000;
    command.torque_limit_unm = 5000;
    command.velocity_kp_micro = 1000;
    command.velocity_ki_micro = 1000;
    assert(driver.command_motion(command, sample(), clock_us));
    double speed_rad_s = 0;
    const double zero_rad = wrap_angle(7 * wrap_angle(rotor_angle));
    const auto tick = [&](bool integrate_plant = true) {
        if (integrate_plant)
        {
            // Planta ideal de inércia e atrito: testa as malhas externas, sem simular o FOC.
            speed_rad_s += (driver.get_torque_nm() - 0.0001 * speed_rad_s) / 0.0001 * 0.0005;
            rotor_angle += speed_rad_s * 0.0005;
        }
        const double theta = 7 * wrap_angle(rotor_angle) - zero_rad;
        const double current_q_a = driver.get_target_current_a();
        const double phase_a = -current_q_a * std::sin(theta);
        const double phase_b = current_q_a * (std::sin(theta) + std::sqrt(3.0) * std::cos(theta)) / 2;
        voltages_mv[0] = static_cast<int>(std::lround(1650 + 500 * phase_a));
        voltages_mv[1] = static_cast<int>(std::lround(1650 + 500 * phase_b));
        clock_us += 500;
        assert(driver.update(sample(), clock_us) == ESP_OK);
        assert(std::abs(driver.get_torque_nm()) <= 0.00501F);
        assert(std::abs(driver.get_target_current_a()) <= settings.current_limit_ma / 1000.0F);
    };
    for (int index = 0; index < 20000; ++index)
        tick();
    assert(std::abs(speed_rad_s - 10) < 0.05);
    assert(driver.get_position_rad() > 2 * full_turn_rad);  // Acumula várias voltas.
    const auto repeated = sample();
    const float position = driver.get_position_rad();
    const float torque = driver.get_torque_nm();
    clock_us += 500;
    assert(driver.update(repeated, clock_us) == ESP_OK);
    assert(driver.get_position_rad() == position && driver.get_torque_nm() == torque);

    // Inverter a referência depois da saturação precisa frear, sem integral acumulada.
    command.speed_mrad_s = -10000;
    assert(driver.command_motion(command, sample(), clock_us));
    tick();
    assert(driver.get_torque_nm() < 0);
    for (int index = 0; index < 20000; ++index)
        tick();
    assert(std::abs(speed_rad_s + 10) < 0.05);

    // Atualizar o modo preserva a origem; posição é multivoltas, não o arco mais curto.
    command.mode = MotorMode::POSITION;
    command.position_mrad = static_cast<int32_t>(std::lround(driver.get_position_rad() * 1000)) + 14000;
    const float origin_position = driver.get_position_rad();
    assert(driver.command_motion(command, sample(), clock_us));
    assert(driver.get_position_rad() == origin_position);
    for (int index = 0; index < 30000; ++index)
        tick();
    assert(std::abs(driver.get_position_rad() - command.position_mrad / 1000.0F) < 0.02);
    assert(std::abs(speed_rad_s) < 0.02);

    command.mode = MotorMode::TORQUE;
    command.torque_unm = -2000;
    command.speed_mrad_s = 0;
    command.speed_limit_mrad_s = 1000;
    assert(driver.command_motion(command, sample(), clock_us));
    assert(std::abs(driver.get_torque_nm() + 0.002F) < 1e-6);
    speed_rad_s = -2;
    tick();
    assert(driver.get_torque_nm() == 0);  // Não acelera além do teto local.
    driver.disable();
    assert(driver.get_mode() == MotorMode::DISABLED && enable_level == 0);
    command.torque_unm = 0;
    assert(driver.command_motion(command, sample(), clock_us));
    assert(driver.get_position_rad() == 0);
    driver.disable();
    command.torque_limit_unm = settings.torque_limit_unm + 1;
    assert(!driver.command_motion(command, sample(), clock_us) && enable_level == 0);
    command.torque_limit_unm = 1000;
    auto stale = sample();
    stale.time_us -= settings.sample_timeout_us + 1;
    assert(!driver.command_motion(command, stale, clock_us) && enable_level == 0);
    assert(driver.command_motion(command, sample(), clock_us));
    clock_us += settings.sample_timeout_us + 1;
    assert(driver.update(sample(), clock_us) != ESP_OK);
    assert(driver.get_mode() == MotorMode::DISABLED && enable_level == 0);
    assert(driver.get_diagnostic().fault == MotorFault::SAMPLE_TIMING);
    voltages_mv[0] = voltages_mv[1] = 1650;
}

static void test_motion_with_current_loop()
{
    MotorDriver driver;
    BenchSettings settings;
    settings.motor_filter_cutoff_hz = 5;
    settings.motor_rate_cutoff_hz = 5;
    settings.torque_constant_unm_a = 100000;
    settings.motor_resistance_mohm = 11278;
    model_resistance_ohm = 11.278;
    model_inductance_h = 0.0012;
    rotor_angle = 6.1;
    previous_field = 0;
    current_alpha = current_beta = 0;
    electrical_time_us = clock_us;
    assert(driver.init(settings) == ESP_OK);
    offsets(driver);
    tracking = true;
    assert(driver.calibrate(sample(), clock_us));
    for (int index = 0; index < 11000 && driver.is_calibrating(); ++index)
    {
        clock_us += 500;
        const auto error = driver.update(sample(), clock_us);
        if (error != ESP_OK)
            std::fprintf(stderr, "Modelo: alinhamento falhou, motivo %u etapa %u\n",
                         static_cast<unsigned>(driver.get_diagnostic().fault), driver.get_identification().stage);
        assert(error == ESP_OK);
    }
    assert(driver.is_calibrated());
    tracking = false;
    electrical_zero = wrap_angle(7 * wrap_angle(rotor_angle));
    motion_model = true;
    mechanical_speed_rad_s = 0;
    current_alpha = current_beta = 0;
    AngleSample published = sample();
    unsigned ticks = 0;
    const auto tick = [&]() {
        clock_us += 500;
        advance_rotor();
        if (++ticks % 10 == 0)
        {
            published = sample();
            published.raw_angle_rad = wrap_angle(published.raw_angle_rad + (ticks % 20 ? 0.003 : -0.003));
        }
        assert(driver.update(published, clock_us) == ESP_OK);
        assert(std::abs(driver.get_torque_nm()) <= 0.010001F);
    };
    MotorCommand command;
    command.mode = MotorMode::TORQUE;
    command.torque_unm = 5000;
    command.torque_limit_unm = 10000;
    assert(driver.command_motion(command, published, clock_us));
    for (int index = 0; index < 40; ++index)
        tick();
    // Corrente do circuito RL acompanha o degrau sem esperar R/Ki ≈ 113 ms.
    assert(std::abs(driver.get_current_q_a() - driver.get_target_current_a()) < 0.005F);
    command.mode = MotorMode::VELOCITY;
    command.torque_unm = 0;
    command.speed_mrad_s = 1000;
    assert(driver.command_motion(command, published, clock_us));
    for (int index = 0; index < 12000; ++index)
        tick();
    assert(std::abs(mechanical_speed_rad_s - 1) < 0.15);
    assert(std::abs(driver.get_speed_rad_s() - mechanical_speed_rad_s) < 0.2);
    assert(driver.get_position_rad() > 4);
    command.mode = MotorMode::POSITION;
    command.speed_mrad_s = 0;
    command.position_mrad = static_cast<int32_t>(std::lround(driver.get_position_rad() * 1000)) + 1000;
    assert(driver.command_motion(command, published, clock_us));
    for (int index = 0; index < 16000; ++index)
        tick();
    assert(std::abs(driver.get_position_rad() - command.position_mrad / 1000.0F) < 0.03);
    assert(std::abs(mechanical_speed_rad_s) < 0.1);
    driver.disable();
    motion_model = false;
    assert(enable_level == 0);
}

static void test_encoder_identification(ReadMode mode, bool reversed)
{
    MotorDriver driver;
    AS5600_driver encoder;
    BenchSettings settings;
    settings.read_mode = mode;
    settings.motor_min_mv = 400;
    settings.motor_max_mv = 2800;
    settings.motor_zero_mdeg = 123000;
    settings.motor_reverse = reversed;
    settings.torque_constant_unm_a = 100000;
    settings.motor_filter_cutoff_hz = 5;
    settings.motor_rate_cutoff_hz = 5;
    settings.filter_order = 3;
    encoder_device = {};
    encoder_device.config = mode == ReadMode::ANALOG ? 0x10 : 0x20;
    // No modo analógico a referência falha; no digital OUT está inutilizável.
    encoder_device.status_error = mode == ReadMode::ANALOG ? ESP_FAIL : ESP_OK;
    encoder_adc_failed = mode == ReadMode::I2C;
    encoder_adc_reads = 0;
    rotor_angle = 6.2;  // O movimento de ida atravessa 2pi.
    previous_field = 0;
    electrical_time_us = clock_us;
    current_alpha = current_beta = 0;
    voltages_mv[0] = voltages_mv[1] = 1650;
    tracking = rl_model = kv_model = false;
    assert(driver.init(settings) == ESP_OK);
    assert(encoder.init({13, 0, 23, 5}, &rotor_angle, settings, true) == ESP_OK);
    offsets(driver);
    AngleSample published = encoder.read_angle();
    assert(published.valid);
    int64_t next_sample_us = clock_us + settings.motor_period_us;
    double filter_difference = 0;
    const auto tick = [&](bool expect_failure = false) {
        clock_us += 500;
        advance_rotor();
        if (clock_us >= next_sample_us)
        {
            published = encoder.read_angle();
            next_sample_us = clock_us + settings.motor_period_us;
            assert(published.valid);
            if (mode == ReadMode::ANALOG)
            {
                // A referência I2C falha de propósito; no passe em que a
                // conferência de CONF roda ela é pulada e a amostra reaproveita
                // a última referência, também inválida.
                assert(!published.i2c_valid);
                if (published.i2c_time_us != 0)
                    assert(published.i2c_error == ESP_FAIL);
            }
            else
                assert(published.i2c_valid && published.voltage_mv == -1);
            // Conversão explícita: angle_math.h tem versões float e double de
            // angle_difference; o máximo é comparado em double.
            filter_difference = std::max<double>(filter_difference,
              std::abs(angle_difference(published.angle_rad, published.raw_angle_rad)));
        }
        const auto error = driver.update(published, clock_us);
        assert(expect_failure || error == ESP_OK);
    };
    tracking = true;
    assert(driver.calibrate(published, clock_us));
    for (unsigned index = 0; index < 10100 && driver.is_calibrating(); ++index)
        tick();
    assert(driver.is_calibrated() && driver.get_identification().stage == 5);
    assert(driver.get_identification().pole_pairs == 7 && enable_level == 0);
    if (mode == ReadMode::ANALOG)
        assert(filter_difference > 0.03 && encoder_adc_reads > 0);
    else
        assert(filter_difference == 0 && encoder_adc_reads == 0 && encoder_device.writes == 0);

    tracking = false;
    const double aligned_angle = rotor_angle;
    MotorCommand motion;
    motion.mode = MotorMode::TORQUE;
    motion.torque_unm = 500;
    motion.speed_limit_mrad_s = 50000;
    assert(driver.command_motion(motion, published, clock_us));
    assert(driver.get_torque_nm() > 0);
    assert((driver.get_target_current_a() > 0) != reversed);
    for (int index = 0; index < 40; ++index)
    {
        rotor_angle += reversed ? -0.005 : 0.005;
        tick();
    }
    assert(driver.get_position_rad() > 0.1F && driver.get_speed_rad_s() > 0);
    driver.disable();
    rotor_angle = aligned_angle;
    for (int index = 0; index < 20; ++index)
        tick();
    rl_model = true;
    electrical_zero = rotor_angle * 7;
    assert(driver.measure_rl(published, clock_us));
    for (unsigned index = 0; index < 10000 && driver.is_calibrating(); ++index)
        tick();
    assert(driver.get_identification().stage == 10 && enable_level == 0);
    assert(std::abs(driver.get_identification().resistance_mohm - 5000) < 150);
    // Carimbo por canal (R1): A uma conversao (50 us) antes de B; sem isso o
    // eixo que escolhe A sai com L ~+40% (7040 uH no harness).
    assert(std::abs(driver.get_identification().inductance_d_uh - 5000) < 600);
    assert(std::abs(driver.get_identification().inductance_q_uh - 5000) < 600);
    assert(std::abs(driver.get_identification().inductance_d_uh -
                    driver.get_identification().inductance_q_uh) < 500);

    // R/L rápido: com o ADC contínuo o pulso mínimo inclui a espera por uma
    // conversão nova em us; tau ~80 us ainda permite o atraso adaptativo cair
    // abaixo de 100 us. Incluir latência do PWM e uma leitura ruidosa a cada 23.
    model_resistance_ohm = 12.393;
    model_inductance_h = 0.001;
    adc_read_time_us = 8;
    adc_noise_reads = 23;
    assert(driver.measure_rl(published, clock_us));
    for (unsigned index = 0; index < 10000 && driver.is_calibrating(); ++index)
        tick();
    assert(driver.get_identification().stage == 10 && enable_level == 0);
    assert(std::abs(driver.get_identification().resistance_mohm - 12393) < 800);
    assert(std::abs(driver.get_identification().inductance_d_uh - 1000) < 300);
    assert(std::abs(driver.get_identification().inductance_q_uh - 1000) < 300);
    assert(driver.get_diagnostic().inductance.delay_us < 100);
    assert(driver.get_diagnostic().inductance.status == InductanceStatus::ACCEPTED);
    adc_read_time_us = adc_noise_reads = 0;
    model_resistance_ohm = 5;
    model_inductance_h = 0.005;
    // Refazer R antes de KV, pois esse modelo usa 5 Ohm.
    assert(driver.measure_rl(published, clock_us));
    for (unsigned index = 0; index < 10000 && driver.is_calibrating(); ++index)
        tick();
    assert(driver.get_identification().stage == 10);

    rl_model = false;
    kv_model = true;
    // Vq acompanha o sentido aprendido no alinhamento; o rotor segue esse comando.
    kv_direction = reversed ? -1 : 1;
    assert(driver.measure_kv(published, clock_us));
    for (unsigned index = 0; index < 20000 && driver.is_calibrating(); ++index)
        tick();
    assert(driver.get_identification().stage == 10 && enable_level == 0);
    assert(driver.get_identification().kv_milli > 100000 &&
           driver.get_identification().kv_milli < 145000);
    kv_model = false;
    kv_direction = 1;
    rl_model = true;
    assert(driver.measure_rl(published, clock_us));
    for (unsigned index = 0; index < 2000 && driver.get_identification().stage != 7; ++index)
        tick();
    assert(driver.get_identification().stage == 7);
    adc_freeze_current = true;
    for (unsigned index = 0; index < 10000 && driver.is_calibrating(); ++index)
        tick(true);
    const auto missing_response = driver.get_diagnostic();
    assert(missing_response.fault == MotorFault::INDUCTANCE && enable_level == 0);
    assert(missing_response.inductance.status == InductanceStatus::SIGNAL_LOW);
    assert(missing_response.inductance.attempts == 96 && missing_response.inductance.batches == 0);
    assert(driver.get_identification().stage == 11);
    adc_freeze_current = false;
    rl_model = false;
    encoder_adc_failed = false;
}

// Leitura perdida durante a varredura: o giro entre a última amostra válida e a
// seguinte é integrado de uma vez, então a contagem de polos não se perde.
static void test_lost_sample_tolerance(ReadMode mode)
{
    MotorDriver driver;
    BenchSettings settings;
    settings.read_mode = mode;
    settings.motor_min_mv = 400;
    settings.motor_max_mv = 2800;
    settings.motor_filter_cutoff_hz = 5;
    settings.motor_rate_cutoff_hz = 5;
    settings.filter_order = 3;
    rotor_angle = 6.2;
    previous_field = 0;
    electrical_time_us = clock_us;
    current_alpha = current_beta = 0;
    tracking = rl_model = kv_model = false;
    assert(driver.init(settings) == ESP_OK);
    offsets(driver);
    tracking = true;
    auto published = sample();
    assert(driver.calibrate(published, clock_us));
    int64_t next_sample_us = clock_us + settings.motor_period_us;
    unsigned sample_count = 0;
    unsigned lost_samples = 0;
    for (unsigned index = 0; index < 10100 && driver.is_calibrating(); ++index)
    {
        clock_us += 500;
        advance_rotor();
        if (clock_us >= next_sample_us)
        {
            next_sample_us = clock_us + settings.motor_period_us;
            published = sample();
            // Uma leitura perdida a cada 97 amostras, como os NACK da bancada.
            if (++sample_count % 97 == 0)
            {
                published.valid = false;
                published.stage = "STATUS_READ";
                published.error = ESP_ERR_INVALID_STATE;
                ++lost_samples;
            }
        }
        assert(driver.update(published, clock_us) == ESP_OK);
    }
    assert(lost_samples >= 10);
    assert(driver.is_calibrated() && driver.get_identification().stage == 5);
    assert(driver.get_identification().pole_pairs == 7 && enable_level == 0);
    tracking = false;
}

int main(int argc, char ** argv)
{
    if (argc == 2)
    {
        const ReadMode mode = std::strcmp(argv[1], "ANALOG") == 0 ? ReadMode::ANALOG : ReadMode::I2C;
        for (const bool reversed : {false, true})
            test_encoder_identification(mode, reversed);
        test_lost_sample_tolerance(mode);
        return 0;
    }
    test_first_frame_after_start();
    MotorDriver driver;
    BenchSettings settings;
    settings.torque_constant_unm_a = 100000;
    assert(driver.init(settings) == ESP_OK);
    assert(!driver.arm());  // Sem alinhamento não existe zero elétrico.
    assert(!driver.enable() && !driver.calibrate(sample(), clock_us));
    offsets(driver);
    voltages_mv[0] = 1700;  // +0,100 A na fase A.
    voltages_mv[1] = 1625;  // -0,050 A na fase B.
    clock_us += 500;
    assert(driver.update(sample(), clock_us) == ESP_OK && enable_level == 0);
    assert(driver.get_diagnostic().currents_valid);
    assert(std::abs(driver.get_diagnostic().phase_a_a - 0.1F) < 1e-6);
    assert(std::abs(driver.get_diagnostic().phase_b_a + 0.05F) < 1e-6);
    assert(std::abs(driver.get_diagnostic().phase_c_a + 0.05F) < 1e-6);
    assert(driver.get_diagnostic().adc_voltage_a_mv == 1700);
    assert(driver.get_diagnostic().adc_voltage_b_mv == 1625);
    assert(driver.get_diagnostic().offset_a_mv == 1650 && driver.get_diagnostic().offset_b_mv == 1650);
    voltages_mv[0] = voltages_mv[1] = 1650;
    tracking = true;
    assert(driver.calibrate(sample(), clock_us));
    assert(enable_level == 1);
    for (int index = 0; index < 10001 && driver.is_calibrating(); ++index)
    {
        clock_us += 500;
        assert(driver.update(sample(), clock_us) == ESP_OK);
    }
    assert(driver.is_calibrated() && !driver.is_calibrating() && enable_level == 0);
    assert(driver.get_identification().pole_pairs == 7);
    // Armar liga a ponte com alvo zero; o LQR continua separado.
    assert(driver.arm() && enable_level == 1 && driver.is_enabled());
    assert(driver.get_target_current_a() == 0);
    clock_us += 500;
    assert(driver.update(sample(), clock_us) == ESP_OK);
    assert(driver.get_target_current_a() == 0);
    driver.disable();
    assert(!driver.is_enabled() && enable_level == 0);
    tracking = false;  // Ensaio do PI mantém o rotor na posição alinhada.
    assert(driver.enable() && enable_level == 1);
    // A tensão deve corrigir o erro medido: Id positivo gera Vd negativo.
    const float theta = static_cast<float>(7 * rotor_angle) -
                        wrap_angle(static_cast<float>(7 * rotor_angle));
    voltages_mv[0] = static_cast<int>(std::lround(1650 + 0.1 * std::cos(theta) * 500));
    voltages_mv[1] = static_cast<int>(std::lround(
      1650 + (-0.05 * std::cos(theta) + std::sqrt(3.0) * 0.05 * std::sin(theta)) * 500));
    driver.set_torque(0);
    clock_us += 500;
    assert(driver.update(sample(), clock_us) == ESP_OK);
    assert(driver.get_current_d_a() > 0.09F);
    esp_rom_delay_us(40);
    evolve_currents();
    const double alpha_v = (2.0 * duties[0] - duties[1] - duties[2]) / 3 * 12 / 2047;
    assert(alpha_v < -0.09);  // Realimentação negativa, sem impor sinal pelo alvo de torque.
    voltages_mv[0] = voltages_mv[1] = 1650;
    // Alvo suavizado: um degrau de 5 ms (200 Hz) vira rampa nos ticks de 500 us
    // do FOC. get_target_current_a() continua sendo o alvo final (telemetria);
    // get_applied_current_a() é o valor realmente entregue ao PI/feedforward.
    driver.set_torque(1.0F);
    const float step_a = driver.get_target_current_a();
    assert(std::abs(step_a - 0.1F) < 1e-6);
    assert(driver.get_applied_current_a() == 0.0F);  // ainda não houve tick
    clock_us += 500;
    assert(driver.update(sample(), clock_us) == ESP_OK);
    const float first_a = driver.get_applied_current_a();
    // O primeiro tick avança dt/control_period da diferença (elapsed real,
    // aqui 540 us por causa do esp_rom_delay_us(40) do teste): não salta ao
    // alvo final como faria o ZOH.
    assert(first_a > 0.0F && first_a < 0.2F * step_a);
    // O PI e o feedforward usam o valor suavizado: a tensão de quadratura
    // registrada no tick seguinte reflete ~ applied, não o degrau final. Com o
    // alvo final (0,1 A) e kp = 1 a tensão seria ~0,15 V já no primeiro tick.
    clock_us += 500;
    assert(driver.update(sample(), clock_us) == ESP_OK);
    assert(driver.get_drive_diagnostic().voltage_q_v > 0.001F);
    assert(driver.get_drive_diagnostic().voltage_q_v < 0.05F);
    // A cada tick de 500 us o valor aplicado avança linearmente 0,1 do degrau.
    const float increment_a = step_a * 500.0F / 5000.0F;
    for (int index = 3; index <= 9; ++index)
    {
        clock_us += 500;
        assert(driver.update(sample(), clock_us) == ESP_OK);
        assert(std::abs((driver.get_applied_current_a() - first_a) - increment_a * (index - 1)) < 1e-4F);
    }
    clock_us += 500;
    assert(driver.update(sample(), clock_us) == ESP_OK);
    // Ao completar control_period_us a rampa converge ao alvo final.
    assert(std::abs(driver.get_applied_current_a() - step_a) < 1e-5F);
    // Alvo constante: nenhum atraso adicional depois de convergido.
    clock_us += 500;
    assert(driver.update(sample(), clock_us) == ESP_OK);
    assert(driver.get_applied_current_a() == step_a);
    // Novo alvo no meio da rampa parte do valor aplicado, sem degrau.
    driver.set_torque(0.0F);
    clock_us += 500;
    assert(driver.update(sample(), clock_us) == ESP_OK);
    assert(driver.get_applied_current_a() < step_a);
    assert(driver.get_applied_current_a() > 0.5F * step_a);
    // Desligar zera o valor aplicado na hora (segurança).
    driver.disable();
    assert(driver.get_applied_current_a() == 0.0F);
    assert(!driver.is_enabled() && driver.get_target_current_a() == 0 && enable_level == 0);
    tracking = false;
    test_motion(driver, settings);
    driver.apply_settings(settings);
    offsets(driver);
    model_resistance_ohm = 0.5;
    model_inductance_h = 0.0005;
    tracking = true;
    assert(driver.calibrate(sample(), clock_us));
    float maximum_current_a = 0;
    for (int index = 0; index < 10001 && driver.is_calibrating(); ++index)
    {
        clock_us += 500;
        assert(driver.update(sample(), clock_us) == ESP_OK);
        const auto & diagnostic = driver.get_diagnostic();
        maximum_current_a = std::max(maximum_current_a,
          std::max({std::abs(diagnostic.phase_a_a), std::abs(diagnostic.phase_b_a),
                    std::abs(diagnostic.phase_c_a)}));
    }
    // O degrau anterior de 0,5 V demandava 1 A neste motor e disparava a proteção.
    assert(driver.is_calibrated() && driver.get_identification().pole_pairs == 7);
    assert(maximum_current_a > 0.1F && maximum_current_a < 0.25F && enable_level == 0);
    tracking = false;
    model_resistance_ohm = 5;
    model_inductance_h = 0.005;
    electrical_zero = rotor_angle * 7;
    rl_model = true;
    assert(driver.measure_rl(sample(), clock_us));
    for (int index = 0; index < 10000 && driver.is_calibrating(); ++index)
    {
        clock_us += 500;
        assert(driver.update(sample(), clock_us) == ESP_OK);
    }
    assert(driver.get_identification().stage == 10 && enable_level == 0);
    assert(std::abs(driver.get_identification().resistance_mohm - 5000) < 150);
    // Carimbo por canal (R1): o canal A e convertido 50 us antes do B, entao
    // Ld e Lq precisam fechar perto do modelo e simetricos entre si. Com o
    // carimbo antigo (fim do frame para os dois) o eixo que escolhe o canal A
    // saia com L ~+50% (7593 uH no harness).
    assert(std::abs(driver.get_identification().inductance_d_uh - 5000) < 600);
    assert(std::abs(driver.get_identification().inductance_q_uh - 5000) < 600);
    assert(std::abs(driver.get_identification().inductance_d_uh -
                    driver.get_identification().inductance_q_uh) < 500);

    // Pulso curto: o atraso adaptativo chega a poucas dezenas de us, abaixo do
    // período de amostragem do ADC contínuo. A leitura do pulso precisa esperar
    // uma conversão nova em us (o timeout em ms do driver não bloqueia); senão
    // reutiliza a amostra anterior ao degrau e response_a/pulse_us ficam errados.
    model_resistance_ohm = 12.393;
    model_inductance_h = 0.001;
    electrical_zero = rotor_angle * 7;
    assert(driver.measure_rl(sample(), clock_us));
    bool accepted_pulse = false;
    for (int index = 0; index < 10000 && driver.is_calibrating(); ++index)
    {
        clock_us += 500;
        assert(driver.update(sample(), clock_us) == ESP_OK);
        const auto & pulse = driver.get_diagnostic().inductance;
        if (pulse.status == InductanceStatus::ACCEPTED)
        {
            accepted_pulse = true;
            assert(pulse.response_a > 0.0F);
            assert(pulse.pulse_us > 0);
        }
    }
    assert(accepted_pulse);
    assert(driver.get_identification().stage == 10 && enable_level == 0);
    assert(std::abs(driver.get_identification().inductance_d_uh - 1000) < 400);
    assert(std::abs(driver.get_identification().inductance_q_uh - 1000) < 400);
    model_resistance_ohm = 5;
    model_inductance_h = 0.005;
    electrical_zero = rotor_angle * 7;
    // Refazer R com o modelo de 5 Ohm: a medida rápida anterior deixou 12,4 Ohm
    // identificado, e o ensaio de KV deriva Kt de Kv e R.
    assert(driver.measure_rl(sample(), clock_us));
    for (int index = 0; index < 10000 && driver.is_calibrating(); ++index)
    {
        clock_us += 500;
        assert(driver.update(sample(), clock_us) == ESP_OK);
    }
    assert(driver.get_identification().stage == 10 && enable_level == 0);

    rl_model = false;
    kv_model = true;
    assert(driver.measure_kv(sample(), clock_us));
    for (int index = 0; index < 20000 && driver.is_calibrating(); ++index)
    {
        clock_us += 500;
        assert(driver.update(sample(), clock_us) == ESP_OK);
    }
    assert(driver.get_identification().stage == 10 && enable_level == 0);
    assert(driver.get_identification().kv_milli > 100000 &&
           driver.get_identification().kv_milli < 145000);
    assert(driver.get_identification().torque_constant_unm_a > 100000 &&
           driver.get_identification().torque_constant_unm_a < 140000);
    kv_model = false;
    assert(driver.measure_rl(sample(), clock_us));
    // Uma leitura perdida é descartada; três seguidas interrompem o ensaio.
    for (unsigned lost = 1; lost <= 3; ++lost)
    {
        clock_us += 500;
        auto invalid = sample();
        invalid.valid = false;
        const esp_err_t result = driver.update(invalid, clock_us);
        assert(lost < 3 ? result == ESP_OK : result != ESP_OK);
        assert(lost < 3 ? driver.is_calibrating() : !driver.is_calibrating());
    }
    assert(!driver.is_calibrated() && !driver.is_calibrating() && enable_level == 0);
    assert(driver.get_diagnostic().currents_valid);  // Fases medidas antes de validar o ângulo.
    const struct
    {
        const char * stage;
        MotorFault fault;
    } encoder_errors[] = {{"CONFIG_READ", MotorFault::ENCODER_CONFIG_READ},
                          {"CONFIG_WRITE", MotorFault::ENCODER_CONFIG_WRITE},
                          {"CONFIG_VERIFY", MotorFault::ENCODER_CONFIG_VERIFY},
                          {"SETTLING", MotorFault::ENCODER_SETTLING},
                          {"ADC", MotorFault::ENCODER_ADC},
                          {"ADC_RANGE", MotorFault::ENCODER_ADC_RANGE},
                          {"ADC_SATURATED", MotorFault::ENCODER_ADC_SATURATED},
                          {"STATUS_READ", MotorFault::ENCODER_STATUS},
                          {"MAGNET", MotorFault::ENCODER_MAGNET}};
    for (const auto & entry : encoder_errors)
    {
        driver.apply_settings(settings);
        offsets(driver);
        assert(driver.calibrate(sample(), clock_us));
        AngleSample failed_encoder;
        for (unsigned attempt = 1; attempt <= 3; ++attempt)
        {
            clock_us += 500;
            failed_encoder = sample();
            failed_encoder.valid = false;
            failed_encoder.stage = entry.stage;
            failed_encoder.error = ESP_ERR_INVALID_RESPONSE;
            const esp_err_t result = driver.update(failed_encoder, clock_us);
            assert(attempt < 3 ? result == ESP_OK : result == ESP_ERR_INVALID_RESPONSE);
        }
        assert(driver.get_diagnostic().fault == entry.fault && enable_level == 0);
        assert(driver.get_diagnostic().currents_valid);
        // Reinício também preserva a origem e rejeita antes de habilitar.
        assert(!driver.calibrate(failed_encoder, clock_us));
        assert(driver.get_diagnostic().error == ESP_ERR_INVALID_RESPONSE);
    }
    driver.apply_settings(settings);
    offsets(driver);
    assert(driver.calibrate(sample(), clock_us));
    adc_error = ESP_FAIL;
    clock_us += 500;
    assert(driver.update(sample(), clock_us) == ESP_FAIL);
    assert(enable_level == 0 && driver.get_identification().stage == 11);
    assert(driver.get_diagnostic().fault == MotorFault::ADC);
    assert(!driver.get_diagnostic().currents_valid);
    adc_error = ESP_OK;
    driver.apply_settings(settings);
    offsets(driver);
    assert(driver.calibrate(sample(), clock_us));
    driver.disable();
    assert(enable_level == 0 && driver.get_identification().stage == 12);
    assert(driver.calibrate(sample(), clock_us));
    clock_us += 3000;
    assert(driver.update(sample(), clock_us) == ESP_ERR_TIMEOUT);
    assert(driver.get_diagnostic().fault == MotorFault::CONTROL_TIMING);
    assert(driver.get_diagnostic().control_interval_us == 3000);
    assert(enable_level == 0);
    driver.apply_settings(settings);
    offsets(driver);
    const auto before_pause = sample();
    assert(driver.update(before_pause, clock_us) == ESP_OK);
    clock_us += 100000;
    assert(driver.update(before_pause, clock_us) ==
           ESP_OK);  // Ponte parada; amostra antiga ignorada.
    const auto after_pause = sample();
    assert(driver.calibrate(after_pause, clock_us));
    clock_us += 50;
    // Um ensaio novo começa pela amostra atual, sem derivar o histórico anterior à pausa.
    assert(driver.update(after_pause, clock_us) == ESP_OK);
    driver.disable();
    driver.apply_settings(settings);
    offsets(driver);
    tracking = true;
    auto published = sample();
    published.time_us -= 7714;  // Idade registrada na bancada, abaixo dos 30 ms configurados.
    assert(driver.calibrate(published, clock_us));
    int64_t next_sample_us = published.time_us + 10000;
    AngleSample pending;
    for (int index = 0; index < 10001 && driver.is_calibrating(); ++index)
    {
        clock_us += 500;
        const auto actual = sample();
        if (clock_us >= next_sample_us)
        {
            pending = actual;
            next_sample_us += 10000;  // Um período nominal perdido entre leituras novas.
        }
        if (pending.valid && clock_us - pending.time_us >= 7714)
        {
            published = pending;
            pending.valid = false;
        }
        assert(driver.update(published, clock_us) == ESP_OK);
        assert(driver.get_diagnostic().sample_limit_us == settings.sample_timeout_us);
    }
    assert(driver.is_calibrated() && !driver.is_calibrating() && enable_level == 0);
    assert(driver.get_identification().pole_pairs == 7);
    tracking = false;
    driver.apply_settings(settings);
    offsets(driver);
    const auto old_sample = sample();
    clock_us += settings.sample_timeout_us + 1;
    // Início e execução usam a mesma regra de idade; rejeitar antes de habilitar a ponte.
    assert(!driver.calibrate(old_sample, clock_us));
    assert(enable_level == 0);
    assert(driver.get_diagnostic().fault == MotorFault::STALE_SAMPLE);
    assert(driver.get_diagnostic().sample_age_us == settings.sample_timeout_us + 1);
    assert(driver.get_diagnostic().sample_limit_us == settings.sample_timeout_us);
    assert(!driver.get_diagnostic().currents_valid);
    driver.apply_settings(settings);
    offsets(driver);
    const auto stalled = sample();
    assert(driver.calibrate(stalled, clock_us));
    while (clock_us + 500 - stalled.time_us <= settings.sample_timeout_us)
    {
        clock_us += 500;
        assert(driver.update(stalled, clock_us) == ESP_OK);
    }
    clock_us += 500;
    assert(driver.update(stalled, clock_us) == ESP_ERR_INVALID_STATE);
    assert(driver.get_diagnostic().fault == MotorFault::STALE_SAMPLE && enable_level == 0);
    driver.apply_settings(settings);
    offsets(driver);
    const auto before_gap = sample();
    assert(driver.calibrate(before_gap, clock_us));
    for (int index = 0; index < 39; ++index)
    {
        clock_us += 500;
        assert(driver.update(before_gap, clock_us) == ESP_OK);
    }
    clock_us += 500;
    // A leitura chegou 20 ms depois. Com o rotor devagar o desenrolar é unívoco,
    // então o ensaio segue em vez de acusar intervalo inválido.
    assert(driver.update(sample(), clock_us) == ESP_OK);
    assert(driver.get_diagnostic().fault == MotorFault::NONE && enable_level == 1);
    assert(driver.get_diagnostic().sample_interval_us == clock_us - before_gap.time_us);
    for (const int phase_a_mv : {1650, 1600, 1700})
    {
        driver.apply_settings(settings);
        offsets(driver);
        voltages_mv[0] = phase_a_mv;
        voltages_mv[1] = phase_a_mv == 1650 ? 1650 : 1675;
        assert(driver.calibrate(sample(), clock_us));
        for (int index = 0; index < 999; ++index)
        {
            clock_us += 500;
            assert(driver.update(sample(), clock_us) == ESP_OK);
        }
        clock_us += 500;
        // Ausência de corrente, A invertido ou B invertido impedem a varredura.
        // Uma última leitura correta não muda a média que causou a rejeição.
        voltages_mv[0] = 1700;
        voltages_mv[1] = 1625;
        assert(driver.update(sample(), clock_us) == ESP_ERR_INVALID_RESPONSE);
        assert(driver.get_diagnostic().fault == MotorFault::CURRENT_ALIGNMENT);
        assert(driver.get_diagnostic().currents_valid && enable_level == 0);
        assert(std::abs(driver.get_diagnostic().phase_a_a -
                        (phase_a_mv - 1650) / 500.0F) < 1e-5);
        assert(std::abs(driver.get_diagnostic().phase_b_a -
                        (phase_a_mv == 1650 ? 0.0F : 0.05F)) < 1e-5);
        voltages_mv[0] = voltages_mv[1] = 1650;
    }
    driver.apply_settings(settings);
    offsets(driver);
    const auto before_regression = sample();
    assert(driver.calibrate(before_regression, clock_us));
    clock_us += 500;
    auto regressed = sample();
    regressed.time_us -= 1000;
    assert(driver.update(regressed, clock_us) == ESP_ERR_INVALID_STATE);
    assert(driver.get_diagnostic().fault == MotorFault::SAMPLE_TIMING);
    assert(driver.get_diagnostic().sample_interval_us ==
           regressed.time_us - before_regression.time_us);
    assert(enable_level == 0);
    driver.apply_settings(settings);
    offsets(driver);
    assert(driver.calibrate(sample(), clock_us));
    // Um salto isolado é descartado sem integrar; três seguidos param o ensaio.
    AngleSample fast_sample;
    for (unsigned jump = 1; jump <= 3; ++jump)
    {
        clock_us += 500;
        fast_sample = sample();
        fast_sample.raw_angle_rad = wrap_angle(fast_sample.raw_angle_rad + 0.4F);
        const esp_err_t result = driver.update(fast_sample, clock_us);
        assert(jump < 3 ? result == ESP_OK : result == ESP_ERR_TIMEOUT);
        assert(driver.get_diagnostic().fault ==
               (jump < 3 ? MotorFault::NONE : MotorFault::WHEEL_LIMIT));
    }
    const auto speed_fault = driver.get_drive_diagnostic();
    assert(speed_fault.enable_requested && speed_fault.enable_level);
    assert(std::abs(speed_fault.sample_angle_rad - fast_sample.raw_angle_rad) < 1e-6);
    const double expected_speed = angle_difference(speed_fault.sample_angle_rad, speed_fault.previous_angle_rad) *
                                  1e6 / (fast_sample.time_us - speed_fault.previous_sample_time_us);
    assert(std::abs(speed_fault.speed_rad_s - expected_speed) < 0.01);
    clock_us += 500;
    assert(driver.update(sample(), clock_us) == ESP_ERR_TIMEOUT);
    assert(driver.get_drive_diagnostic().time_us == speed_fault.time_us);
    assert(enable_level == 0);
    driver.apply_settings(settings);
    offsets(driver);
    assert(driver.update(sample(), clock_us) == ESP_OK);
    clock_us += 500;
    auto spinning = sample();
    spinning.raw_angle_rad = wrap_angle(spinning.raw_angle_rad + 0.1);
    assert(driver.update(spinning, clock_us) == ESP_OK);  // Ponte desabilitada, roda ainda girando.
    assert(!driver.calibrate(spinning, clock_us));
    assert(driver.get_diagnostic().fault == MotorFault::WHEEL_LIMIT && enable_level == 0);
    driver.apply_settings(settings);
    offsets(driver);
    pwm_stuck = true;
    assert(!driver.calibrate(sample(), clock_us));
    assert(driver.get_diagnostic().fault == MotorFault::PWM && enable_level == 0);
    pwm_stuck = false;
    driver.apply_settings(settings);
    offsets(driver);
    pwm_error = ESP_FAIL;
    assert(!driver.calibrate(sample(), clock_us));
    assert(driver.get_diagnostic().fault == MotorFault::PWM && enable_level == 0);
    pwm_error = ESP_OK;
    driver.apply_settings(settings);
    offsets(driver);
    assert(driver.calibrate(sample(), clock_us));
    voltages_mv[0] = 1785;  // 0,270 A na fase A, acima do limite de 0,250 A.
    voltages_mv[1] = 1570;
    clock_us += 500;
    assert(driver.update(sample(), clock_us) == ESP_ERR_INVALID_STATE);
    const auto overcurrent = driver.get_diagnostic();
    assert(overcurrent.fault == MotorFault::CURRENT_LIMIT && overcurrent.currents_valid);
    assert(std::abs(overcurrent.phase_a_a - 0.27F) < 1e-5);
    assert(std::abs(overcurrent.phase_b_a + 0.16F) < 1e-5);
    assert(std::abs(overcurrent.phase_c_a + 0.11F) < 1e-5);
    assert(overcurrent.current_limit_a == 0.25F && overcurrent.stage == 2);
    assert(enable_level == 0);
    clock_us += 500;
    assert(driver.update(sample(), clock_us) == ESP_ERR_INVALID_STATE);
    assert(driver.get_diagnostic().time_us == overcurrent.time_us);
    assert(driver.get_diagnostic().sample_age_us == overcurrent.sample_age_us);
    voltages_mv[0] = voltages_mv[1] = 1650;
    driver.apply_settings(settings);
    offsets(driver);
    enable_stuck_low = true;
    assert(!driver.calibrate(sample(), clock_us));
    assert(driver.get_diagnostic().fault == MotorFault::BRIDGE_ENABLE);
    assert(driver.get_drive_diagnostic().enable_requested && !driver.get_drive_diagnostic().enable_level);
    assert(enable_level == 0);
    enable_stuck_low = false;
    driver.apply_settings(settings);
    offsets(driver);
    auto missing_encoder = sample();
    missing_encoder.valid = false;
    missing_encoder.error = ESP_ERR_INVALID_STATE;
    missing_encoder.stage = "STATUS_READ";
    assert(!driver.calibrate(missing_encoder, clock_us));
    driver.apply_settings(settings);
    offsets(driver);
    assert(driver.test_drive(missing_encoder, clock_us));
    bool nonzero_voltage = false;
    for (unsigned index = 0; index < 6000; ++index)
    {
        clock_us += 500;
        assert(driver.update(missing_encoder, clock_us) == ESP_OK);
        nonzero_voltage |= driver.get_drive_diagnostic().voltage_d_v > 0.1F;
    }
    assert(nonzero_voltage && !driver.is_calibrating() && !driver.is_calibrated() && enable_level == 0);
    assert(driver.get_identification().stage == 14 && driver.get_identification().progress == 100);
    assert(!driver.enable());
    assert(driver.test_drive(missing_encoder, clock_us));
    voltages_mv[0] = 1785;
    clock_us += 500;
    assert(driver.update(missing_encoder, clock_us) == ESP_ERR_INVALID_STATE);
    assert(driver.get_diagnostic().fault == MotorFault::CURRENT_LIMIT && enable_level == 0);
    voltages_mv[0] = 1650;
    driver.apply_settings(settings);
    offsets(driver);
    assert(driver.test_drive(missing_encoder, clock_us));
    clock_us += 2500;
    assert(driver.update(missing_encoder, clock_us) == ESP_ERR_TIMEOUT);
    assert(driver.get_diagnostic().fault == MotorFault::CONTROL_TIMING && enable_level == 0);
    driver.apply_settings(settings);
    offsets(driver);
    assert(driver.test_drive(missing_encoder, clock_us));
    driver.disable();
    assert(!driver.is_calibrating() && enable_level == 0);
    driver.apply_settings(settings);
    voltages_mv[0] = 4090;
    clock_us += 500;
    assert(driver.update(sample(), clock_us) != ESP_OK && enable_level == 0);

    // Armar não exige Kt: a ponte liga com alvo zero e o LQR é recusado.
    BenchSettings arm_settings;
    assert(arm_settings.torque_constant_unm_a == 0);
    voltages_mv[0] = voltages_mv[1] = 1650;
    driver.apply_settings(arm_settings);
    offsets(driver);
    tracking = true;
    assert(driver.calibrate(sample(), clock_us));
    for (int index = 0; index < 10001 && driver.is_calibrating(); ++index)
    {
        clock_us += 500;
        assert(driver.update(sample(), clock_us) == ESP_OK);
    }
    assert(driver.is_calibrated() && enable_level == 0 && !driver.enable());
    assert(driver.arm() && enable_level == 1 && driver.get_target_current_a() == 0);
    driver.set_torque(0.5F);  // Sem Kt, um torque não vira corrente.
    assert(driver.get_target_current_a() == 0);
    clock_us += 500;
    assert(driver.update(sample(), clock_us) == ESP_OK);
    driver.disable();
    assert(!driver.is_enabled() && enable_level == 0);

    // Giro de calibração do encoder: o rotor segue o campo e a ponte desliga ao fim.
    BenchSettings spin_settings;
    voltages_mv[0] = voltages_mv[1] = 1650;
    driver.apply_settings(spin_settings);
    offsets(driver);
    tracking = true;
    assert(driver.spin(sample(), clock_us));
    double spun_rad = 0;
    double spin_previous_angle = rotor_angle;
    unsigned spin_ticks = 0;
    AngleSample spin_sample = sample();
    for (; spin_ticks < 60000 && driver.is_calibrating(); ++spin_ticks)
    {
        clock_us += 500;
        auto acquired = sample();
        // ADC a 200 Hz com ruído de 4 mrad. O módulo da derivada instantânea
        // supera a velocidade real e não pode regular o giro de calibração.
        if (spin_ticks % 10 == 0)
        {
            acquired.raw_angle_rad = wrap_angle(acquired.raw_angle_rad +
                                                (spin_ticks % 20 == 0 ? 0.004 : -0.004));
            spin_sample = acquired;
        }
        assert(driver.update(spin_sample, clock_us) == ESP_OK);
        spun_rad += angle_difference(rotor_angle, spin_previous_angle);
        spin_previous_angle = rotor_angle;
    }
    assert(!driver.is_calibrating() && enable_level == 0);
    assert(driver.get_identification().stage == 16 && driver.get_identification().progress == 100);
    assert(std::abs(spun_rad) > 0.9 * full_turn_rad);
    assert(spin_ticks > 1000);

    // Rotor travado: o giro não completa, a ponte desliga e o ensaio falha.
    tracking = false;
    driver.apply_settings(spin_settings);
    offsets(driver);
    assert(driver.spin(sample(), clock_us));
    for (unsigned index = 0; index < 80000 && driver.is_calibrating(); ++index)
    {
        clock_us += 500;
        driver.update(sample(), clock_us);
    }
    assert(!driver.is_calibrating() && enable_level == 0);
    assert(driver.get_diagnostic().fault == MotorFault::SPIN_STALL);
    assert(driver.get_identification().stage == 11);
    tracking = false;

    // ADC contínuo: falha do driver/DMA vira MotorFault::ADC, como no oneshot.
    driver.apply_settings(settings);
    offsets(driver);
    adc_continuous_error = ESP_ERR_INVALID_STATE;
    clock_us += 500;
    assert(driver.update(sample(), clock_us) == ESP_ERR_INVALID_STATE);
    assert(driver.get_diagnostic().fault == MotorFault::ADC && enable_level == 0);
    adc_continuous_error = ESP_OK;

    // Overrun/pool vazio não pode travar o tick: a drenagem usa timeout zero.
    driver.apply_settings(settings);
    offsets(driver);
    adc_continuous_stalled = true;
    clock_us += 500;
    const int64_t stall_started_us = clock_us;
    assert(driver.update(sample(), clock_us) == ESP_ERR_TIMEOUT);
    assert(driver.get_diagnostic().fault == MotorFault::ADC);
    assert(clock_us - stall_started_us < 50000);
    adc_continuous_stalled = false;
    driver.apply_settings(settings);
    offsets(driver);
    test_motion_with_current_loop();
}
