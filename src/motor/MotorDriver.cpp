#include "MotorDriver.h"

#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_adc/adc_cali_scheme.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

#include "encoders/angle_math.h"
#include "motor/fast_sincos.h"
#include "sdkconfig.h"

static constexpr int phase_pins[] = {CONFIG_M0_IN1_GPIO, CONFIG_M0_IN2_GPIO, CONFIG_M0_IN3_GPIO};
static constexpr int current_pins[] = {CONFIG_M0_OUT1_CS_GPIO, CONFIG_M0_OUT2_CS_GPIO};
static constexpr auto enable_pin = static_cast<gpio_num_t>(CONFIG_M0_EN_GPIO);
static constexpr float sqrt_three = 1.732050808F;
static constexpr unsigned pwm_frequency_hz = 25000;
static constexpr unsigned pwm_period_us = 1000000 / pwm_frequency_hz;
// Correntes no ADC1 em modo contínuo (DMA). Cada conversão oneshot pelo
// controlador RTC bloqueava ~150 us dentro do tick do FOC; no modo contínuo o
// controlador digital converte em segundo plano e o tick só lê a última
// amostra pronta (~2 us). 20 kHz no total do pattern = 10 kHz por canal.
// A amostragem é assíncrona à PWM por enquanto; disparar no centro da PWM
// (etapa futura) reduziria o ripple de corrente medido.
static constexpr uint32_t current_sample_frequency_hz = 20000;
// Resultado de cada conversão no DMA: 12 bits de dado + 4 bits de canal
// (SOC_ADC_DIGI_RESULT_BYTES = 2 no ESP32). Dois canais fecham um frame de 4 B.
static constexpr uint32_t adc_result_bytes = 2;
static constexpr uint32_t adc_frame_bytes = 2 * adc_result_bytes;
// O pattern do ADC contínuo alterna canal A e canal B; cada conversão ocupa
// 1/sample_freq (50 us) e o frame de 4 B fecha na conversão do canal B. Para o
// carimbo do pulso da identificação, o canal B é o instante da leitura e o
// canal A fica uma conversão (50 us) antes — não o frame inteiro (100 us).
static constexpr int64_t adc_conversion_period_us = 1000000 / current_sample_frequency_hz;
// ~10 ms de amostras (20 kHz x 2 B/s) com margem: o tick drena a cada 500 us.
static constexpr uint32_t adc_store_bytes = 512;
// O adc_continuous_read do IDF converte timeout_ms em ticks com divisão inteira
// (CONFIG_FREERTOS_HZ=100 -> portTICK_PERIOD_MS=10), então timeouts de 1..9 ms
// viram 0 ticks e NÃO bloqueiam. Quem precisa esperar um frame novo espera em
// microssegundos com read sem timeout + esp_rom_delay_us.
static constexpr uint32_t adc_wait_step_us = 20;
static constexpr int64_t first_sample_timeout_us = 2000;
static constexpr int64_t pulse_sample_timeout_us = 150;

namespace
{
void signature_value(uint32_t & signature, uint32_t value)
{
    // FNV-1a por valor, sem incluir padding ou depender da representação do blob.
    for (unsigned index = 0; index < 4; ++index)
    {
        signature = (signature ^ (value & 0xffU)) * 16777619U;
        value >>= 8;
    }
}

uint32_t hardware_signature()
{
    uint32_t result = 2166136261U;
    for (const int pin : phase_pins)
        signature_value(result, static_cast<uint32_t>(pin));
    signature_value(result, static_cast<uint32_t>(enable_pin));
    for (const int pin : current_pins)
        signature_value(result, static_cast<uint32_t>(pin));
    return result;
}

uint32_t encoder_signature(const BenchSettings & settings)
{
    uint32_t result = 2166136261U;
    signature_value(result, static_cast<uint32_t>(settings.read_mode));
    signature_value(result, settings.motor_zero_mdeg);
    signature_value(result, settings.motor_reverse);
    if (settings.read_mode == ReadMode::ANALOG)
    {
        signature_value(result, settings.adc_vref_mv);
        signature_value(result, static_cast<uint32_t>(settings.motor_min_mv));
        signature_value(result, static_cast<uint32_t>(settings.motor_max_mv));
        for (const auto correction : settings.motor_adc_correction_mv)
            signature_value(result, static_cast<uint32_t>(correction));
    }
    return result;
}
}  // namespace

bool MotorDriver::restore_alignment(const MotorAlignment & stored)
{
    if (!initialized || enabled || is_calibrating() || stored.version != 1 ||
        stored.hardware_signature != hardware_signature() ||
        stored.encoder_signature != encoder_signature(settings) ||
        stored.pole_pairs < 1 || stored.pole_pairs > 64 ||
        (settings.motor_pole_pairs != 0 && stored.pole_pairs != settings.motor_pole_pairs) ||
        !std::isfinite(stored.electrical_zero_rad) || stored.electrical_zero_rad < 0 ||
        stored.electrical_zero_rad >= full_turn_rad ||
        (stored.sensor_direction != 1 && stored.sensor_direction != -1))
        return false;
    alignment = stored;
    electrical_zero_rad = stored.electrical_zero_rad;
    sensor_direction = stored.sensor_direction;
    identification.pole_pairs = stored.pole_pairs;
    calibrated = true;
    return true;
}

esp_err_t MotorDriver::init(const BenchSettings & initial_settings)
{
    if (initialized || !valid_settings(initial_settings) || enable_pin == GPIO_NUM_0)
        return ESP_ERR_INVALID_ARG;
    for (const int pin : phase_pins)
        if (pin == 0 || !GPIO_IS_VALID_OUTPUT_GPIO(pin))
            return ESP_ERR_INVALID_ARG;
    for (const int pin : current_pins)
        if (pin == 0)
            return ESP_ERR_INVALID_ARG;

    gpio_set_level(enable_pin, 0);
    // A entrada do mesmo pad permite conferir EN; só saída faz get_level() ler zero.
    esp_err_t error = gpio_set_direction(enable_pin, GPIO_MODE_INPUT_OUTPUT);
    if (error != ESP_OK)
        return error;
    ledc_timer_config_t timer{};
    timer.speed_mode = LEDC_HIGH_SPEED_MODE;
    timer.duty_resolution = LEDC_TIMER_11_BIT;
    timer.timer_num = LEDC_TIMER_0;
    timer.freq_hz = pwm_frequency_hz;
    timer.clk_cfg = LEDC_USE_APB_CLK;
    error = ledc_timer_config(&timer);
    for (unsigned index = 0; error == ESP_OK && index < 3; ++index)
    {
        ledc_channel_config_t channel{};
        channel.gpio_num = phase_pins[index];
        channel.speed_mode = LEDC_HIGH_SPEED_MODE;
        channel.channel = static_cast<ledc_channel_t>(index);
        channel.timer_sel = LEDC_TIMER_0;
        channel.duty = 0;
        error = ledc_channel_config(&channel);
    }
    if (error != ESP_OK)
        return error;
    adc_continuous_handle_cfg_t adc_config{};
    adc_config.max_store_buf_size = adc_store_bytes;
    adc_config.conv_frame_size = adc_frame_bytes;
    // Overrun do pool descarta a amostra mais antiga em vez de travar o driver.
    adc_config.flags.flush_pool = 1;
    error = adc_continuous_new_handle(&adc_config, &adc_handle);
    if (error != ESP_OK)
        return error;
    adc_digi_pattern_config_t pattern[2]{};
    for (unsigned index = 0; index < 2; ++index)
    {
        adc_unit_t unit = ADC_UNIT_1;
        error = adc_continuous_io_to_channel(current_pins[index], &unit, &current_channels[index]);
        if (error != ESP_OK || unit != ADC_UNIT_1)
            return error != ESP_OK ? error : ESP_ERR_INVALID_ARG;
        // Canal 0 = GPIO39 (OUT1_CS) e canal 1 = GPIO36 (OUT2_CS), mesma
        // ordem usada por read_currents ao montar fase A e fase B.
        pattern[index].atten = ADC_ATTEN_DB_12;
        pattern[index].channel = static_cast<uint8_t>(current_channels[index]);
        pattern[index].unit = ADC_UNIT_1;
        pattern[index].bit_width = ADC_BITWIDTH_12;
    }
    adc_continuous_config_t continuous_config{};
    continuous_config.pattern_num = 2;
    continuous_config.adc_pattern = pattern;
    continuous_config.sample_freq_hz = current_sample_frequency_hz;
    continuous_config.conv_mode = ADC_CONV_SINGLE_UNIT_1;
    continuous_config.format = ADC_DIGI_OUTPUT_FORMAT_TYPE1;
    error = adc_continuous_config(adc_handle, &continuous_config);
    if (error != ESP_OK)
        return error;
    error = adc_continuous_start(adc_handle);
    if (error != ESP_OK)
        return error;
    // Marca que ainda não houve drenagem; a primeira leitura pode esperar a
    // primeira conversão (alguns períodos de amostragem).
    adc_last_read_us = 0;
    adc_cali_line_fitting_config_t calibration{};
    calibration.unit_id = ADC_UNIT_1;
    calibration.atten = ADC_ATTEN_DB_12;
    calibration.bitwidth = ADC_BITWIDTH_12;
    calibration.default_vref = initial_settings.adc_vref_mv;
    error = adc_cali_create_scheme_line_fitting(&calibration, &adc_calibration);
    if (error != ESP_OK)
        return error;
    initialized = true;
    apply_settings(initial_settings);
    return ESP_OK;
}

esp_err_t MotorDriver::prepare_settings(const BenchSettings & requested)
{
    cancel_settings();
    if (!initialized || !valid_settings(requested))
        return ESP_ERR_INVALID_STATE;
    if (settings.adc_vref_mv == requested.adc_vref_mv)
        return ESP_OK;
    adc_cali_line_fitting_config_t calibration{};
    calibration.unit_id = ADC_UNIT_1;
    calibration.atten = ADC_ATTEN_DB_12;
    calibration.bitwidth = ADC_BITWIDTH_12;
    calibration.default_vref = requested.adc_vref_mv;
    return adc_cali_create_scheme_line_fitting(&calibration, &pending_adc_calibration);
}

void MotorDriver::cancel_settings()
{
    if (pending_adc_calibration != nullptr)
        adc_cali_delete_scheme_line_fitting(pending_adc_calibration);
    pending_adc_calibration = nullptr;
}

void MotorDriver::apply_settings(const BenchSettings & requested)
{
    disable();
    if (pending_adc_calibration != nullptr)
    {
        adc_cali_delete_scheme_line_fitting(adc_calibration);
        adc_calibration = pending_adc_calibration;
        pending_adc_calibration = nullptr;
    }
    settings = requested;
    // A rampa suaviza o degrau de alvo. O alvo só muda quando o LQR roda e o
    // estado muda; com o LQR mais rápido que a aquisição, usar só o período do
    // LQR encurtaria a rampa e devolveria o degrau. Vale o maior dos dois.
    const int32_t ramp_period_us = std::max<int32_t>(settings.control_period_us,
                                                     static_cast<int32_t>(settings.motor_period_us));
    control_period_inverse_us = 1.0F / static_cast<float>(ramp_period_us);
    voltage_limit_v = static_cast<float>(settings.motor_voltage_limit_mv) / 1000.0F;
    offset_a_mv = offset_b_mv = -1;
    calibrated = false;
    previous_sample = {};
    raw_speed_rad_s = 0;
    identification = {};
    diagnostic = {};
    drive_diagnostic = {};
    identification.resistance_mohm = settings.motor_resistance_mohm;
    identification.inductance_d_uh = settings.motor_inductance_d_uh;
    identification.inductance_q_uh = settings.motor_inductance_q_uh;
    identification.kv_milli = settings.motor_kv_milli;
    identification.torque_constant_unm_a = settings.torque_constant_unm_a;
    offset_count = 0;
    offset_sums_mv[0] = offset_sums_mv[1] = 0;
    // ADC contínuo: invalida a amostra retida; a próxima leitura espera um frame
    // novo (a referência de calibração pode ter mudado com adc_vref_mv).
    adc_last_read_us = 0;
    adc_last_sample_us = 0;
    current_sample_valid = false;
    current_raw[0] = current_raw[1] = -1;
    current_time_us[0] = current_time_us[1] = 0;
    const MotorAlignment previous_alignment = alignment;
    alignment = {};
    restore_alignment(previous_alignment);
}

esp_err_t MotorDriver::read_currents(float & phase_a, float & phase_b, bool offsets_only,
                                     int64_t * sample_times_us)
{
    diagnostic.currents_valid = false;
    diagnostic.adc_voltage_a_mv = diagnostic.adc_voltage_b_mv = -1;
    diagnostic.offset_a_mv = offset_count >= 128 ? offset_a_mv : -1;
    diagnostic.offset_b_mv = offset_count >= 128 ? offset_b_mv : -1;

    // Drena tudo o que o DMA já converteu, sem bloquear o tick. Fica a última
    // amostra de cada canal; termina quando o pool não tem mais frames.
    int raw[2] = {-1, -1};
    uint32_t total_results = 0;
    // Posição de cada canal no stream drenado. O ADC alterna A, B, A, B..., então
    // a diferença de posições entre o último resultado e o último de cada canal
    // dá a idade relativa (normalmente uma conversão). O IDF entrega frames de
    // 4 B (2 resultados; assert size % 4 == 0 no adc_continuous_read), então o
    // dreno sempre termina em frame completo; a fórmula abaixo também fica
    // correta se algum dia chegar uma contagem ímpar.
    uint32_t last_result_index[2] = {0, 0};
    uint32_t newest_index = 0;
    const auto drain_frames = [&]() {
        for (;;)
        {
            uint32_t length = 0;
            // Timeout 0: o driver nunca bloqueia aqui; quem espera é wait_frames.
            const esp_err_t error = adc_continuous_read(
              adc_handle, adc_drain_buffer, sizeof(adc_drain_buffer), &length, 0);
            if (error != ESP_OK)
                return error;
            const uint32_t results = length / adc_result_bytes;
            for (uint32_t offset = 0; offset < results; ++offset)
            {
                uint16_t value = 0;
                std::memcpy(&value, adc_drain_buffer + offset * adc_result_bytes, sizeof(value));
                // Formato TYPE1 (o único do ESP32 no DMA): 12 bits de dado e 4 de canal.
                const unsigned channel = value >> 12;
                const int sample_raw = static_cast<int>(value & 0x0FFF);
                const unsigned slot = channel == static_cast<unsigned>(current_channels[0]) ? 0U :
                                      channel == static_cast<unsigned>(current_channels[1]) ? 1U : 2U;
                if (slot > 1)
                    continue;  // canal inesperado no pattern: descarta
                raw[slot] = sample_raw;
                last_result_index[slot] = total_results + offset;
                newest_index = total_results + offset;
            }
            total_results += results;
            if (length == 0)
                return ESP_ERR_TIMEOUT;
        }
    };

    // Tick normal: drena só o que o DMA já converteu, sem esperar.
    esp_err_t drain_error = drain_frames();
    bool fresh_sample = total_results > 0 && raw[0] >= 0 && raw[1] >= 0;
    // Espera em microssegundos por um frame novo (o timeout do driver é em
    // ticks de 10 ms e não bloquearia nos valores curtos usados aqui).
    const auto wait_frames = [&](int64_t deadline_us) -> esp_err_t {
        while (!fresh_sample && esp_timer_get_time() < deadline_us)
        {
            esp_rom_delay_us(adc_wait_step_us);
            drain_error = drain_frames();
            if (drain_error != ESP_OK && drain_error != ESP_ERR_TIMEOUT)
                return drain_error;
            fresh_sample = total_results > 0 && raw[0] >= 0 && raw[1] >= 0;
        }
        return ESP_OK;
    };
    if (!fresh_sample && adc_last_read_us == 0)
    {
        // Primeira leitura após o start (boot/apply_settings): aguardar até 2 ms
        // pelo primeiro frame, senão uma amostra legítima do boot viraria falha
        // de ADC (ESP_ERR_TIMEOUT em MotorFault::ADC).
        drain_error = wait_frames(esp_timer_get_time() + first_sample_timeout_us);
    }
    else if (sample_times_us != nullptr && adc_last_read_us != 0)
    {
        // Identificação: descarta os frames anteriores ao degrau de tensão e
        // espera até 150 us por uma conversão nova. Sem isso o pulso reutiliza a
        // amostra antiga (timeout do driver não bloqueia) e pulse_us/L ficam com
        // viés. O bloqueio fica restrito a este caminho, nunca ao tick do FOC.
        (void)drain_frames();
        raw[0] = raw[1] = -1;
        total_results = 0;
        fresh_sample = false;
        drain_error = wait_frames(esp_timer_get_time() + pulse_sample_timeout_us);
        fresh_sample = total_results > 0 && raw[0] >= 0 && raw[1] >= 0;
    }
    if (drain_error != ESP_OK && drain_error != ESP_ERR_TIMEOUT)
        return drain_error;  // driver parado/sem memória: falha de ADC no chamador

    // Carimbo estimado de cada conversão. O frame mais novo terminou agora (a
    // leitura bloqueante retorna na conclusão do frame); dentro do frame o
    // pattern alterna A e B com uma conversão de defasagem. Premissa: a ordem
    // do pattern (canal 0 do pattern = fase A, canal 1 = fase B) é a mesma de
    // current_channels e o dreno mantém a ordem do DMA. Incerteza residual:
    // até adc_wait_step_us (20 us) da espera em microssegundos + jitter do DMA.
    const int64_t now_us = esp_timer_get_time();
    const int64_t sample_period_us = 1000000 / static_cast<int64_t>(current_sample_frequency_hz);
    int64_t conversion_us[2] = {current_time_us[0], current_time_us[1]};
    if (fresh_sample)
    {
        for (unsigned index = 0; index < 2; ++index)
        {
            // O último resultado drenado é o mais novo (now_us); o outro canal
            // fica a diferença de posições vezes o período de uma conversão
            // (normalmente 50 us). Antes os dois recebiam now_us e o canal A
            // ficava com viés de +50 us (frame inteiro).
            const uint32_t age_conversions = newest_index - last_result_index[index];
            conversion_us[index] =
              now_us - static_cast<int64_t>(age_conversions) * adc_conversion_period_us;
            current_raw[index] = raw[index];
            current_time_us[index] = conversion_us[index];
        }
        adc_last_read_us = now_us;
        adc_last_sample_us = now_us;
        current_sample_valid = true;
    }
    else
    {
        // Sem frame novo: o DMA pode estar parado (falha) ou a leitura apenas
        // repetir a amostra do mesmo tick. Repetir por muito tempo mascararia
        // uma falha de aquisição, então a amostra retida só vale 3 períodos.
        if (!current_sample_valid || now_us - adc_last_sample_us > 3 * sample_period_us)
            return ESP_ERR_TIMEOUT;
        for (unsigned index = 0; index < 2; ++index)
            raw[index] = current_raw[index];
    }

    float values[2]{};
    for (unsigned index = 0; index < 2; ++index)
    {
        int voltage_mv = 0;
        const esp_err_t error = adc_cali_raw_to_voltage(adc_calibration, raw[index], &voltage_mv);
        if (error != ESP_OK)
            return error;
        if (index == 0)
            diagnostic.adc_voltage_a_mv = static_cast<int16_t>(voltage_mv);
        else
            diagnostic.adc_voltage_b_mv = static_cast<int16_t>(voltage_mv);
        if (raw[index] <= 8 || raw[index] >= 4087 || voltage_mv < 100 || voltage_mv > 3000)
            return ESP_ERR_INVALID_RESPONSE;
        if (offsets_only)
            offset_sums_mv[index] += static_cast<float>(voltage_mv);
        // R010 (10 mOhm) e INA181A2 (ganho 50): 500 mV/A. Os dois canais crescem
        // com a corrente positiva, conforme medido na V3.2 Plus da bancada.
        // * 0.002F equivale a dividir por 500 sem a divisão float (o ESP32 não
        // tem divisão em hardware); diferença só de arredondamento float.
        values[index] = (static_cast<float>(voltage_mv) - offsets_mv[index]) * 0.002F;
        if (sample_times_us)
            sample_times_us[index] = conversion_us[index];
    }
    phase_a = values[0];
    phase_b = values[1];
    return ESP_OK;
}

esp_err_t MotorDriver::set_voltage(float voltage_d, float voltage_q, float electrical_angle_rad)
{
    if (!std::isfinite(electrical_angle_rad))
        return ESP_ERR_INVALID_ARG;
    return set_voltage_rotation(voltage_d, voltage_q,
                                std::cos(electrical_angle_rad), std::sin(electrical_angle_rad));
}

esp_err_t MotorDriver::set_voltage_rotation(float voltage_d, float voltage_q,
                                            float cosine, float sine)
{
    if (!std::isfinite(voltage_d) || !std::isfinite(voltage_q) ||
        !std::isfinite(cosine) || !std::isfinite(sine))
        return ESP_ERR_INVALID_ARG;
    const float limit = voltage_limit_v;
    const float magnitude_sq = voltage_d * voltage_d + voltage_q * voltage_q;
    if (magnitude_sq > limit * limit)
    {
        const float scale = limit / std::sqrt(magnitude_sq);
        voltage_d *= scale;
        voltage_q *= scale;
    }
    const float alpha = voltage_d * cosine - voltage_q * sine;
    const float beta = voltage_d * sine + voltage_q * cosine;
    const float phases[] = {
      alpha, -0.5F * alpha + sqrt_three * 0.5F * beta, -0.5F * alpha - sqrt_three * 0.5F * beta};
    const float supply_v = static_cast<float>(settings.motor_supply_mv) / 1000.0F;
    for (unsigned index = 0; index < 3; ++index)
    {
        // Arredondamento em float (o duty é sempre positivo): evita a conversão
        // para double e a chamada de lround a cada canal.
        const auto duty = static_cast<uint32_t>(
          std::clamp(0.5F + phases[index] / supply_v, 0.0F, 1.0F) * 2047.0F + 0.5F);
        esp_err_t error =
          ledc_set_duty(LEDC_HIGH_SPEED_MODE, static_cast<ledc_channel_t>(index), duty);
        if (error == ESP_OK)
            error = ledc_update_duty(LEDC_HIGH_SPEED_MODE, static_cast<ledc_channel_t>(index));
        if (error != ESP_OK)
            return error;
        voltage_duties[index] = duty;
    }
    applied_voltage_d_v = voltage_d;
    applied_voltage_q_v = voltage_q;
    return ESP_OK;
}

esp_err_t MotorDriver::enable_bridge()
{
    esp_err_t error = gpio_set_level(enable_pin, 0);
    if (error == ESP_OK)
        error = set_voltage(0, 0, 0);
    if (error != ESP_OK)
        return error;
    // LEDC só aplica os duties no ciclo seguinte. Manter EN baixo até os três
    // canais terem o mesmo duty evita tensão entre fases durante a habilitação.
    esp_rom_delay_us(2 * pwm_period_us);
    for (unsigned index = 0; index < 3; ++index)
        if (ledc_get_duty(LEDC_HIGH_SPEED_MODE, static_cast<ledc_channel_t>(index)) != 1024)
            return ESP_ERR_INVALID_STATE;
    error = gpio_set_level(enable_pin, 1);
    if (error != ESP_OK)
        return error;
    bridge_enabled = true;
    return gpio_get_level(enable_pin) == 1 ? ESP_OK : ESP_ERR_INVALID_RESPONSE;
}

static int32_t bounded_time_us(int64_t time_us)
{
    return static_cast<int32_t>(std::clamp<int64_t>(
      time_us, std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::max()));
}

void MotorDriver::record_timing(const AngleSample & sample, int64_t now_us)
{
    drive_diagnostic.time_us = now_us;
    drive_diagnostic.previous_sample_time_us = previous_sample.time_us;
    drive_diagnostic.previous_angle_rad = previous_sample.raw_angle_rad;
    drive_diagnostic.sample_angle_rad = sample.raw_angle_rad;
    drive_diagnostic.sample_valid = sample.valid && std::isfinite(sample.raw_angle_rad);
    drive_diagnostic.speed_rad_s = raw_speed_rad_s;
    // A leitura da ponte alimenta o diagnóstico de 20 Hz e a checagem de
    // habilitação do próprio update; com LEDC em IRAM (CONFIG_LEDC_CTRL_FUNC_IN_IRAM)
    // o custo por tick é pequeno e não depende mais do cache de instrução.
    record_bridge();
    diagnostic.time_us = now_us;
    diagnostic.stage = static_cast<uint8_t>(calibration_step);
    diagnostic.sample_age_us = bounded_time_us(now_us - sample.time_us);
    diagnostic.sample_interval_us =
      previous_sample.time_us == 0 ? 0 : bounded_time_us(sample.time_us - previous_sample.time_us);
    diagnostic.control_interval_us =
      previous_update_us == 0 ? 0 : bounded_time_us(now_us - previous_update_us);
    diagnostic.sample_limit_us = settings.sample_timeout_us;
    diagnostic.current_limit_a = static_cast<float>(settings.current_limit_ma) / 1000.0F;
    diagnostic.currents_valid = false;
}

void MotorDriver::record_bridge()
{
    drive_diagnostic.enable_requested = bridge_enabled;
    drive_diagnostic.enable_level = gpio_get_level(enable_pin) != 0;
    drive_diagnostic.duty_a = ledc_get_duty(LEDC_HIGH_SPEED_MODE, static_cast<ledc_channel_t>(0));
    drive_diagnostic.duty_b = ledc_get_duty(LEDC_HIGH_SPEED_MODE, static_cast<ledc_channel_t>(1));
    drive_diagnostic.duty_c = ledc_get_duty(LEDC_HIGH_SPEED_MODE, static_cast<ledc_channel_t>(2));
    drive_diagnostic.voltage_d_v = applied_voltage_d_v;
    drive_diagnostic.voltage_q_v = applied_voltage_q_v;
}

MotorFault MotorDriver::check_sample(const AngleSample & sample, int64_t now_us) const
{
    if (!sample.valid)
    {
        static constexpr struct
        {
            const char * stage;
            MotorFault fault;
        } encoder_faults[] = {{"CONFIG_READ", MotorFault::ENCODER_CONFIG_READ},
                              {"CONFIG_WRITE", MotorFault::ENCODER_CONFIG_WRITE},
                              {"CONFIG_VERIFY", MotorFault::ENCODER_CONFIG_VERIFY},
                              {"SETTLING", MotorFault::ENCODER_SETTLING},
                              {"ADC", MotorFault::ENCODER_ADC},
                              {"ADC_RANGE", MotorFault::ENCODER_ADC_RANGE},
                              {"ADC_SATURATED", MotorFault::ENCODER_ADC_SATURATED},
                              {"STATUS_READ", MotorFault::ENCODER_STATUS},
                              {"MAGNET", MotorFault::ENCODER_MAGNET}};
        for (const auto & entry : encoder_faults)
            if (std::strcmp(sample.stage, entry.stage) == 0)
                return entry.fault;
        return MotorFault::INVALID_SAMPLE;
    }
    if (!std::isfinite(sample.raw_angle_rad))
        return MotorFault::INVALID_SAMPLE;
    if (sample.time_us <= 0 || sample.time_us > now_us ||
        now_us - sample.time_us > settings.sample_timeout_us)
        return MotorFault::STALE_SAMPLE;
    return MotorFault::NONE;
}

bool MotorDriver::valid_sample_interval(int64_t interval_us) const
{
    // A derivada usa o intervalo medido, não os coeficientes do filtro angular.
    // Até meia volta o desenrolar é unívoco mesmo com períodos perdidos; a
    // velocidade resultante continua limitada por wheel_limit_mrad_s.
    return interval_us > 0 && interval_us <= settings.sample_timeout_us &&
           settings.wheel_limit_mrad_s / 1000.0 * static_cast<double>(interval_us) / 1000000.0 <
             M_PI;
}

bool MotorDriver::record_currents(float phase_a, float phase_b)
{
    diagnostic.currents_valid = true;
    diagnostic.phase_a_a = phase_a;
    diagnostic.phase_b_a = phase_b;
    diagnostic.phase_c_a = -phase_a - phase_b;
    return std::max({std::abs(phase_a), std::abs(phase_b), std::abs(diagnostic.phase_c_a)}) <=
           diagnostic.current_limit_a;
}

bool MotorDriver::start_test(const AngleSample & sample, int64_t now_us, unsigned step)
{
    if (!initialized || enabled || is_calibrating() || offset_count < 128)
        return false;
    diagnostic = {};
    record_timing(sample, now_us);
    const MotorFault sample_fault = step == 13 ? MotorFault::NONE : check_sample(sample, now_us);
    if (sample_fault != MotorFault::NONE)
    {
        fail(sample.valid || sample.error == ESP_OK ? ESP_ERR_INVALID_STATE : sample.error,
             sample_fault);
        return false;
    }
    float starting_speed_rad_s = 0;
    const int64_t interval_us = sample.time_us - previous_sample.time_us;
    if (step != 13 && previous_sample.time_us > 0 &&
        (interval_us == 0 || valid_sample_interval(interval_us)))
    {
        starting_speed_rad_s =
          interval_us == 0 ? raw_speed_rad_s
                           : static_cast<float>(angle_difference(sample.raw_angle_rad,
                                                                 previous_sample.raw_angle_rad) *
                                                1000000.0 / static_cast<double>(interval_us));
        if (std::abs(starting_speed_rad_s) >
            static_cast<float>(settings.wheel_limit_mrad_s) / 1000.0F)
        {
            drive_diagnostic.speed_rad_s = starting_speed_rad_s;
            fail(ESP_ERR_TIMEOUT, MotorFault::WHEEL_LIMIT);
            return false;
        }
    }
    diagnostic.inductance = {};
    calibration_step = step;
    diagnostic.stage = static_cast<uint8_t>(step);
    // O ensaio começa nesta amostra. Uma pausa anterior não pertence à sua derivada.
    previous_sample = sample;
    last_sample_us = sample.time_us;
    skipped_samples = 0;
    raw_speed_rad_s = starting_speed_rad_s;
    calibration_voltage_v = 0;
    spin_electrical_rate_rad_s = 1.0F;
    spin_angle_rad = 0.0F;
    spin_speed_rad_s = 0.0F;
    travel_rad = 0;
    test_sum = 0;
    test_phase_b_sum = 0;
    test_count = 0;
    next_test_us = now_us;
    identification.stage = static_cast<uint8_t>(step);
    identification.progress = 0;
    identification.error = ESP_OK;
    const esp_err_t enabled_error = enable_bridge();
    if (enabled_error != ESP_OK)
    {
        fail(enabled_error, bridge_enabled ? MotorFault::BRIDGE_ENABLE : MotorFault::PWM);
        return false;
    }
    calibration_start_us = previous_update_us = esp_timer_get_time();
    return true;
}

bool MotorDriver::calibrate(const AngleSample & sample, int64_t now_us)
{
    if (!start_test(sample, now_us, 2))
        return false;
    calibrated = false;
    alignment = {};
    alignment_start_rad = alignment_sum_rad = 0;
    alignment_count = 0;
    alignment_last_sample_us = 0;
    return true;
}

bool MotorDriver::test_drive(const AngleSample & sample, int64_t now_us)
{
    if (!start_test(sample, now_us, 13))
        return false;
    calibrated = false;
    alignment = {};
    return true;
}

bool MotorDriver::spin(const AngleSample & sample, int64_t now_us)
{
    // O giro de calibração não exige alinhamento: o campo gira em malha aberta e
    // a velocidade é corrigida pela própria leitura do encoder.
    return start_test(sample, now_us, 15);
}

bool MotorDriver::measure_rl(const AngleSample & sample, int64_t now_us)
{
    return calibrated && start_test(sample, now_us, 6);
}

bool MotorDriver::measure_kv(const AngleSample & sample, int64_t now_us)
{
    if (!calibrated || identification.resistance_mohm <= 0 || !start_test(sample, now_us, 9))
        return false;
    window_start_rad = 0;
    previous_window_speed = 0;
    next_test_us = now_us + 2000000;
    return true;
}

bool MotorDriver::start_bridge()
{
    integral_d_v = integral_q_v = target_current_a = 0;
    applied_current_a = ramp_from_current_a = ramp_target_current_a = 0;
    ramp_start_us = 0;
    previous_update_us = 0;
    const esp_err_t error = enable_bridge();
    if (error != ESP_OK)
    {
        fail(error, bridge_enabled ? MotorFault::BRIDGE_ENABLE : MotorFault::PWM);
        return false;
    }
    enabled = true;
    return true;
}

bool MotorDriver::arm()
{
    motion = {};
    // Armar energiza a ponte com alvo zero. Kt e ganhos ficam para o LQR,
    // que continua desligado; sem alinhamento o zero elétrico não existe.
    if (!initialized || !calibrated || offset_count < 128 || is_calibrating() ||
        settings.wheel_limit_mrad_s / 1000.0 * settings.motor_period_us / 1000000.0 >= M_PI / 2)
        return false;
    return start_bridge();
}

bool MotorDriver::enable()
{
    motion = {};
    if (!initialized || !calibrated || offset_count < 128 || is_calibrating() || settings.torque_constant_unm_a <= 0 ||
        settings.wheel_limit_mrad_s / 1000.0 * settings.motor_period_us / 1000000.0 >= M_PI / 2)
        return false;
    return start_bridge();
}

void MotorDriver::disable()
{
    motion = {};
    velocity_integral_nm = 0;
    gpio_set_level(enable_pin, 0);
    bridge_enabled = false;
    enabled = false;
    if (is_calibrating())
        identification.stage = 12;
    calibration_step = 0;
    skipped_samples = 0;
    target_current_a = integral_d_v = integral_q_v = 0;
    // Segurança: desligar zera o valor aplicado imediatamente, sem rampa.
    applied_current_a = ramp_from_current_a = ramp_target_current_a = 0;
    ramp_start_us = 0;
    calibration_voltage_v = 0;
    applied_voltage_d_v = applied_voltage_q_v = 0;
    previous_update_us = 0;
    if (initialized)
        for (unsigned index = 0; index < 3; ++index)
        {
            ledc_set_duty(LEDC_HIGH_SPEED_MODE, static_cast<ledc_channel_t>(index), 0);
            ledc_update_duty(LEDC_HIGH_SPEED_MODE, static_cast<ledc_channel_t>(index));
        }
}

bool MotorDriver::command_motion(const MotorCommand & command, const AngleSample & sample,
                                  int64_t now_us)
{
    if (!valid_motor_command(command, settings) || !calibrated || is_calibrating() ||
        settings.torque_constant_unm_a <= 0 || check_sample(sample, now_us) != MotorFault::NONE)
        return false;
    const bool starting = motion.mode == MotorMode::DISABLED;
    if (starting && !enable())
        return false;
    if (starting)
    {
        motion_position_rad = motion_speed_rad_s = 0;
        motion_previous_sample = sample;
    }
    motion = command;
    velocity_integral_nm = 0;
    // Sentido positivo acompanha a leitura configurada do encoder.
    set_torque(command.mode == MotorMode::TORQUE ? static_cast<float>(command.torque_unm) / 1000000.0F : 0);
    return true;
}

void MotorDriver::update_motion(const AngleSample & sample)
{
    if (motion.mode == MotorMode::DISABLED || sample.time_us <= motion_previous_sample.time_us)
        return;
    // Só integrar leituras aceitas. Repetir a amostra no FOC não avança posição nem PI.
    const int64_t interval_us = sample.time_us - motion_previous_sample.time_us;
    const float dt_s = static_cast<float>(interval_us) / 1000000.0F;
    const float difference = static_cast<float>(angle_difference(sample.raw_angle_rad,
                                        motion_previous_sample.raw_angle_rad));
    motion_previous_sample = sample;
    motion_position_rad += difference;
    // Derivar o ângulo sem filtro amplifica ruído ADC e quantização. Filtrar a
    // velocidade, sem atrasar a posição acumulada nem as proteções de amostra/giro.
    const float time_constant_s = 1.0F / (2.0F * static_cast<float>(M_PI) *
                                        static_cast<float>(settings.motor_rate_cutoff_hz));
    const float weight = dt_s / (time_constant_s + dt_s);
    motion_speed_rad_s += weight * (difference / dt_s - motion_speed_rad_s);
    const float speed_limit = static_cast<float>(motion.speed_limit_mrad_s) / 1000.0F;
    const float torque_limit = std::min(static_cast<float>(motion.torque_limit_unm) / 1000000.0F,
        static_cast<float>(settings.torque_constant_unm_a) / 1000000.0F *
        static_cast<float>(settings.current_limit_ma) / 1000.0F);
    float torque_nm = static_cast<float>(motion.torque_unm) / 1000000.0F;
    if (motion.mode != MotorMode::TORQUE)
    {
        const float requested_speed = motion.mode == MotorMode::POSITION
          ? static_cast<float>(motion.position_kp_milli) / 1000.0F *
            (static_cast<float>(motion.position_mrad) / 1000.0F - motion_position_rad)
          : static_cast<float>(motion.speed_mrad_s) / 1000.0F;
        const float error = std::clamp(requested_speed, -speed_limit, speed_limit) - motion_speed_rad_s;
        const float proportional = static_cast<float>(motion.velocity_kp_micro) / 1000000.0F * error;
        const float integral = std::clamp(velocity_integral_nm +
            static_cast<float>(motion.velocity_ki_micro) / 1000000.0F * error * dt_s,
            -torque_limit, torque_limit);
        const float voltage_limit = static_cast<float>(settings.motor_voltage_limit_mv) / 1000.0F;
        const bool voltage_saturated = applied_voltage_d_v * applied_voltage_d_v +
                                       applied_voltage_q_v * applied_voltage_q_v >=
                                       voltage_limit * voltage_limit * 0.9801F;
        // Congelar na saturação, mas permitir descarregar o integrador.
        if ((!voltage_saturated && std::abs(proportional + integral) <= torque_limit) ||
            error * velocity_integral_nm < 0)
            velocity_integral_nm = integral;
        torque_nm = std::clamp(proportional + velocity_integral_nm, -torque_limit, torque_limit);
    }
    else if (torque_nm * raw_speed_rad_s > 0 && std::abs(raw_speed_rad_s) >= speed_limit)
    {
        torque_nm = 0;  // O teto de velocidade impede continuar acelerando em torque direto.
    }
    set_torque(torque_nm);
}

esp_err_t MotorDriver::fail(esp_err_t error, MotorFault fault)
{
    // Conservar o contexto antes de disable() apagar a etapa e os alvos.
    diagnostic.fault = fault;
    diagnostic.error = error;
    record_bridge();
    disable();
    identification.stage = 11;
    identification.error = error;
    calibrated = false;
    return error;
}

void MotorDriver::set_torque(float torque_nm)
{
    if (!enabled || !std::isfinite(torque_nm) || settings.torque_constant_unm_a <= 0)
    {
        target_current_a = 0;
        // Desligado (ou sem Kt): nada é entregue e a próxima habilitação
        // começa do zero, sem herdar rampa antiga.
        applied_current_a = ramp_from_current_a = ramp_target_current_a = 0;
        ramp_start_us = 0;
        return;
    }
    const float torque_limit = static_cast<float>(settings.torque_limit_unm) / 1000000.0F;
    const float current_limit = static_cast<float>(settings.current_limit_ma) / 1000.0F;
    target_current_a =
      sensor_direction *
      std::clamp(std::clamp(torque_nm, -torque_limit, torque_limit) /
                   (static_cast<float>(settings.torque_constant_unm_a) / 1000000.0F),
                 -current_limit,
                 current_limit);
}

void MotorDriver::reset_inductance_axis()
{
    inductance_delay_us = 100;
    inductance_attempts = inductance_batch_count = inductance_batches = 0;
    inductance_baseline_sum = inductance_response_sum = inductance_time_sum = 0;
    inductance_ratio_square_sum = inductance_square_sum = test_sum = 0;
}

esp_err_t MotorDriver::update_inductance(float voltage, float electrical, int64_t now_us)
{
    const bool q_axis = calibration_step == 8;
    auto & pulse = diagnostic.inductance;
    pulse.axis = q_axis ? 2 : 1;
    pulse.status = InductanceStatus::COLLECTING;
    pulse.attempts = static_cast<uint8_t>(++inductance_attempts);
    pulse.batches = static_cast<uint8_t>(inductance_batches);
    pulse.delay_us = static_cast<uint16_t>(inductance_delay_us);
    // Com apenas um eixo excitado, uma fase basta para observar sua corrente.
    // Usar a fase com maior projeção evita combinar ADCs adquiridos em instantes diferentes.
    const float alpha = q_axis ? -std::sin(electrical) : std::cos(electrical);
    const float beta = q_axis ? std::cos(electrical) : std::sin(electrical);
    const float projections[] = {alpha, -0.5F * alpha + sqrt_three * 0.5F * beta};
    const unsigned channel = std::abs(projections[0]) >= std::abs(projections[1]) ? 0 : 1;
    float phase_a = 0;
    float phase_b = 0;
    esp_err_t error = read_currents(phase_a, phase_b);
    if (error != ESP_OK)
        return fail(error, MotorFault::ADC);
    if (!record_currents(phase_a, phase_b))
        return fail(ESP_ERR_INVALID_STATE, MotorFault::CURRENT_LIMIT);
    pulse.baseline_a = (channel == 0 ? phase_a : phase_b) / projections[channel];
    error = set_voltage(q_axis ? 0 : voltage, q_axis ? voltage : 0, electrical);
    if (error != ESP_OK)
        return fail(error, MotorFault::PWM);
    // DUTY_RD só muda quando o hardware carrega o novo PWM. Cronometrar a
    // partir dessa confirmação, em vez de incluir uma espera desconhecida de até 40 us.
    const int64_t command_us = esp_timer_get_time();
    bool loaded = false;
    do
    {
        loaded = true;
        for (unsigned index = 0; index < 3; ++index)
            loaded &= ledc_get_duty(LEDC_HIGH_SPEED_MODE, static_cast<ledc_channel_t>(index)) ==
                      voltage_duties[index];
        if (!loaded)
            esp_rom_delay_us(1);
    } while (!loaded && esp_timer_get_time() - command_us < 2 * pwm_period_us);
    const int64_t pulse_start_us = esp_timer_get_time();
    int64_t sample_times_us[2]{};
    if (loaded)
    {
        esp_rom_delay_us(inductance_delay_us);
        error = read_currents(phase_a, phase_b, false, sample_times_us);
    }
    const esp_err_t stopped = set_voltage(0, 0, electrical);
    if (!loaded)
    {
        pulse.status = InductanceStatus::PWM;
        return fail(ESP_ERR_INVALID_STATE, MotorFault::PWM);
    }
    if (error != ESP_OK || stopped != ESP_OK)
        return fail(error != ESP_OK ? error : stopped,
                    stopped != ESP_OK ? MotorFault::PWM : MotorFault::ADC);
    if (!record_currents(phase_a, phase_b))
        return fail(ESP_ERR_INVALID_STATE, MotorFault::CURRENT_LIMIT);
    pulse.pulse_us = bounded_time_us(sample_times_us[channel] - pulse_start_us);
    pulse.response_a = (channel == 0 ? phase_a : phase_b) / projections[channel] - pulse.baseline_a;
    const double resistance = identification.resistance_mohm / 1000.0;
    pulse.ratio = static_cast<float>(resistance * pulse.response_a / voltage);
    if (pulse.pulse_us <= 0 || esp_timer_get_time() - command_us > 350)
    {
        pulse.status = InductanceStatus::TIMING;
        return fail(ESP_ERR_INVALID_RESPONSE, MotorFault::INDUCTANCE);
    }
    inductance_baseline_sum += pulse.baseline_a;
    inductance_response_sum += pulse.response_a;
    inductance_time_sum += pulse.pulse_us;
    inductance_ratio_square_sum += pulse.ratio * pulse.ratio;
    ++inductance_batch_count;
    next_test_us = now_us + 20000;
    if (inductance_batch_count < 8)
        return ESP_OK;
    // A inversão logarítmica amplifica ruído perto de 0 e 1. Primeiro promediar
    // oito pulsos; adaptar a duração antes de aceitar quatro lotes por eixo.
    pulse.baseline_a = static_cast<float>(inductance_baseline_sum / 8);
    pulse.response_a = static_cast<float>(inductance_response_sum / 8);
    pulse.pulse_us = static_cast<int32_t>(std::lround(inductance_time_sum / 8));
    pulse.ratio = static_cast<float>(resistance * pulse.response_a / voltage);
    const double ratio = pulse.ratio;
    const double standard_error = std::sqrt(std::max(0.0, inductance_ratio_square_sum / 8 - ratio * ratio) / 8);
    inductance_batch_count = 0;
    inductance_baseline_sum = inductance_response_sum = inductance_time_sum = inductance_ratio_square_sum = 0;
    if (ratio < 0.1)
    {
        pulse.status = InductanceStatus::SIGNAL_LOW;
        inductance_delay_us = std::min(200U, std::max(10U, inductance_delay_us * 2));
    }
    else if (ratio > 0.85)
    {
        pulse.status = InductanceStatus::SETTLED;
        inductance_delay_us = inductance_delay_us > 5 ? inductance_delay_us / 2 : 0;
    }
    else if (standard_error > std::max(0.02, 0.25 * ratio))
        pulse.status = InductanceStatus::INCONSISTENT;
    else
    {
        const double inductance = -resistance * pulse.pulse_us / 1e6 / std::log1p(-ratio);
        test_sum += inductance;
        inductance_square_sum += inductance * inductance;
        ++inductance_batches;
        pulse.batches = static_cast<uint8_t>(inductance_batches);
        pulse.status = InductanceStatus::ACCEPTED;
        identification.progress = static_cast<uint8_t>((q_axis ? 65 : 30) + inductance_batches * 35 / 4);
        if (inductance_batches == 4)
        {
            const double mean = test_sum / 4;
            const double deviation = std::sqrt(std::max(0.0, inductance_square_sum / 4 - mean * mean));
            const auto value_uh = static_cast<int32_t>(std::lround(mean * 1e6));
            if (value_uh <= 0 || value_uh > 1000000 || deviation > 0.25 * mean)
            {
                pulse.status = deviation > 0.25 * mean ? InductanceStatus::INCONSISTENT : InductanceStatus::RANGE;
                return fail(ESP_ERR_INVALID_RESPONSE, MotorFault::INDUCTANCE);
            }
            if (q_axis)
            {
                identification.inductance_q_uh = value_uh;
                disable();
                identification.stage = 10;
            }
            else
            {
                identification.inductance_d_uh = value_uh;
                calibration_step = 8;
                reset_inductance_axis();
            }
            return ESP_OK;
        }
    }
    if (inductance_attempts >= 96)
        return fail(ESP_ERR_INVALID_RESPONSE, MotorFault::INDUCTANCE);
    return ESP_OK;
}

esp_err_t MotorDriver::update_identification(const AngleSample & sample, int64_t now_us)
{
    const float voltage = static_cast<float>(settings.alignment_voltage_mv) / 1000.0F;
    const int64_t elapsed_us = now_us - calibration_start_us;
    const float electrical =
      sensor_direction * static_cast<float>(identification.pole_pairs) * sample.raw_angle_rad -
      electrical_zero_rad;
    identification.stage = static_cast<uint8_t>(calibration_step);
    if ((calibration_step >= 2 && calibration_step <= 4) || calibration_step == 13 ||
        calibration_step == 15)
    {
        // O ensaio não conhece R nem o zero elétrico. Regular a amplitude pela
        // maior corrente de fase, com alvo em metade do limite, sem depender de Id/Iq.
        // A proteção instantânea acima do limite continua ativa em update().
        const float peak_a = std::max({std::abs(diagnostic.phase_a_a),
                                       std::abs(diagnostic.phase_b_a),
                                       std::abs(diagnostic.phase_c_a)});
        const float target_a = diagnostic.current_limit_a * 0.5F;
        if (peak_a > target_a)
            calibration_voltage_v *= target_a / peak_a;
        else
            calibration_voltage_v =
              std::min(voltage, calibration_voltage_v +
                                  voltage * diagnostic.control_interval_us / 200000.0F);
        if (calibration_step == 13)
        {
            // Teste manual de três segundos. Não usa encoder nem estima parâmetros.
            identification.progress = static_cast<uint8_t>(std::min<int64_t>(99, elapsed_us / 30000));
            if (elapsed_us >= 3000000)
            {
                disable();
                identification.stage = 14;
                identification.progress = 100;
                return ESP_OK;
            }
            const float angle_rad = static_cast<float>(M_PI * std::max<int64_t>(0, elapsed_us - 500000) / 1000000.0);
            return set_voltage(calibration_voltage_v, 0, angle_rad);
        }
        if (calibration_step == 15)
        {
            // Calibração do encoder do motor pelo próprio giro. O campo fica parado
            // por 300 ms para acomodar o rotor e depois gira em malha aberta; a taxa
            // elétrica é corrigida pela velocidade medida, sem depender do alinhamento.
            static constexpr float target_speed_rad_s = 0.5F;
            static constexpr float spin_turns = 1.25F;
            static constexpr int64_t spin_hold_us = 300000;
            const int64_t expected_us = static_cast<int64_t>(
              spin_turns * full_turn_rad / target_speed_rad_s * 1000000.0F);
            identification.progress = static_cast<uint8_t>(std::min<int64_t>(
              99, std::max<int64_t>(0, elapsed_us - spin_hold_us) * 100 / expected_us));
            if (elapsed_us < spin_hold_us)
                return set_voltage(calibration_voltage_v, 0, 0);
            if (std::abs(travel_rad) >= spin_turns * full_turn_rad)
            {
                disable();
                identification.stage = 16;
                identification.progress = 100;
                return ESP_OK;
            }
            if (elapsed_us > 2 * expected_us)
                return fail(ESP_ERR_TIMEOUT, MotorFault::SPIN_STALL);
            const float step_s = std::clamp(
              static_cast<float>(diagnostic.control_interval_us) / 1000000.0F, 0.0F, 0.01F);
            const float speed_error = target_speed_rad_s - std::abs(spin_speed_rad_s);
            spin_electrical_rate_rad_s = std::clamp(
              spin_electrical_rate_rad_s + 12.0F * speed_error * step_s, 1.0F, 25.0F);
            spin_angle_rad += spin_electrical_rate_rad_s * step_s;
            return set_voltage(calibration_voltage_v, 0, spin_angle_rad);
        }
        // Medir as posições nos patamares, não durante a inversão do rotor.
        // As médias descartam o ruído ADC sem filtrar o ângulo usado pelo FOC.
        const bool position_window = (elapsed_us >= 300000 && elapsed_us < 500000) ||
                                     (elapsed_us >= 2250000 && elapsed_us < 2500000) ||
                                     (elapsed_us >= 4750000 && elapsed_us < 5000000);
        if (position_window && sample.time_us != alignment_last_sample_us)
        {
            alignment_sum_rad += travel_rad;
            ++alignment_count;
            alignment_last_sample_us = sample.time_us;
        }
        identification.progress = static_cast<uint8_t>(std::min<int64_t>(99, elapsed_us / 50000));
        if (elapsed_us < 500000)
        {
            // Campo no eixo alfa: Ia positivo e Ib próximo de -Ia/2.
            // Conferir a resposta medida antes de confiar no PI de corrente.
            if (elapsed_us >= 250000)
            {
                test_sum += diagnostic.phase_a_a;
                test_phase_b_sum += diagnostic.phase_b_a;
                ++test_count;
            }
            return set_voltage(calibration_voltage_v, 0, 0);
        }
        if (calibration_step == 2)
        {
            const double phase_a = test_count > 0 ? test_sum / test_count : 0;
            const double phase_b = test_count > 0 ? test_phase_b_sum / test_count : 0;
            if (phase_a < 0.01 || phase_b > -0.003 ||
                std::abs(phase_a + 2 * phase_b) > std::max(0.01, 0.5 * phase_a))
            {
                // A decisão usa médias da janela; preservá-las para explicar a rejeição.
                record_currents(static_cast<float>(phase_a), static_cast<float>(phase_b));
                return fail(ESP_ERR_INVALID_RESPONSE, MotorFault::CURRENT_ALIGNMENT);
            }
            calibration_step = 3;
            if (alignment_count == 0)
                return fail(ESP_ERR_INVALID_RESPONSE, MotorFault::POLE_PAIRS);
            alignment_start_rad = alignment_sum_rad / alignment_count;
            alignment_sum_rad = 0;
            alignment_count = 0;
        }
        // Perfil cosseno: a velocidade começa e termina em zero. Os patamares
        // permitem acomodar a roda antes de medir o deslocamento e o zero.
        if (elapsed_us < 2000000)
            return set_voltage(
              calibration_voltage_v,
              0,
              static_cast<float>(2 * M_PI * (1 - std::cos(M_PI * (elapsed_us - 500000) / 1500000.0))));
        if (elapsed_us < 2500000)
            return set_voltage(calibration_voltage_v, 0, static_cast<float>(4 * M_PI));
        if (calibration_step == 3)
        {
            if (alignment_count == 0)
                return fail(ESP_ERR_INVALID_RESPONSE, MotorFault::POLE_PAIRS);
            calibration_step = 4;
            forward_travel_rad = alignment_sum_rad / alignment_count - alignment_start_rad;
            alignment_sum_rad = 0;
            alignment_count = 0;
        }
        if (elapsed_us < 4000000)
            return set_voltage(
              calibration_voltage_v,
              0,
              static_cast<float>(2 * M_PI * (1 + std::cos(M_PI * (elapsed_us - 2500000) / 1500000.0))));
        if (elapsed_us < 5000000)
            return set_voltage(calibration_voltage_v, 0, 0);
        if (alignment_count == 0)
            return fail(ESP_ERR_INVALID_RESPONSE, MotorFault::POLE_PAIRS);
        const double final_travel_rad = alignment_sum_rad / alignment_count;
        const double return_error_rad = final_travel_rad - alignment_start_rad;
        const double backward_travel = return_error_rad - forward_travel_rad;
        const double rotation = std::abs(forward_travel_rad);
        const double estimated_pairs = 4 * M_PI / std::max(rotation, 1e-6);
        const int pairs = static_cast<int>(std::lround(estimated_pairs));
        if (pairs < 1 || pairs > 64 || std::abs(estimated_pairs - pairs) > 0.15 ||
            forward_travel_rad * backward_travel >= 0 || std::abs(return_error_rad) > rotation * 0.1 ||
            (settings.motor_pole_pairs != 0 && pairs != settings.motor_pole_pairs))
            return fail(ESP_ERR_INVALID_RESPONSE, MotorFault::POLE_PAIRS);
        sensor_direction = forward_travel_rad > 0 ? 1.0F : -1.0F;
        identification.pole_pairs = pairs;
        electrical_zero_rad =
          wrap_angle(sensor_direction * static_cast<float>(pairs) *
                     static_cast<float>(sample.raw_angle_rad + final_travel_rad - travel_rad));
        alignment = {1, hardware_signature(), encoder_signature(settings), pairs,
                     electrical_zero_rad, sensor_direction};
        calibrated = true;
        disable();
        identification.stage = 5;
        identification.progress = 100;
        return ESP_OK;
    }
    if (calibration_step >= 6 && calibration_step <= 8)
    {
        // R/L exige rotor imobilizado. Movimento invalida a aproximação elétrica.
        if (std::abs(travel_rad) > 0.03)
            return fail(ESP_ERR_INVALID_STATE, MotorFault::ROTOR_MOVED);
        if (calibration_step == 6)
        {
            identification.progress =
              static_cast<uint8_t>(std::min<int64_t>(30, elapsed_us / 20000));
            if (elapsed_us > 400000)
            {
                test_sum += current_d_a;
                ++test_count;
            }
            if (elapsed_us < 600000)
                return set_voltage(voltage * std::min(1.0F, elapsed_us / 300000.0F), 0, electrical);
            const double current = test_count > 0 ? test_sum / test_count : 0;
            const double resistance = voltage / std::max(current, 1e-9);
            if (current < 0.01 || resistance > 1000)
                return fail(ESP_ERR_INVALID_RESPONSE, MotorFault::RESISTANCE);
            identification.resistance_mohm = static_cast<int32_t>(std::lround(resistance * 1000));
            calibration_step = 7;
            reset_inductance_axis();
            next_test_us = now_us + 20000;
            return set_voltage(0, 0, electrical);
        }
        if (now_us < next_test_us)
            return ESP_OK;
        return update_inductance(voltage, electrical, now_us);
    }
    if (calibration_step == 9)
    {
        identification.progress = static_cast<uint8_t>(std::min<int64_t>(99, elapsed_us / 100000));
        test_sum += sensor_direction * current_q_a;
        ++test_count;
        if (elapsed_us > 10000000)
            return fail(ESP_ERR_TIMEOUT, MotorFault::KV_TIMEOUT);
        if (now_us >= next_test_us)
        {
            const float speed = static_cast<float>(travel_rad - window_start_rad);
            const float current = static_cast<float>(test_sum / test_count);
            if (previous_window_speed > 1 && speed > 1 &&
                std::abs(speed - previous_window_speed) < 0.05F * speed)
            {
                const float bemf_v =
                  voltage - static_cast<float>(identification.resistance_mohm) / 1000.0F * current;
                if (bemf_v < voltage * 0.2F)
                    return fail(ESP_ERR_INVALID_RESPONSE, MotorFault::KV_SIGNAL);
                identification.kv_milli =
                  static_cast<int32_t>(std::lround(speed * 60 / full_turn_rad / bemf_v * 1000));
                // Clarke/Park com amplitude de pico: P = 3/2 * Vq * Iq.
                identification.torque_constant_unm_a =
                  static_cast<int32_t>(std::lround(1.5F * bemf_v / speed * 1000000));
                disable();
                identification.stage = 10;
                identification.progress = 100;
                return ESP_OK;
            }
            previous_window_speed = speed;
            window_start_rad = travel_rad;
            next_test_us += 1000000;
            test_sum = 0;
            test_count = 0;
        }
        return set_voltage(0, sensor_direction * voltage, electrical);
    }
    return ESP_OK;
}

esp_err_t MotorDriver::update(const AngleSample & sample, int64_t now_us)
{
    if (!initialized)
        return ESP_ERR_INVALID_STATE;
    if (diagnostic.fault != MotorFault::NONE)
        return diagnostic.error;  // Preservar o contexto da falha até reiniciar explicitamente.
    record_timing(sample, now_us);
    float phase_a = 0;
    float phase_b = 0;
    if (offset_count < 128)
    {
        const esp_err_t error = read_currents(phase_a, phase_b, true);
        if (error != ESP_OK)
            return fail(error, MotorFault::ADC);
        ++offset_count;
        if (offset_count == 128)
        {
            for (unsigned index = 0; index < 2; ++index)
                offsets_mv[index] = offset_sums_mv[index] / static_cast<float>(offset_count);
            offset_a_mv = static_cast<int16_t>(std::lround(offsets_mv[0]));
            offset_b_mv = static_cast<int16_t>(std::lround(offsets_mv[1]));
            identification.stage = calibrated ? 5 : 1;
        }
        return ESP_OK;
    }
    // Medir as fases mesmo com o motor parado ou quando o encoder falhar neste ciclo.
    // A proteção de corrente não depende da validade do ângulo.
    const bool active = enabled || is_calibrating();
    if (active && !drive_diagnostic.enable_level)
        return fail(ESP_ERR_INVALID_STATE, MotorFault::BRIDGE_ENABLE);
    esp_err_t error = read_currents(phase_a, phase_b);
    if (error != ESP_OK)
        return fail(error, MotorFault::ADC);
    if (!record_currents(phase_a, phase_b) && active)
        return fail(ESP_ERR_INVALID_STATE, MotorFault::CURRENT_LIMIT);
    const bool drive_test = calibration_step == 13;
    // A leitura é reprocessada a cada ciclo de controle enquanto não chega outra.
    const bool first_instance = sample.time_us != last_sample_us;
    last_sample_us = sample.time_us;
    if (!drive_test)
    {
        const MotorFault sample_fault = check_sample(sample, now_us);
        if (sample_fault != MotorFault::NONE)
        {
            if (!active)
                return ESP_OK;
            previous_update_us = now_us;
            // Amostra velha é falha de aquisição. Uma leitura perdida é apenas
            // descartada: a anterior permanece como referência do giro.
            if (sample_fault == MotorFault::STALE_SAMPLE ||
                (first_instance && ++skipped_samples >= max_skipped_samples))
                return fail(sample.valid || sample.error == ESP_OK ? ESP_ERR_INVALID_STATE
                                                                   : sample.error,
                            sample_fault);
            return ESP_OK;
        }
    }
    if (!drive_test && sample.time_us != previous_sample.time_us)
    {
        if (previous_sample.time_us > 0)
        {
            const int64_t interval_us = sample.time_us - previous_sample.time_us;
            if (interval_us <= 0)
            {
                // Carimbo fora de ordem: sequência quebrada, não leitura perdida.
                previous_update_us = now_us;
                return active ? fail(ESP_ERR_INVALID_STATE, MotorFault::SAMPLE_TIMING) : ESP_OK;
            }
            if (!valid_sample_interval(interval_us))
            {
                if (motion.mode != MotorMode::DISABLED)
                    return fail(ESP_ERR_INVALID_STATE, MotorFault::SAMPLE_TIMING);
                // Lacuna longa: o giro entre as leituras é ambíguo. Retomar a
                // partir desta amostra sem integrar um deslocamento desconhecido.
                previous_sample = sample;
                raw_speed_rad_s = 0;
                if (active)
                {
                    previous_update_us = now_us;
                    if (first_instance && ++skipped_samples >= max_skipped_samples)
                        return fail(ESP_ERR_INVALID_STATE, MotorFault::SAMPLE_TIMING);
                }
                return ESP_OK;
            }
            const double difference =
              angle_difference(sample.raw_angle_rad, previous_sample.raw_angle_rad);
            const float speed =
              static_cast<float>(difference * 1000000.0 / static_cast<double>(interval_us));
            if (active &&
                std::abs(speed) > static_cast<float>(settings.wheel_limit_mrad_s) / 1000.0F)
            {
                // Salto incompatível com o movimento: descartar sem integrar.
                drive_diagnostic.speed_rad_s = speed;
                previous_update_us = now_us;
                if (first_instance && ++skipped_samples >= max_skipped_samples)
                    return fail(ESP_ERR_TIMEOUT, MotorFault::WHEEL_LIMIT);
                return ESP_OK;
            }
            raw_speed_rad_s = speed;
            if (calibration_step == 15)
            {
                // Filtrar a velocidade com sinal antes do módulo evita que o
                // ruído ADC pareça giro. Constante de tempo de 100 ms; as
                // proteções acima continuam usando a derivada sem filtro.
                const float weight = static_cast<float>(interval_us) /
                                     (100000.0F + static_cast<float>(interval_us));
                spin_speed_rad_s += weight * (speed - spin_speed_rad_s);
            }
            drive_diagnostic.speed_rad_s = raw_speed_rad_s;
            travel_rad += difference;
        }
        update_motion(sample);
        previous_sample = sample;
        skipped_samples = 0;
    }
    if (!enabled && !is_calibrating())
        return ESP_OK;
    const int64_t elapsed_us = previous_update_us == 0 ? 500 : now_us - previous_update_us;
    previous_update_us = now_us;
    if (elapsed_us <= 0 || elapsed_us > 2000)
        return fail(ESP_ERR_TIMEOUT, MotorFault::CONTROL_TIMING);
    if (!drive_test && std::abs(raw_speed_rad_s) > static_cast<float>(settings.wheel_limit_mrad_s) / 1000.0F)
        return fail(ESP_ERR_TIMEOUT, MotorFault::WHEEL_LIMIT);
    // Usa o ângulo sem filtro e extrapola até o instante atual para reduzir a defasagem.
    const float predicted_angle =
      drive_test ? 0 : sample.raw_angle_rad +
      raw_speed_rad_s * static_cast<float>(now_us - sample.time_us) / 1000000.0F;
    const float electrical =
      sensor_direction * static_cast<float>(identification.pole_pairs) * predicted_angle -
      electrical_zero_rad;
    // Tabela local no lugar de sinf/cosf: no laço do FOC o libm custa mais que
    // todo o resto da matemática por causa da redução de argumento.
    float cosine = 0.0F;
    float sine = 0.0F;
    fast_sincos::evaluate(electrical, sine, cosine);
    const float beta = (phase_a + 2 * phase_b) / sqrt_three;
    current_d_a = phase_a * cosine + beta * sine;
    current_q_a = -phase_a * sine + beta * cosine;
    if (is_calibrating())
    {
        error = update_identification(sample, now_us);
        return error == ESP_OK || diagnostic.fault != MotorFault::NONE
                 ? error
                 : fail(error, MotorFault::PWM);
    }
    // O alvo final (target_current_a, da telemetria) muda em degraus na
    // cadência do controle: 200 Hz no padrão do LQR/manual. Reproduzir esse
    // ZOH no FOC de 2 kHz injeta degraus de torque repetidos em 200/400/600 Hz,
    // que são audíveis. Distribuir o degrau em uma rampa linear (first-order
    // hold) ao longo de control_period_us suaviza a corrente: o atraso médio
    // (~meio período) é o mesmo do ZOH, mas a corrente não salta. O avanço usa
    // o tempo real (elapsed_us) de cada tick, não o período nominal.
    if (ramp_target_current_a != target_current_a || ramp_start_us == 0)
    {
        // Novo alvo (ou primeiro tick habilitado): a rampa parte do valor já
        // aplicado para não haver degrau, inclusive quando o alvo muda no meio.
        ramp_from_current_a = applied_current_a;
        ramp_target_current_a = target_current_a;
        // O primeiro tick já avança dt/control_period: a rampa começa no tick
        // anterior, como se o degrau tivesse chegado ao fim do período passado.
        ramp_start_us = now_us - elapsed_us;
    }
    const float ramp_fraction = std::clamp(
      static_cast<float>(now_us - ramp_start_us) * control_period_inverse_us, 0.0F, 1.0F);
    applied_current_a =
      ramp_from_current_a + (ramp_target_current_a - ramp_from_current_a) * ramp_fraction;

    const float dt_s = static_cast<float>(elapsed_us) / 1000000.0F;
    const float kp = static_cast<float>(settings.current_kp_milli) / 1000.0F;
    const float ki = static_cast<float>(settings.current_ki_milli) / 1000.0F;
    const float error_d = -current_d_a;
    // PI e feedforward usam o valor suavizado; o alvo final fica só na
    // telemetria. Assim o torque acompanha a rampa nas duas parcelas.
    const float error_q = applied_current_a - current_q_a;
    const float integral_d = integral_d_v + ki * error_d * dt_s;
    const float integral_q = integral_q_v + ki * error_q * dt_s;
    const float voltage_d = kp * error_d + integral_d;
    // Antecipar a queda resistiva medida evita esperar o integral construir R·Iq
    // a cada mudança de torque. O PI corrige o erro e a força contraeletromotriz.
    const float resistance_ohm = static_cast<float>(identification.resistance_mohm) / 1000.0F;
    const float voltage_q = resistance_ohm * applied_current_a + kp * error_q + integral_q;
    // Congela os integradores quando o vetor de tensão satura. Comparar os
    // quadrados evita a chamada de sqrtf em todo tick (só a raiz é paga no
    // caminho saturado, dentro de set_voltage_rotation).
    const float voltage_limit = voltage_limit_v;
    if (voltage_d * voltage_d + voltage_q * voltage_q <= voltage_limit * voltage_limit)
    {
        integral_d_v = integral_d;
        integral_q_v = integral_q;
    }
    // Reusa o cosseno/seno do Park: o inverso de Park usa o mesmo ângulo.
    error = set_voltage_rotation(voltage_d, voltage_q, cosine, sine);
    return error == ESP_OK ? ESP_OK : fail(error, MotorFault::PWM);
}
