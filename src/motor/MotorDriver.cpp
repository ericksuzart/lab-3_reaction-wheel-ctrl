#include "MotorDriver.h"

#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_adc/adc_cali_scheme.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#if defined(ESP_PLATFORM)
#include <hal/ledc_ll.h>
#include <soc/ledc_struct.h>
#endif

#include <algorithm>
#include <cmath>
#include <cstring>

#include "motor/fast_sincos.h"
#include "motor/motor_alignment.h"
#include "sdkconfig.h"

static constexpr int phase_pins[] = {CONFIG_M0_IN1_GPIO, CONFIG_M0_IN2_GPIO, CONFIG_M0_IN3_GPIO};
static constexpr int current_pins[] = {CONFIG_M0_OUT1_CS_GPIO, CONFIG_M0_OUT2_CS_GPIO};
static constexpr auto enable_pin = static_cast<gpio_num_t>(CONFIG_M0_EN_GPIO);
static constexpr float sqrt_three = 1.732050808F;
static constexpr unsigned pwm_frequency_hz = 25000;
static constexpr unsigned pwm_period_us = 1000000 / pwm_frequency_hz;
// Correntes no ADC1 em modo contínuo (DMA) a 20 kHz no total do pattern
// (10 kHz por canal), assíncrono à PWM. O controlador digital converte em
// segundo plano e o tick do FOC drena apenas a última amostra pronta (~2 us),
// sem bloquear em conversões oneshot pelo controlador RTC (~150 us cada).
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

/**
 * @brief Identifica a ligação elétrica da ponte e da medição de corrente.
 * @return Assinatura dos pinos usados pelo motor.
 */
uint32_t MotorDriver::hardware_signature()
{
    uint32_t result = 2166136261U;
    for (const int pin : phase_pins) signature_value(result, static_cast<uint32_t>(pin));
    signature_value(result, static_cast<uint32_t>(enable_pin));
    for (const int pin : current_pins) signature_value(result, static_cast<uint32_t>(pin));
    return result;
}

/**
 * @brief Configura os pinos, o PWM e a aquisição contínua de correntes.
 * @param initial_settings Ajustes iniciais já validados.
 * @return ESP_OK em caso de sucesso ou erro de inicialização do periférico.
 */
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
    rebuild_adc_voltage_lut();
    initialized = true;
    return ESP_OK;
}

/**
 * @brief Prepara os recursos exigidos pelos ajustes solicitados.
 * @param requested Ajustes solicitados pela bancada.
 * @return ESP_OK se os recursos estão prontos ou erro de configuração.
 */
esp_err_t MotorDriver::prepare_settings(const BenchSettings & requested)
{
    cancel_settings();
    if (!initialized || !valid_settings(requested))
        return ESP_ERR_INVALID_STATE;
    if (adc_vref_mv == requested.adc_vref_mv)
        return ESP_OK;
    adc_cali_line_fitting_config_t calibration{};
    calibration.unit_id = ADC_UNIT_1;
    calibration.atten = ADC_ATTEN_DB_12;
    calibration.bitwidth = ADC_BITWIDTH_12;
    calibration.default_vref = requested.adc_vref_mv;
    return adc_cali_create_scheme_line_fitting(&calibration, &pending_adc_calibration);
}

/**
 * @brief Descarta os recursos preparados para ajustes que não foram aplicados.
 */
void MotorDriver::cancel_settings()
{
    if (pending_adc_calibration != nullptr)
        adc_cali_delete_scheme_line_fitting(pending_adc_calibration);
    pending_adc_calibration = nullptr;
}

/**
 * @brief Troca a referência de calibração e reinicia a aquisição de correntes.
 * @param requested Ajustes ativos já validados.
 */
void MotorDriver::apply_settings(const BenchSettings & requested)
{
    if (pending_adc_calibration != nullptr)
    {
        adc_cali_delete_scheme_line_fitting(adc_calibration);
        adc_calibration = pending_adc_calibration;
        pending_adc_calibration = nullptr;
        rebuild_adc_voltage_lut();
    }
    adc_vref_mv = requested.adc_vref_mv;
    motor_supply_mv = requested.motor_supply_mv;
    inverse_supply_v = 1000.0F / static_cast<float>(motor_supply_mv);
    voltage_limit_v = static_cast<float>(requested.motor_voltage_limit_mv) * 0.001F;
    offset_a_mv = offset_b_mv = -1;
    offset_count = 0;
    offset_sums_mv[0] = offset_sums_mv[1] = 0;
    // ADC contínuo: invalida a amostra retida; a próxima leitura espera um frame
    // novo (a referência de calibração pode ter mudado com adc_vref_mv).
    adc_last_read_us = 0;
    adc_last_sample_us = 0;
    current_sample_valid = false;
    current_raw[0] = current_raw[1] = -1;
    current_time_us[0] = current_time_us[1] = 0;
}

/**
 * @brief Pré-calcula a tabela de 12 bits da calibração do ADC em DRAM.
 */
void MotorDriver::rebuild_adc_voltage_lut()
{
    adc_voltage_lut_valid = false;
    if (adc_calibration == nullptr)
        return;
    for (int raw = 0; raw < static_cast<int>(adc_voltage_lut_mv.size()); ++raw)
    {
        int voltage_mv = 0;
        if (adc_cali_raw_to_voltage(adc_calibration, raw, &voltage_mv) != ESP_OK)
            return;
        adc_voltage_lut_mv[static_cast<std::size_t>(raw)] = static_cast<int16_t>(voltage_mv);
    }
    adc_voltage_lut_valid = true;
}

/**
 * @brief Drena as conversões prontas e guarda a posição da última leitura de cada canal.
 * @param readings Conversões acumuladas e índices dos canais.
 * @return Resultado final da leitura do ADC, normalmente ESP_ERR_TIMEOUT quando o lote acaba.
 */
inline esp_err_t MotorDriver::drain_current_frames(CurrentReadings & readings)
{
    for (;;)
    {
        uint32_t length = 0;
        const esp_err_t error =
          adc_continuous_read(adc_handle, adc_drain_buffer, sizeof(adc_drain_buffer), &length, 0);
        if (error != ESP_OK)
            return error;
        const uint32_t results = length / adc_result_bytes;
        for (uint32_t offset = 0; offset < results; ++offset)
        {
            uint16_t value = 0;
            const auto byte_offset = static_cast<std::size_t>(offset) * adc_result_bytes;
            std::memcpy(&value, adc_drain_buffer + byte_offset, sizeof(value));
            // Formato TYPE1 do ESP32: 12 bits de dado e quatro de canal.
            const unsigned channel = value >> 12;
            const int sample_raw = static_cast<int>(value & 0x0FFF);
            const unsigned slot = channel == static_cast<unsigned>(current_channels[0])   ? 0U
                                  : channel == static_cast<unsigned>(current_channels[1]) ? 1U
                                                                                          : 2U;
            if (slot > 1)
                continue;
            readings.raw[slot] = sample_raw;
            readings.last_result_index[slot] = readings.total_results + offset;
            readings.newest_index = readings.total_results + offset;
        }
        readings.total_results += results;
        if (length == 0)
            return ESP_ERR_TIMEOUT;
    }
}

/**
 * @brief Aguarda conversões das duas fases até um prazo absoluto.
 * @param readings Conversões acumuladas e índices dos canais.
 * @param fresh_sample Indica se foram coletadas amostras novas das duas fases.
 * @param deadline_us Prazo absoluto em microssegundos.
 * @return ESP_OK ao obter as fases ou atingir o prazo. Propaga outros erros do ADC.
 */
esp_err_t MotorDriver::wait_for_current_frames(CurrentReadings & readings,
                                               bool & fresh_sample,
                                               int64_t deadline_us)
{
    while (!fresh_sample && esp_timer_get_time() < deadline_us)
    {
        esp_rom_delay_us(adc_wait_step_us);
        const esp_err_t error = drain_current_frames(readings);
        if (error != ESP_OK && error != ESP_ERR_TIMEOUT)
            return error;
        fresh_sample = readings.has_both_phases();
    }
    return ESP_OK;
}

/**
 * @brief Coleta frames do ADC contínuo conforme o caminho de leitura ativo.
 * @param[in,out] readings Conversões acumuladas e índices dos canais.
 * @param[out] fresh_sample Indica se foram coletadas amostras novas das duas fases.
 * @param sample_times_us Vetor opcional: quando presente, espera uma conversão nova.
 * @return ESP_OK, ou o erro do ADC que não seja apenas o lote esgotado.
 */
esp_err_t MotorDriver::collect_current_frames(CurrentReadings & readings,
                                              bool & fresh_sample,
                                              const int64_t * sample_times_us)
{
    // Tick normal: drena só o que o DMA já converteu, sem esperar.
    esp_err_t drain_error = drain_current_frames(readings);
    fresh_sample = readings.has_both_phases();
    if (!fresh_sample && adc_last_read_us == 0)
    {
        // Primeira leitura após o start (boot/apply_settings): aguardar até 2 ms
        // pelo primeiro frame, senão uma amostra legítima do boot viraria falha
        // de ADC (ESP_ERR_TIMEOUT em MotorFault::ADC).
        drain_error = wait_for_current_frames(
          readings, fresh_sample, esp_timer_get_time() + first_sample_timeout_us);
    }
    else if (sample_times_us != nullptr && adc_last_read_us != 0)
    {
        // Identificação: descarta os frames anteriores ao degrau de tensão e
        // espera até 150 us por uma conversão nova. Sem isso o pulso reutiliza a
        // amostra antiga (timeout do driver não bloqueia) e pulse_us/L ficam com
        // viés. O bloqueio fica restrito a este caminho, nunca ao tick do FOC.
        (void)drain_current_frames(readings);
        readings.raw[0] = readings.raw[1] = -1;
        readings.total_results = 0;
        fresh_sample = false;
        drain_error = wait_for_current_frames(
          readings, fresh_sample, esp_timer_get_time() + pulse_sample_timeout_us);
        fresh_sample = readings.has_both_phases();
    }
    if (drain_error != ESP_OK && drain_error != ESP_ERR_TIMEOUT)
        return drain_error;
    return ESP_OK;
}

/**
 * @brief Carimba o instante estimado de cada conversão e retém a última amostra.
 * @param[in,out] readings Conversões drenadas; recebe a amostra retida quando não há frame novo.
 * @param fresh_sample Indica se foram coletadas amostras novas das duas fases.
 * @param[in,out] conversion_us Dois tempos de conversão; mantém os anteriores sem frame novo.
 * @return ESP_OK ou ESP_ERR_TIMEOUT quando a amostra retida ficou velha demais.
 */
esp_err_t MotorDriver::stamp_conversion_times(CurrentReadings & readings,
                                              bool fresh_sample,
                                              int64_t * conversion_us)
{
    // Carimbo estimado de cada conversão. O frame mais novo terminou agora (a
    // leitura bloqueante retorna na conclusão do frame); dentro do frame o
    // pattern alterna A e B com uma conversão de defasagem. Premissa: a ordem
    // do pattern (canal 0 do pattern = fase A, canal 1 = fase B) é a mesma de
    // current_channels e o dreno mantém a ordem do DMA. Incerteza residual:
    // até adc_wait_step_us (20 us) da espera em microssegundos + jitter do DMA.
    const int64_t now_us = esp_timer_get_time();
    const int64_t sample_period_us = 1000000 / static_cast<int64_t>(current_sample_frequency_hz);
    if (fresh_sample)
    {
        for (unsigned index = 0; index < 2; ++index)
        {
            // O último resultado drenado é o mais novo (now_us); o outro canal
            // fica a diferença de posições vezes o período de uma conversão
            // (normalmente 50 us).
            const uint32_t age_conversions =
              readings.newest_index - readings.last_result_index[index];
            conversion_us[index] =
              now_us - static_cast<int64_t>(age_conversions) * adc_conversion_period_us;
            current_raw[index] = readings.raw[index];
            current_time_us[index] = conversion_us[index];
        }
        adc_last_read_us = now_us;
        adc_last_sample_us = now_us;
        current_sample_valid = true;
        return ESP_OK;
    }
    // Sem frame novo: o DMA pode estar parado (falha) ou a leitura apenas
    // repetir a amostra do mesmo tick. Repetir por muito tempo mascararia
    // uma falha de aquisição, então a amostra retida só vale 3 períodos.
    if (!current_sample_valid || now_us - adc_last_sample_us > 3 * sample_period_us)
        return ESP_ERR_TIMEOUT;
    for (unsigned index = 0; index < 2; ++index) readings.raw[index] = current_raw[index];
    return ESP_OK;
}

/**
 * @brief Converte as leituras das fases A e B em corrente e registra o diagnóstico.
 * @param[in,out] diagnostic Diagnóstico que recebe tensões, offsets e validade.
 * @param[out] phase_a Corrente medida da fase A em ampères.
 * @param[out] phase_b Corrente medida da fase B em ampères.
 * @param offsets_only Ativa a acumulação de offset durante a calibração das correntes.
 * @param[out] sample_times_us Vetor opcional para os dois tempos de conversão em microssegundos.
 * @return ESP_OK com leituras utilizáveis ou erro de aquisição, calibração ou faixa.
 */
esp_err_t MotorDriver::read_currents(MotorDiagnostic & diagnostic,
                                     float & phase_a,
                                     float & phase_b,
                                     bool offsets_only,
                                     int64_t * sample_times_us)
{
    diagnostic.currents_valid = false;
    diagnostic.adc_voltage_a_mv = diagnostic.adc_voltage_b_mv = -1;
    diagnostic.offset_a_mv = offset_count >= 128 ? offset_a_mv : static_cast<int16_t>(-1);
    diagnostic.offset_b_mv = offset_count >= 128 ? offset_b_mv : static_cast<int16_t>(-1);

    CurrentReadings readings;
    bool fresh_sample;
    const esp_err_t collect_error = collect_current_frames(readings, fresh_sample, sample_times_us);
    if (collect_error != ESP_OK)
        return collect_error;  // driver parado/sem memória: falha de ADC no chamador

    int64_t conversion_us[2] = {current_time_us[0], current_time_us[1]};
    const esp_err_t stamp_error = stamp_conversion_times(readings, fresh_sample, conversion_us);
    if (stamp_error != ESP_OK)
        return stamp_error;

    float values[2]{};
    for (unsigned index = 0; index < 2; ++index)
    {
        int voltage_mv = 0;
        const int raw = readings.raw[index];
        if (adc_voltage_lut_valid && raw >= 0 && raw < static_cast<int>(adc_voltage_lut_mv.size()))
            voltage_mv = adc_voltage_lut_mv[static_cast<std::size_t>(raw)];
        else
        {
            const esp_err_t error = adc_cali_raw_to_voltage(adc_calibration, raw, &voltage_mv);
            if (error != ESP_OK)
                return error;
        }
        if (index == 0)
            diagnostic.adc_voltage_a_mv = static_cast<int16_t>(voltage_mv);
        else
            diagnostic.adc_voltage_b_mv = static_cast<int16_t>(voltage_mv);
        if (raw <= 8 || raw >= 4087 || voltage_mv < 100 || voltage_mv > 3000)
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

/**
 * @brief Converte o ângulo elétrico e aplica a referência de tensão.
 * @param voltage_d Componente direta de tensão em volts.
 * @param voltage_q Componente de quadratura de tensão em volts.
 * @param electrical_angle_rad Ângulo elétrico em radianos.
 * @return ESP_OK, ESP_ERR_INVALID_ARG ou erro do PWM.
 */
esp_err_t MotorDriver::set_voltage(float voltage_d, float voltage_q, float electrical_angle_rad)
{
    if (!std::isfinite(electrical_angle_rad))
        return ESP_ERR_INVALID_ARG;
    float sine = 0.0F;
    float cosine = 0.0F;
    fast_sincos::evaluate(electrical_angle_rad, sine, cosine);
    return set_voltage_rotation(voltage_d, voltage_q, cosine, sine);
}

/**
 * @brief Limita o vetor de tensão e atualiza os três canais de PWM.
 * @param voltage_d Componente direta de tensão em volts.
 * @param voltage_q Componente de quadratura de tensão em volts.
 * @param cosine Cosseno do ângulo elétrico.
 * @param sine Seno do ângulo elétrico.
 * @return ESP_OK, ESP_ERR_INVALID_ARG ou erro do acionamento.
 */
esp_err_t MotorDriver::set_voltage_rotation(float voltage_d,
                                            float voltage_q,
                                            float cosine,
                                            float sine)
{
    if (!std::isfinite(voltage_d) || !std::isfinite(voltage_q) || !std::isfinite(cosine) ||
        !std::isfinite(sine))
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
    uint32_t duties[3]{};
    for (unsigned index = 0; index < 3; ++index)
    {
        // Arredondamento em float (o duty é sempre positivo): evita a conversão
        // para double e a chamada de lround a cada canal.
        duties[index] = static_cast<uint32_t>(
          std::clamp(0.5F + phases[index] * inverse_supply_v, 0.0F, 1.0F) * 2047.0F + 0.5F);
    }
#if defined(ESP_PLATFORM)
    // Confere com prazo limitado que nenhum canal ainda carrega a escrita
    // anterior antes de alterar duty e conf1, evitando espera infinita no hardware.
    auto & group = LEDC.channel_group[LEDC_HIGH_SPEED_MODE];
    if (group.channel[0].conf1.duty_start || group.channel[1].conf1.duty_start ||
        group.channel[2].conf1.duty_start)
    {
        const int64_t deadline_us = esp_timer_get_time() + 2 * static_cast<int64_t>(pwm_period_us);
        while (group.channel[0].conf1.duty_start || group.channel[1].conf1.duty_start ||
               group.channel[2].conf1.duty_start)
        {
            if (esp_timer_get_time() >= deadline_us)
                return ESP_ERR_TIMEOUT;
        }
    }
    for (unsigned index = 0; index < 3; ++index)
    {
        const auto channel = static_cast<ledc_channel_t>(index);
        ledc_ll_set_duty_int_part(&LEDC, LEDC_HIGH_SPEED_MODE, channel, duties[index]);
        ledc_ll_set_fade_param(&LEDC, LEDC_HIGH_SPEED_MODE, channel, 1, 1, 0, 1);
        ledc_ll_set_sig_out_en(&LEDC, LEDC_HIGH_SPEED_MODE, channel, true);
        group.channel[channel].conf1.duty_start = 1;
        voltage_duties[index] = duties[index];
    }
#else
    for (unsigned index = 0; index < 3; ++index)
    {
        const auto channel = static_cast<ledc_channel_t>(index);
        esp_err_t error = ledc_set_duty(LEDC_HIGH_SPEED_MODE, channel, duties[index]);
        if (error == ESP_OK)
            error = ledc_update_duty(LEDC_HIGH_SPEED_MODE, channel);
        if (error != ESP_OK)
            return error;
        voltage_duties[index] = duties[index];
    }
#endif
    applied_voltage_d_v = voltage_d;
    applied_voltage_q_v = voltage_q;
    return ESP_OK;
}

/**
 * @brief Confere o PWM neutro antes de habilitar a ponte.
 * @return ESP_OK quando a habilitação é confirmada ou erro de PWM, pino ou estado.
 */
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

/**
 * @brief Registra o nível de EN, os duties e a tensão aplicada.
 * @param[out] drive_diagnostic Diagnóstico do acionamento a atualizar.
 */
void MotorDriver::record_bridge(MotorDriveDiagnostic & drive_diagnostic) const
{
    drive_diagnostic.enable_requested = bridge_enabled;
    drive_diagnostic.enable_level = get_enable_level() != 0;
    drive_diagnostic.duty_a = get_duty(0);
    drive_diagnostic.duty_b = get_duty(1);
    drive_diagnostic.duty_c = get_duty(2);
    drive_diagnostic.voltage_d_v = applied_voltage_d_v;
    drive_diagnostic.voltage_q_v = applied_voltage_q_v;
}

/**
 * @brief Contabiliza uma leitura de offset e calcula a média ao completar 128.
 * @return Verdadeiro quando os offsets passam a estar disponíveis.
 */
bool MotorDriver::take_offset_sample()
{
    ++offset_count;
    if (offset_count < 128)
        return false;
    for (unsigned index = 0; index < 2; ++index)
        offsets_mv[index] = offset_sums_mv[index] / static_cast<float>(offset_count);
    offset_a_mv = static_cast<int16_t>(std::lroundf(offsets_mv[0]));
    offset_b_mv = static_cast<int16_t>(std::lroundf(offsets_mv[1]));
    return true;
}

/**
 * @brief Registra as fases medidas e calcula a corrente da terceira fase.
 * @param[in,out] diagnostic Diagnóstico que recebe as correntes.
 * @param phase_a Corrente da fase A em ampères.
 * @param phase_b Corrente da fase B em ampères.
 */
void MotorDriver::record_currents(MotorDiagnostic & diagnostic, float phase_a, float phase_b)
{
    diagnostic.currents_valid = true;
    diagnostic.phase_a_a = phase_a;
    diagnostic.phase_b_a = phase_b;
    diagnostic.phase_c_a = -phase_a - phase_b;
}

/**
 * @brief Desliga EN e marca a ponte como desabilitada.
 */
void MotorDriver::lower_enable()
{
    gpio_set_level(enable_pin, 0);
    bridge_enabled = false;
}

/**
 * @brief Zera os três canais de PWM depois de desligar a ponte.
 */
void MotorDriver::disable_pwm() const
{
    if (!initialized)
        return;
    for (unsigned index = 0; index < 3; ++index)
    {
        const auto channel = static_cast<ledc_channel_t>(index);
#if defined(ESP_PLATFORM)
        // Se uma atualização anterior ficou presa em duty_start, ledc_stop força
        // a saída em nível baixo sem entrar na espera bloqueante do hardware.
        if (LEDC.channel_group[LEDC_HIGH_SPEED_MODE].channel[channel].conf1.duty_start)
        {
            ledc_stop(LEDC_HIGH_SPEED_MODE, channel, 0);
            continue;
        }
#endif
        ledc_set_duty(LEDC_HIGH_SPEED_MODE, channel, 0);
        ledc_update_duty(LEDC_HIGH_SPEED_MODE, channel);
    }
}

/**
 * @brief Zera a tensão aplicada registrada sem escrever no PWM.
 */
void MotorDriver::clear_applied_voltage()
{
    applied_voltage_d_v = applied_voltage_q_v = 0;
}

/**
 * @brief Lê o nível atual do pino de habilitação.
 * @return Nível lido do GPIO de EN.
 */
int MotorDriver::get_enable_level() const
{
    return gpio_get_level(enable_pin);
}

/**
 * @brief Lê o duty carregado em um canal do LEDC.
 * @param index Canal do PWM (0 a 2).
 * @return Duty atual do canal.
 */
uint16_t MotorDriver::get_duty(unsigned index) const
{
    const auto channel = static_cast<ledc_channel_t>(index);
#if defined(ESP_PLATFORM)
    uint32_t duty = 0;
    ledc_ll_get_duty(&LEDC, LEDC_HIGH_SPEED_MODE, channel, &duty);
    return static_cast<uint16_t>(duty);
#else
    return static_cast<uint16_t>(ledc_get_duty(LEDC_HIGH_SPEED_MODE, channel));
#endif
}

/**
 * @brief Confere se os três canais carregaram os últimos duties escritos.
 * @return Verdadeiro quando o hardware já aplicou a última referência.
 */
bool MotorDriver::voltage_loaded() const
{
    for (unsigned index = 0; index < 3; ++index)
        if (ledc_get_duty(LEDC_HIGH_SPEED_MODE, static_cast<ledc_channel_t>(index)) !=
            voltage_duties[index])
            return false;
    return true;
}
