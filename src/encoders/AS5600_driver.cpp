#include "AS5600_driver.h"

#include <esp_adc/adc_cali_scheme.h>
#include <esp_timer.h>

#include "angle_math.h"

namespace
{
// A referência I2C de comparação custa ~0,39 ms por transação, quase o custo
// fixo da amostra analógica. No modo analógico ela atualiza a curva a cada
// quatro amostras; as demais reaproveitam a última leitura.
constexpr uint32_t i2c_reference_interval = 4;
}  // namespace

AS5600_driver::~AS5600_driver()
{
    cancel_settings();
    if (i2c_device != nullptr)
        i2c_master_bus_rm_device(i2c_device);

    if (i2c_bus != nullptr)
        i2c_del_master_bus(i2c_bus);

    if (calibration_handle != nullptr)
        adc_cali_delete_scheme_line_fitting(calibration_handle);
}

esp_err_t AS5600_driver::init(const AS5600_config & hardware_config,
                              adc_oneshot_unit_handle_t shared_adc,
                              const BenchSettings & initial_settings,
                              bool motor)
{
    if (hardware_config.adc_gpio == 0 || hardware_config.sda_gpio == GPIO_NUM_0 ||
        hardware_config.scl_gpio == GPIO_NUM_0 || adc_handle != nullptr || shared_adc == nullptr ||
        !valid_settings(initial_settings))
    {
        return ESP_ERR_INVALID_ARG;
    }

    config = hardware_config;
    is_motor = motor;
    adc_unit_t adc_unit = ADC_UNIT_2;
    esp_err_t error = adc_oneshot_io_to_channel(config.adc_gpio, &adc_unit, &adc_channel);

    if (error != ESP_OK || adc_unit != ADC_UNIT_2)
        return error != ESP_OK ? error : ESP_ERR_INVALID_ARG;

    adc_handle = shared_adc;
    const adc_oneshot_chan_cfg_t channel_config = {ADC_ATTEN_DB_12, ADC_BITWIDTH_12};
    error = adc_oneshot_config_channel(adc_handle, adc_channel, &channel_config);

    if (error != ESP_OK)
        return error;

    i2c_master_bus_config_t bus_config{};
    bus_config.i2c_port = config.i2c_port;
    bus_config.sda_io_num = config.sda_gpio;
    bus_config.scl_io_num = config.scl_gpio;
    bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_config.glitch_ignore_cnt = 7;

    // A placa já tem pull-ups externos de 4,7 kOhm.
    error = i2c_new_master_bus(&bus_config, &i2c_bus);

    if (error != ESP_OK)
        return error;

    error = prepare_settings(initial_settings);

    if (error == ESP_OK)
        commit_settings(initial_settings);

    return error;
}

esp_err_t AS5600_driver::prepare_settings(const BenchSettings & requested)
{
    cancel_settings();

    if (!valid_settings(requested))
        return ESP_ERR_INVALID_ARG;

    const uint32_t period_us = is_motor ? requested.motor_period_us : requested.pendulum_period_us;
    const uint32_t cutoff_hz =
      is_motor ? requested.motor_filter_cutoff_hz : requested.pendulum_filter_cutoff_hz;

    if (requested.read_mode == ReadMode::ANALOG &&
        !pending_filter.configure(
          requested.filter_type, requested.filter_order, cutoff_hz, period_us))
        return ESP_ERR_INVALID_ARG;

    if (calibration_handle == nullptr || requested.adc_vref_mv != settings.adc_vref_mv)
    {
        adc_cali_line_fitting_config_t calibration_config{};
        calibration_config.unit_id = ADC_UNIT_2;
        calibration_config.atten = ADC_ATTEN_DB_12;
        calibration_config.bitwidth = ADC_BITWIDTH_12;
        calibration_config.default_vref = requested.adc_vref_mv;
        const esp_err_t error =
          adc_cali_create_scheme_line_fitting(&calibration_config, &pending_calibration);

        if (error != ESP_OK)
            return error;
    }

    if (i2c_device == nullptr || requested.i2c_hz != settings.i2c_hz)
    {
        i2c_device_config_t device_config{};
        device_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        device_config.device_address = 0x36;
        device_config.scl_speed_hz = requested.i2c_hz;
        const esp_err_t error = i2c_master_bus_add_device(i2c_bus, &device_config, &pending_device);

        if (error != ESP_OK)
        {
            cancel_settings();
            return error;
        }
    }
    return ESP_OK;
}

void AS5600_driver::commit_settings(const BenchSettings & requested)
{
    if (pending_calibration != nullptr)
    {
        if (calibration_handle != nullptr)
            adc_cali_delete_scheme_line_fitting(calibration_handle);

        calibration_handle = pending_calibration;
        pending_calibration = nullptr;
    }
    if (pending_device != nullptr)
    {
        if (i2c_device != nullptr)
            i2c_master_bus_rm_device(i2c_device);

        i2c_device = pending_device;
        pending_device = nullptr;
    }
    settings = requested;
    filter = pending_filter;
    filter.reset();
    last_sample = {};
    filter_initialized = false;
    next_config_check_us = 0;
    config_error_streak = 0;
    config_checked_this_sample = false;
    // Referências defasadas: cada passe paga no máximo uma transação I2C de
    // comparação; as duas no mesmo passe custariam ~780 us na aquisição de 2 ms.
    i2c_reference_counter = is_motor ? 0 : i2c_reference_interval / 2;
    const uint32_t period_us = is_motor ? requested.motor_period_us : requested.pendulum_period_us;
    // Abaixo de 2 ms a referência e a conferência de CONF saem do passe; o
    // serviço de leitura as executa depois das leituras, com folga suficiente.
    reference_offpass = settings.read_mode == ReadMode::ANALOG && period_us < 2000;
    reference_sample = {};
    next_reference_us = 0;
    deferred_config = settings.read_mode == ReadMode::ANALOG && period_us < 2000;
    settle_pending = false;
    // Zero e sentido ficam prontos para o caminho quente de adjust_angle.
    direction = (is_motor ? settings.motor_reverse : settings.pendulum_reverse) ? -1.0F : 1.0F;
    const uint32_t zero_mdeg = is_motor ? settings.motor_zero_mdeg : settings.pendulum_zero_mdeg;
    zero_rad = static_cast<float>(zero_mdeg * full_turn_rad / 360000.0);
}

void AS5600_driver::cancel_settings()
{
    if (pending_calibration != nullptr)
    {
        adc_cali_delete_scheme_line_fitting(pending_calibration);
        pending_calibration = nullptr;
    }
    if (pending_device != nullptr)
    {
        i2c_master_bus_rm_device(pending_device);
        pending_device = nullptr;
    }
}

AngleSample AS5600_driver::read_angle()
{
    AngleSample sample;
    config_checked_this_sample = false;
    const int64_t started_us = esp_timer_get_time();
    float angle_rad = 0.0F;
    bool output_ready = false;

    if (adc_handle != nullptr && i2c_device != nullptr)
    {
        // Ambos os caminhos precisam de conversões contínuas. Preservar OUT no
        // modo I2C e conferir a configuração a cada 100 ms nos dois modos.
        esp_err_t config_error = ESP_OK;
        if (deferred_config)
        {
            // Em 1 kHz a conferência roda em service_config(), fora deste passe.
            // Uma escrita de configuração invalida uma amostra para o DAC estabilizar.
            if (settle_pending)
            {
                settle_pending = false;
                config_error = ESP_ERR_NOT_FINISHED;
            }
        }
        else
        {
            config_error = ensure_configuration(sample);
            if (config_error != ESP_OK && config_error != ESP_ERR_NOT_FINISHED &&
                config_error != ESP_ERR_INVALID_RESPONSE)
            {
                // A conferência de CONF é diagnóstico: falha de I2C não pode
                // invalidar a leitura analógica. Reagenda a checagem, reinicia o
                // filtro (o sensor pode ter resetado) e, se persistir, reseta o
                // barramento para sair de um lock-up.
                next_config_check_us = next_config_check_deadline(esp_timer_get_time());
                filter_initialized = false;
                if (++config_error_streak >= 3)
                {
                    config_error_streak = 0;
                    if (i2c_bus != nullptr)
                        i2c_master_bus_reset(i2c_bus);
                }
                sample.stage = "CONFIG_READ";
                sample.config_register = -1;
                config_error = ESP_OK;
            }
            else if (config_error == ESP_OK)
                config_error_streak = 0;
        }
        sample.error = config_error;
        if (config_error == ESP_OK)
        {
            output_ready = true;
            sample.stage = settings.read_mode == ReadMode::ANALOG ? "ADC" : "STATUS_READ";
            sample.error = settings.read_mode == ReadMode::ANALOG
                             ? read_analog(angle_rad, sample)
                             : read_i2c(angle_rad, sample);
        }
    }

    // O instante representa o meio da operação, não a conversão interna do AS5600.
    sample.time_us = started_us + (esp_timer_get_time() - started_us) / 2;
    sample.valid = sample.error == ESP_OK;
    if (sample.valid)
    {
        sample.stage = "OK";
        angle_rad = adjust_angle(angle_rad);
        sample.raw_angle_rad = angle_rad;
        sample.angle_rad = settings.read_mode == ReadMode::ANALOG
                             ? filter_angle(angle_rad, sample.time_us)
                             : angle_rad;
    }
    else
        filter_initialized = false;

    if (settings.read_mode == ReadMode::I2C)
    {
        // O modo I2C já fornece a referência; não repetir a transação.
        sample.i2c_angle_rad = sample.angle_rad;
        sample.i2c_valid = sample.valid;
        sample.i2c_error = sample.error;
        sample.i2c_time_us = sample.time_us;
    }
    else
    {
        // A referência I2C custa outra transação. Acima de 2 ms ela atualiza a
        // cada quatro amostras; nas demais, o cache mantém o timestamp original
        // da última leitura real porque a curva I2C do sensor anda em degraus.
        // No passe da conferência de CONF ela é pulada: as duas transações
        // juntas (~720 us) estourariam a guarda de 1,5 período. Abaixo de 2 ms
        // quem atualiza o cache é service_reference(), fora do passe.
        if (output_ready && !reference_offpass && i2c_reference_counter == 0 &&
            !config_checked_this_sample)
        {
            read_reference();
        }
        use_reference(sample);
        if (output_ready && !reference_offpass)
            i2c_reference_counter = (i2c_reference_counter + 1) % i2c_reference_interval;
    }

    last_sample = sample;
    return sample;
}

void AS5600_driver::service_config()
{
    if (!deferred_config)
        return;
    AngleSample sample;
    const esp_err_t error = ensure_configuration(sample);
    if (error == ESP_ERR_NOT_FINISHED)
    {
        settle_pending = true;  // Próxima leitura descarta uma amostra.
        config_error_streak = 0;
    }
    else if (error != ESP_OK)
    {
        // Falha de I2C na conferência: reagenda, reinicia o filtro e, após três
        // falhas seguidas, reseta o barramento para não ficar travado até reboot.
        next_config_check_us = next_config_check_deadline(esp_timer_get_time());
        filter_initialized = false;
        if (++config_error_streak >= 3)
        {
            config_error_streak = 0;
            if (i2c_bus != nullptr)
                i2c_master_bus_reset(i2c_bus);
        }
    }
    else
        config_error_streak = 0;
}

bool AS5600_driver::service_reference(int64_t now_us, int64_t next_deadline_us)
{
    if (!reference_offpass || i2c_device == nullptr)
        return false;
    if (now_us < next_reference_us)
        return false;
    // Só lê se a folga até o próximo prazo comporta a transação; caso contrário,
    // tenta no passe seguinte e não desloca a grade de aquisição.
    if (next_deadline_us - now_us < reference_budget_us())
        return false;
    next_reference_us = next_reference_deadline(now_us);
    read_reference();
    return true;
}

int64_t AS5600_driver::reference_budget_us() const
{
    // Registro + endereço e cinco bytes lidos (STATUS..ANGLE), com start/stop e
    // ACKs: ~80 bits no barramento. A margem cobre o overhead do driver.
    constexpr int64_t bits = 80;
    constexpr int64_t margin_us = 300;
    if (settings.i2c_hz == 0)
        return margin_us;
    return bits * 1000000 / settings.i2c_hz + margin_us;
}

int64_t AS5600_driver::next_reference_deadline(int64_t now_us) const
{
    // Mesma grade de 100 ms das conferências, em fases diferentes: o motor lê a
    // referência 25 ms depois da grade e a haste 75 ms depois. Assim a leitura
    // fora do passe não cai no mesmo passe da conferência de CONF nem no da
    // outra referência, e cada encoder atualiza a curva a 10 Hz.
    constexpr int64_t period_us = 100000;
    const int64_t phase_us = is_motor ? 25000 : 75000;
    const int64_t offset_us = now_us - phase_us;
    const int64_t cycles = offset_us >= 0 ? offset_us / period_us
                                          : (offset_us - (period_us - 1)) / period_us;
    return phase_us + (cycles + 1) * period_us;
}

esp_err_t AS5600_driver::read_reference()
{
    AngleSample reference;
    float angle_rad = 0.0F;
    const int64_t started_us = esp_timer_get_time();
    const esp_err_t error = read_i2c(angle_rad, reference);
    reference.i2c_time_us = started_us + (esp_timer_get_time() - started_us) / 2;
    reference.i2c_valid = error == ESP_OK;
    reference.i2c_error = error;
    if (error == ESP_OK)
        reference.i2c_angle_rad = adjust_angle(angle_rad);
    reference_sample = reference;
    return error;
}

void AS5600_driver::use_reference(AngleSample & sample) const
{
    sample.i2c_angle_rad = reference_sample.i2c_angle_rad;
    sample.i2c_time_us = reference_sample.i2c_time_us;
    sample.i2c_valid = reference_sample.i2c_valid;
    sample.i2c_error = reference_sample.i2c_error;
    sample.magnet_status = reference_sample.magnet_status;
}

esp_err_t AS5600_driver::ensure_configuration(AngleSample & sample)
{
    const int64_t now_us = esp_timer_get_time();
    // A conferência custa uma transação I2C (~0,33 ms). Nos dois modos ela é
    // feita no máximo a cada 100 ms: um reset do sensor é detectado nesse prazo
    // e a amostra analógica deixa de pagar uma leitura de CONF por leitura.
    if (now_us < next_config_check_us)
        return ESP_OK;
    // CONF_H/L: NOM (PM=00), watchdog desligado. O watchdog pode entrar em
    // LPM3 após repouso e manter o ângulo por 100 ms, embora a UART siga rápida.
    // Não escrever ZPOS/MPOS/MANG, filtros internos ou OTP.
    // No modo analógico, OUT em REDUCED (10–90% VCC) nos dois encoders. Em FULL
    // a saída chega a ~3,3 V e satura o ADC de 12 dB (fundo de escala ~3,1 V):
    // raw 4095 vira ADC_SATURATED e a amostra é descartada.
    constexpr uint8_t config_register = 0x07;
    constexpr uint8_t watchdog_mask = 0x20;
    constexpr uint8_t output_mask = 0x30;
    constexpr uint8_t power_mask = 0x03;
    const uint8_t controlled_low_bits = settings.read_mode == ReadMode::ANALOG
                                         ? output_mask | power_mask : power_mask;
    const uint8_t expected_low = settings.read_mode == ReadMode::ANALOG ? 0x10 : 0;
    uint8_t config_value[2]{};
    sample.stage = "CONFIG_READ";
    esp_err_t error = i2c_master_transmit_receive(
      i2c_device, &config_register, 1, config_value, sizeof(config_value), settings.i2c_timeout_ms);

    if (error != ESP_OK)
        return error;

    sample.config_register = config_value[1];

    if ((config_value[0] & watchdog_mask) == 0 &&
        (config_value[1] & controlled_low_bits) == expected_low)
    {
        config_checked_this_sample = true;
        next_config_check_us = next_config_check_deadline(now_us);
        return ESP_OK;
    }

    filter_initialized = false;
    const uint8_t command[] = {config_register,
                               static_cast<uint8_t>(config_value[0] & ~watchdog_mask),
                               static_cast<uint8_t>((config_value[1] & ~controlled_low_bits) | expected_low)};
    sample.stage = "CONFIG_WRITE";
    error = i2c_master_transmit(i2c_device, command, sizeof(command), settings.i2c_timeout_ms);

    if (error != ESP_OK)
        return error;

    sample.stage = "CONFIG_VERIFY";
    error = i2c_master_transmit_receive(
      i2c_device, &config_register, 1, config_value, sizeof(config_value), settings.i2c_timeout_ms);

    if (error != ESP_OK)
        return error;

    sample.config_register = config_value[1];
    // A próxima amostra espera a saída DAC estabilizar após a escrita.
    if ((config_value[0] & watchdog_mask) != 0 ||
        (config_value[1] & controlled_low_bits) != expected_low)
        return ESP_ERR_INVALID_RESPONSE;

    next_config_check_us = next_config_check_deadline(now_us);
    sample.stage = "SETTLING";
    return ESP_ERR_NOT_FINISHED;
}

int64_t AS5600_driver::next_config_check_deadline(int64_t now_us) const
{
    // Grade absoluta de 100 ms com a haste defasada em 50 ms. Usar a grade, e
    // não "agora + 100 ms", mantém as duas conferências em passes diferentes
    // mesmo quando uma delas atrasa; sem isso, a soma das duas transações no
    // mesmo passe encostaria na guarda de 1,5 período da aquisição de 2 ms.
    constexpr int64_t period_us = 100000;
    constexpr int64_t offset_us = 50000;
    const int64_t phase_us = is_motor ? 0 : offset_us;
    return (now_us - phase_us) / period_us * period_us + phase_us + period_us;
}

esp_err_t AS5600_driver::read_analog(float & angle_rad, AngleSample & sample)
{
    const int analog_min_mv =
      static_cast<int>(is_motor ? settings.motor_min_mv : settings.pendulum_min_mv);
    const int analog_max_mv =
      static_cast<int>(is_motor ? settings.motor_max_mv : settings.pendulum_max_mv);
    // Cada conversão do oversampling chamava wrap_angle(double), que usa fmod, e
    // angle_difference(double), que usa remainder; são centenas de instruções de
    // soft-float por conversão. Frações, média circular e wrap em float custam
    // instruções do FPU e mantêm a mesma semântica do caminho.
    constexpr float turn_rad = static_cast<float>(full_turn_rad);
    constexpr float segment_scale = 1.0F / 32.0F;
    const float minimum_mv = static_cast<float>(analog_min_mv);
    const float range_mv = static_cast<float>(analog_max_mv - analog_min_mv);
    const float inverse_range_mv = 1.0F / range_mv;
    float reference_rad = 0.0F;
    float delta_sum_rad = 0.0F;
    int voltage_sum_mv = 0;
    uint32_t retries = 0;
    for (uint32_t index = 0; index < settings.oversampling;)
    {
        int raw = 0;
        esp_err_t error = adc_oneshot_read(adc_handle, adc_channel, &raw);

        if (error != ESP_OK)
            return error;

        if (raw == 4095)
        {
            sample.stage = "ADC_SATURATED";
            if (retries++ < 2)
                continue;
            return ESP_ERR_INVALID_RESPONSE;  // Saturação não é um ângulo confiável.
        }

        int measured_mv = 0;
        error = adc_cali_raw_to_voltage(calibration_handle, raw, &measured_mv);

        if (error != ESP_OK)
            return error;

        sample.voltage_mv = measured_mv;
        const float fraction =
          static_cast<float>(measured_mv - analog_min_mv) * inverse_range_mv;

        // Tolera o ruído nos extremos sem converter tensão fora da faixa em outra volta.
        if (fraction < -0.02F || fraction > 1.02F)
        {
            sample.stage = "ADC_RANGE";
            // Um pico isolado no retorno de 0/360° não representa outra volta.
            // Repetir no máximo duas conversões por amostra, sem ampliar a faixa
            // nem usar I2C ou posição antiga. Exigir todas as conversões válidas.
            if (retries++ < 2)
                continue;
            return ESP_ERR_INVALID_RESPONSE;
        }
        voltage_sum_mv += measured_mv;

        // A tabela inverte a curva tensão/ângulo medida contra I2C. Aplicar
        // antes da média circular mantém a mesma conversão em aquisição e controle.
        const auto & corrections = is_motor ? settings.motor_adc_correction_mv
                                            : settings.pendulum_adc_correction_mv;
        float lower_mv = minimum_mv;
        float calibrated_fraction = fraction;
        for (std::size_t segment = 0; segment <= corrections.size(); ++segment)
        {
            const float upper_mv =
              minimum_mv + range_mv * static_cast<float>(segment + 1) * segment_scale +
              static_cast<float>(segment < corrections.size() ? corrections[segment] : 0);
            if (measured_mv <= upper_mv || segment == corrections.size())
            {
                calibrated_fraction =
                  (static_cast<float>(segment) +
                   (static_cast<float>(measured_mv) - lower_mv) / (upper_mv - lower_mv)) *
                  segment_scale;
                break;
            }
            lower_mv = upper_mv;
        }
        float clamped_fraction = calibrated_fraction;
        if (clamped_fraction < 0.0F)
            clamped_fraction = 0.0F;
        else if (clamped_fraction > 1.0F)
            clamped_fraction = 1.0F;
        const float reading_rad = wrap_angle(clamped_fraction * turn_rad);

        if (index == 0)
            reference_rad = reading_rad;

        delta_sum_rad += angle_difference(reading_rad, reference_rad);
        ++index;
    }
    sample.voltage_mv = (voltage_sum_mv + static_cast<int>(settings.oversampling / 2)) /
                        static_cast<int>(settings.oversampling);
    // Média circular: leituras em 359° e 1° ficam próximas de 0°, não de 180°.
    angle_rad = wrap_angle(reference_rad + delta_sum_rad / static_cast<float>(settings.oversampling));
    return ESP_OK;
}

esp_err_t AS5600_driver::read_i2c(float & angle_rad, AngleSample & sample)
{
    constexpr uint8_t status_register = 0x0B;
    // Leitura sequencial de STATUS, RAW ANGLE e ANGLE (0x0B..0x0F).
    // Usar ANGLE mantém a comparação com OUT, incluindo o mapeamento do sensor.
    uint8_t bytes[5]{};
    sample.stage = "STATUS_READ";
    esp_err_t error = i2c_master_transmit_receive(
      i2c_device, &status_register, 1, bytes, sizeof(bytes), settings.i2c_timeout_ms);

    if (error != ESP_OK)
        return error;

    sample.magnet_status = bytes[0];
    sample.stage = "MAGNET";

    // MD=0 impede aceitar o ângulo. ML/MH são avisos de qualidade, preservados em STATUS.
    if ((bytes[0] & 0x20) == 0)
        return ESP_ERR_INVALID_RESPONSE;

    const uint16_t mapped_angle = ((bytes[3] & 0x0F) << 8) | bytes[4];
    angle_rad = static_cast<float>(mapped_angle * full_turn_rad / 4096.0);
    return ESP_OK;
}

float AS5600_driver::adjust_angle(float angle_rad) const
{
    // Zero e sentido vêm de commit_settings: nenhuma divisão ou teste de modo
    // por amostra neste caminho, que roda a cada leitura e a cada referência I2C.
    return wrap_angle(direction * (angle_rad - zero_rad));
}

float AS5600_driver::filter_angle(float angle_rad, int64_t time_us)
{
    // O filtro e o wrap seguem em float; só o acumulador desembrulhado fica em
    // double, porque cresce sem limite com a roda girando e float perde
    // resolução na soma dos incrementos. São poucas operações double por
    // amostra, fora do laço crítico do filtro.
    const uint32_t period_us = is_motor ? settings.motor_period_us : settings.pendulum_period_us;
    // Coeficientes discretos usam o período nominal. Não reutilizar histórico após lacuna.
    if (filter_initialized &&
        (time_us <= last_sample.time_us || time_us - last_sample.time_us > period_us * 3 / 2))
        filter_initialized = false;

    if (!filter_initialized)
    {
        continuous_angle_rad = angle_rad;
        filter.reset();
        filter_initialized = true;
    }
    else
    {
        // As duas leituras estão em [0, 2π), então a diferença exata cabe em
        // (-2π, 2π); um ajuste de uma volta substitui remainder sem libm.
        const double difference =
          static_cast<double>(angle_rad) - static_cast<double>(previous_angle_rad);
        continuous_angle_rad += difference > M_PI                         ? difference - full_turn_rad
                                : difference < -M_PI                      ? difference + full_turn_rad
                                                                          : difference;
    }

    previous_angle_rad = angle_rad;
    return wrap_angle(filter.process(static_cast<float>(continuous_angle_rad)));
}
