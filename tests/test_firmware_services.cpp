#include <cassert>
#include <cmath>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "encoders/AS5600_driver.h"
#include "encoders/angle_math.h"
#include "storage/NVSManager.h"

static FakeDevice devices[2];
static uint8_t config_high[2]{};
static int measured_mv = 1650;
static int adc_reads = 0;
static int configuration_reads = 0;  // Transações de leitura de CONF (0x07).
static int64_t clock_us = 0;
static esp_err_t create_error = ESP_OK;
static esp_err_t init_error = ESP_OK;
static esp_err_t open_error = ESP_OK;
static esp_err_t write_error = ESP_OK;
static esp_err_t commit_error = ESP_OK;
static int closes = 0;
static int commits = 0;
static std::map<std::string, std::vector<uint8_t>> stored;
static std::map<std::string, std::vector<uint8_t>> pending;

esp_err_t i2c_new_master_bus(const i2c_master_bus_config_t * config, i2c_master_bus_handle_t * out)
{
    *out = &devices[config->i2c_port];
    return ESP_OK;
}
esp_err_t i2c_del_master_bus(i2c_master_bus_handle_t)
{
    return ESP_OK;
}
esp_err_t i2c_master_bus_add_device(i2c_master_bus_handle_t bus,
                                    const i2c_device_config_t *,
                                    i2c_master_dev_handle_t * out)
{
    if (create_error != ESP_OK)
        return create_error;
    *out = bus;
    return ESP_OK;
}
esp_err_t i2c_master_bus_rm_device(i2c_master_dev_handle_t)
{
    return ESP_OK;
}
esp_err_t i2c_master_transmit_receive(
  i2c_master_dev_handle_t device, const uint8_t * reg, size_t, uint8_t * out, size_t size, int)
{
    if (device->read_error != ESP_OK)
        return device->read_error;
    if (*reg == 0x07)
    {
        ++configuration_reads;
        assert(size == 2);
        if (device->verify_pending)
        {
            device->verify_pending = false;
            if (device->verify_error != ESP_OK)
                return device->verify_error;
        }
        out[0] = config_high[device - devices];
        out[1] = device->config;
    }
    else if (*reg == 0x0b)
    {
        assert(size == 5);
        if (device->status_error != ESP_OK)
            return device->status_error;
        ++device->angle_reads;
        if (device->angle_error != ESP_OK)
            return device->angle_error;
        out[0] = device->status;
        out[1] = 4;  // RAW ANGLE diferente de ANGLE: a comparação usa o valor mapeado.
        out[2] = 0;
        out[3] = 8;
        out[4] = 0;
    }
    else
    {
        assert(false);
    }
    return ESP_OK;
}
esp_err_t i2c_master_transmit(i2c_master_dev_handle_t device,
                              const uint8_t * data,
                              size_t size,
                              int)
{
    // Somente OUTS, PM e WD podem mudar; nunca escrever posições ou OTP.
    assert(size == 3 && data[0] == 0x07);
    assert((data[2] & ~0x33) == (device->config & ~0x33));
    assert((data[1] & ~0x20) == (config_high[device - devices] & ~0x20));
    ++device->writes;
    if (device->write_error != ESP_OK)
        return device->write_error;
    device->verify_pending = true;
    if (!device->ignore_write)
    {
        config_high[device - devices] = data[1];
        device->config = data[2];
    }
    return ESP_OK;
}
esp_err_t adc_oneshot_io_to_channel(int pin, adc_unit_t * unit, adc_channel_t * channel)
{
    *unit = ADC_UNIT_2;
    *channel = pin;
    return ESP_OK;
}
esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t,
                                     adc_channel_t,
                                     const adc_oneshot_chan_cfg_t *)
{
    return ESP_OK;
}
esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t, adc_channel_t, int * value)
{
    ++adc_reads;
    *value = measured_mv;
    return ESP_OK;
}
esp_err_t adc_cali_create_scheme_line_fitting(const adc_cali_line_fitting_config_t *,
                                              adc_cali_handle_t * out)
{
    *out = &measured_mv;
    return ESP_OK;
}
esp_err_t adc_cali_delete_scheme_line_fitting(adc_cali_handle_t)
{
    return ESP_OK;
}
esp_err_t adc_cali_raw_to_voltage(adc_cali_handle_t, int raw, int * mv)
{
    *mv = raw;
    return ESP_OK;
}
int64_t esp_timer_get_time()
{
    return clock_us += 1000;
}
int xQueuePeek(QueueHandle_t, void *, int)
{
    return 0;
}

esp_err_t nvs_flash_init()
{
    return init_error;
}
esp_err_t nvs_open(const char * ns, nvs_open_mode_t, nvs_handle_t * handle)
{
    assert(std::strcmp(ns, "pendulum") == 0);
    *handle = 1;
    return open_error;
}
esp_err_t nvs_get_blob(nvs_handle_t, const char * key, void * data, size_t * length)
{
    auto found = stored.find(key);
    if (found == stored.end())
        return ESP_ERR_NVS_NOT_FOUND;
    if (*length < found->second.size())
        return ESP_ERR_NVS_INVALID_LENGTH;
    *length = found->second.size();
    std::memcpy(data, found->second.data(), *length);
    return ESP_OK;
}
esp_err_t nvs_set_blob(nvs_handle_t, const char * key, const void * data, size_t size)
{
    if (write_error != ESP_OK)
        return write_error;
    const auto * bytes = static_cast<const uint8_t *>(data);
    pending[key] = {bytes, bytes + size};
    return ESP_OK;
}
esp_err_t nvs_commit(nvs_handle_t)
{
    ++commits;
    if (commit_error != ESP_OK)
        return commit_error;
    for (const auto & entry : pending) stored[entry.first] = entry.second;
    return ESP_OK;
}
void nvs_close(nvs_handle_t)
{
    ++closes;
    pending.clear();
}

#include "settings_loader.h"

static void test_nvs()
{
    NVSManager manager("pendulum");
    BenchSettings calibration;
    calibration.motor_min_mv = 345;
    calibration.motor_max_mv = 2930;
    calibration.pendulum_min_mv = 15;
    calibration.pendulum_max_mv = 3280;
    calibration.filter_type = FilterType::FIR;
    calibration.filter_order = 16;
    calibration.motor_supply_mv = 24000;
    calibration.motor_filter_cutoff_hz = 30;
    calibration.pendulum_filter_cutoff_hz = 12;
    assert(manager.save_blob(settings_key, &calibration, sizeof(calibration)) ==
           ESP_ERR_INVALID_STATE);
    assert(manager.init() == ESP_OK);
    size_t length = sizeof(calibration);
    BenchSettings loaded;
    assert(manager.load_blob("missing", &loaded, length) == ESP_ERR_NVS_NOT_FOUND);
    assert(closes == 1);
    assert(manager.save_blob(settings_key, &calibration, sizeof(calibration)) == ESP_OK);
    NVSManager reboot("pendulum");
    assert(reboot.init() == ESP_OK);
    assert(reboot.load_blob(settings_key, &loaded, length) == ESP_OK);
    assert(length == sizeof(calibration));
    assert(std::memcmp(&loaded, &calibration, length) == 0);
    assert(loaded.motor_supply_mv == 24000);
    assert(loaded.motor_filter_cutoff_hz == 30 && loaded.pendulum_filter_cutoff_hz == 12);
    const auto saved = stored;
    calibration.motor_min_mv = 400;
    commit_error = ESP_FAIL;
    assert(manager.save_blob(settings_key, &calibration, sizeof(calibration)) == ESP_FAIL);
    assert(stored == saved && pending.empty());
    commit_error = ESP_OK;
    const int committed_before = commits;
    write_error = ESP_FAIL;
    assert(manager.save_blob(settings_key, &calibration, sizeof(calibration)) == ESP_FAIL);
    assert(commits == committed_before && pending.empty());
    write_error = ESP_OK;
    open_error = ESP_FAIL;
    const int closed_before = closes;
    assert(manager.load_blob(settings_key, &loaded, length) == ESP_FAIL);
    assert(manager.save_blob(settings_key, &calibration, sizeof(calibration)) == ESP_FAIL);
    assert(closes == closed_before);
    open_error = ESP_OK;
    assert(manager.save_blob(settings_key, nullptr, 2) == ESP_ERR_INVALID_ARG);
    length = 1;
    assert(manager.load_blob(settings_key, &loaded, length) == ESP_ERR_NVS_INVALID_LENGTH);
    init_error = ESP_ERR_NVS_NEW_VERSION_FOUND;
    assert(reboot.init() == init_error);
    assert(reboot.save_blob(settings_key, &calibration, sizeof(calibration)) == init_error);
    assert(stored == saved);  // Falha de inicialização não apaga calibrações.
    init_error = ESP_OK;
    assert(manager.init() == ESP_OK);
}

static void assert_default_settings(const BenchSettings & settings)
{
    const BenchSettings defaults;
    assert(settings.read_mode == defaults.read_mode);
    assert(settings_values(settings) == settings_values(defaults));
    assert(settings.motor_adc_correction_mv == defaults.motor_adc_correction_mv);
    assert(settings.pendulum_adc_correction_mv == defaults.pendulum_adc_correction_mv);
}

static void test_settings_loader_and_signed_calibration()
{
    assert(std::strcmp(settings_key, "settings_v11") == 0);
    stored.clear();
    pending.clear();
    NVSManager manager("pendulum");
    assert(manager.init() == ESP_OK);
    BenchSettings calibrated{};
    calibrated.motor_min_mv = -35;
    calibrated.motor_max_mv = 3350;
    calibrated.pendulum_min_mv = 330;
    calibrated.pendulum_max_mv = 2970;
    calibrated.pendulum_zero_mdeg = 32321;
    calibrated.pendulum_reverse = 1;
    calibrated.motor_filter_cutoff_hz = 30;
    calibrated.pendulum_filter_cutoff_hz = 12;
    for (unsigned index = 0; index < calibrated.pendulum_adc_correction_mv.size(); ++index)
        calibrated.pendulum_adc_correction_mv[index] = 2 * std::min(index + 1, 31 - index);
    assert(valid_settings(calibrated));
    calibrated.motor_rate_cutoff_hz = 17;
    calibrated.pendulum_rate_cutoff_hz = 9;

    // O registro atual conserva a faixa REDUCED e a tabela ADC da haste.
    assert(manager.save_blob("settings_v11", &calibrated, sizeof(calibrated)) == ESP_OK);
    const int committed_v11 = commits;
    auto loaded = load_settings();
    assert(std::memcmp(&loaded, &calibrated, sizeof(loaded)) == 0);
    assert(commits == committed_v11);  // Boot lê; o commit exige SAVE.

    // Registros de versões anteriores são ignorados no boot; não há migração.
    stored.clear();
    auto older = calibrated;
    assert(manager.save_blob("settings_v10", &older, sizeof(older)) == ESP_OK);
    const int committed_legacy = commits;
    loaded = load_settings();
    assert_default_settings(loaded);
    assert(commits == committed_legacy);

    // Blob truncado sob a chave atual também é rejeitado.
    stored.clear();
    assert(manager.save_blob(settings_key, &calibrated,
                             offsetof(BenchSettings, filter_type)) == ESP_OK);
    const int committed_truncated = commits;
    loaded = load_settings();
    assert_default_settings(loaded);
    assert(commits == committed_truncated);

    // Blob do tamanho atual, mas fora das faixas, não substitui os defaults.
    stored.clear();
    auto invalid = calibrated;
    invalid.motor_min_mv = -501;
    assert(!valid_settings(invalid));
    assert(manager.save_blob(settings_key, &invalid, sizeof(invalid)) == ESP_OK);
    const int committed_invalid = commits;
    loaded = load_settings();
    assert_default_settings(loaded);
    assert(commits == committed_invalid);

    auto bad = calibrated;
    bad.motor_min_mv = -501;
    assert(!valid_settings(bad));
    bad = calibrated;
    bad.pendulum_max_mv = 4001;
    assert(!valid_settings(bad));
}

static void test_encoder_outputs()
{
    AS5600_driver motor, pendulum;
    BenchSettings settings;
    devices[0].config = 0xcf;  // FULL, com outros bits configurados.
    devices[1].config = 0xee;  // PWM, com outros bits configurados.
    assert(motor.init({13, 0, 23, 5}, &measured_mv, settings, true) == ESP_OK);
    assert(pendulum.init({15, 1, 19, 18}, &measured_mv, settings, false) == ESP_OK);
    assert(motor.read_angle().error == ESP_ERR_NOT_FINISHED);
    assert(pendulum.read_angle().error == ESP_ERR_NOT_FINISHED);
    // Os dois encoders ficam em OUT REDUCED (10–90% VCC) no modo analógico.
    assert(devices[0].config == 0xdc && devices[1].config == 0xdc);
    assert(adc_reads == 0);  // Espera estabilizar OUT antes de aceitar ADC.
    const auto sample = motor.read_angle();
    assert(sample.valid && std::abs(sample.angle_rad - full_turn_rad / 2) < 1e-6);
    assert(pendulum.read_angle().valid);
    assert(devices[0].writes == 1 && devices[1].writes == 1);
    devices[0].config = 0xcf;  // Simula reset isolado do AS5600.
    clock_us += 100001;        // A conferência de CONF é cacheada por 100 ms.
    assert(!motor.read_angle().valid);
    assert(motor.read_angle().valid && devices[0].config == 0xdc);
    devices[0].config = 0xcf;
    devices[0].ignore_write = true;
    clock_us += 100001;  // Nova conferência; as falhas seguintes mantêm o prazo vencido.
    assert(motor.read_angle().error == ESP_ERR_INVALID_RESPONSE);
    devices[0].ignore_write = false;
    devices[0].write_error = ESP_FAIL;
    assert(motor.read_angle().error == ESP_FAIL);
    devices[0].write_error = ESP_OK;
    devices[0].read_error = ESP_FAIL;
    const int reads_before = adc_reads;
    assert(motor.read_angle().error == ESP_FAIL && adc_reads == reads_before);
    devices[0].read_error = ESP_OK;
    assert(!motor.read_angle().valid);
    settings.motor_min_mv = 400;
    settings.motor_max_mv = 2800;
    assert(motor.prepare_settings(settings) == ESP_OK);
    motor.commit_settings(settings);
    measured_mv = 1600;
    assert(std::abs(motor.read_angle().angle_rad - full_turn_rad / 2) < 1e-6);
    auto failing = settings;
    failing.i2c_hz = 100000;
    create_error = ESP_FAIL;
    assert(motor.prepare_settings(failing) == ESP_FAIL);
    motor.cancel_settings();
    assert(motor.read_angle().valid);  // Recursos ativos sobreviveram à falha.
    create_error = ESP_OK;
    settings.read_mode = ReadMode::I2C;
    assert(motor.prepare_settings(settings) == ESP_OK);
    motor.commit_settings(settings);
    const auto i2c_sample = motor.read_angle();
    assert(i2c_sample.valid && i2c_sample.voltage_mv == -1);
    assert(i2c_sample.raw_angle_rad == i2c_sample.angle_rad);
    assert(std::abs(i2c_sample.angle_rad - full_turn_rad / 2) < 1e-6);
    assert(i2c_sample.config_register == 0xdc);  // Confere PM/WD sem alterar OUT.
    const int writes_before_i2c = devices[0].writes;
    devices[0].config = 0xcf;  // Mudança de OUT não cria SETTLING na leitura digital.
    devices[0].write_error = ESP_FAIL;
    assert(motor.read_angle().valid && devices[0].config == 0xcf);
    assert(devices[0].writes == writes_before_i2c);
    devices[0].write_error = ESP_OK;
    settings.read_mode = ReadMode::ANALOG;
    assert(motor.prepare_settings(settings) == ESP_OK);
    motor.commit_settings(settings);

    // Distingue o mesmo código de erro nas etapas que exigem ações diferentes.
    devices[0].read_error = ESP_ERR_INVALID_STATE;
    auto diagnostic_sample = motor.read_angle();
    assert(std::strcmp(diagnostic_sample.stage, "CONFIG_READ") == 0);
    assert(diagnostic_sample.config_register == -1 && diagnostic_sample.magnet_status == -1);
    devices[0].read_error = ESP_OK;
    devices[0].config = 0xcf;
    devices[0].write_error = ESP_ERR_INVALID_STATE;
    diagnostic_sample = motor.read_angle();
    assert(std::strcmp(diagnostic_sample.stage, "CONFIG_WRITE") == 0);
    assert(diagnostic_sample.config_register == 0xcf);
    devices[0].write_error = ESP_OK;
    devices[0].verify_error = ESP_ERR_INVALID_STATE;
    diagnostic_sample = motor.read_angle();
    assert(std::strcmp(diagnostic_sample.stage, "CONFIG_VERIFY") == 0);
    devices[0].verify_error = ESP_OK;
    devices[0].config = 0xcf;
    diagnostic_sample = motor.read_angle();
    assert(std::strcmp(diagnostic_sample.stage, "SETTLING") == 0);
    assert(diagnostic_sample.config_register == 0xdc);
    settings.read_mode = ReadMode::I2C;
    assert(motor.prepare_settings(settings) == ESP_OK);
    motor.commit_settings(settings);
    devices[0].status_error = ESP_ERR_INVALID_STATE;
    diagnostic_sample = motor.read_angle();
    assert(std::strcmp(diagnostic_sample.stage, "STATUS_READ") == 0);
    assert(diagnostic_sample.config_register == 0xdc && diagnostic_sample.magnet_status == -1);
    devices[0].status_error = ESP_OK;
    const int angle_reads_before = devices[0].angle_reads;
    for (const uint8_t status : {0x00, 0x10, 0x08, 0x18})
    {
        devices[0].status = status;
        diagnostic_sample = motor.read_angle();
        assert(diagnostic_sample.error == ESP_ERR_INVALID_RESPONSE);
        assert(std::strcmp(diagnostic_sample.stage, "MAGNET") == 0);
        assert(diagnostic_sample.magnet_status == status && !diagnostic_sample.valid);
    }
    for (const uint8_t status : {0x30, 0x33, 0x28, 0x38})
    {
        devices[0].status = status;
        diagnostic_sample = motor.read_angle();
        assert(diagnostic_sample.valid && diagnostic_sample.error == ESP_OK);
        assert(std::strcmp(diagnostic_sample.stage, "OK") == 0);
        assert(diagnostic_sample.magnet_status == status);
        assert(std::abs(diagnostic_sample.angle_rad - full_turn_rad / 2) < 1e-6);
    }
    assert(devices[0].angle_reads == angle_reads_before + 8);
    devices[0].status = 0x20;
    devices[0].angle_error = ESP_ERR_INVALID_STATE;
    diagnostic_sample = motor.read_angle();
    assert(std::strcmp(diagnostic_sample.stage, "STATUS_READ") == 0);
    assert(diagnostic_sample.magnet_status == -1);
    devices[0].angle_error = ESP_OK;
    devices[0].status = 0x67;  // Valor real da bancada: os bits de diagnóstico são 0x20.
    diagnostic_sample = motor.read_angle();
    assert(diagnostic_sample.valid && std::strcmp(diagnostic_sample.stage, "OK") == 0);
    assert(diagnostic_sample.magnet_status == 0x67);
}

static void test_encoder_filters()
{
    AS5600_driver motor;
    BenchSettings settings;
    settings.motor_min_mv = 400;
    settings.motor_max_mv = 2800;
    settings.oversampling = 1;
    devices[0].config = 0x10;
    assert(motor.init({13, 0, 23, 5}, &measured_mv, settings, true) == ESP_OK);
    for (const auto type : {FilterType::IIR, FilterType::FIR})
    {
        for (uint32_t order = 1;
             order <= (type == FilterType::IIR ? LowPassFilter::maximum_iir_order : 1U);
             ++order)
        {
            settings.filter_type = type;
            settings.filter_order = type == FilterType::IIR ? order : 16;
            assert(motor.prepare_settings(settings) == ESP_OK);
            motor.commit_settings(settings);
            measured_mv = 1600;
            assert(std::abs(motor.read_angle().angle_rad - full_turn_rad / 2) < 1e-6);
            measured_mv = 2100;
            const double raw_rad = (2100.0 - 400) / 2400 * full_turn_rad;
            const auto filtered = motor.read_angle();
            assert(filtered.valid);
            assert(std::abs(filtered.raw_angle_rad - raw_rad) < 1e-6);
            assert(std::abs(filtered.angle_rad - full_turn_rad / 2) <
                   std::abs(raw_rad - full_turn_rad / 2));
            // Falha e lacuna descartam o histórico, sem gerar uma rampa artificial.
            devices[0].read_error = ESP_FAIL;
            clock_us += 100001;  // Vence o cache de CONF para a falha chegar ao driver.
            assert(!motor.read_angle().valid);
            devices[0].read_error = ESP_OK;
            assert(std::abs(motor.read_angle().angle_rad - raw_rad) < 1e-6);
            measured_mv = 1000;
            clock_us += 1000000;
            assert(std::abs(motor.read_angle().angle_rad - full_turn_rad / 4) < 1e-6);
            // Filtrar perto de 0/2pi não pode atravessar o meio da volta.
            motor.commit_settings(settings);
            measured_mv = 2790;
            assert(motor.read_angle().valid);
            measured_mv = 410;
            const auto crossed = motor.read_angle();
            assert(crossed.valid && std::abs(angle_difference(crossed.angle_rad, 0.0)) < 0.1);
        }
    }
    settings.filter_order = 2;
    assert(motor.prepare_settings(settings) == ESP_ERR_INVALID_ARG);
    assert(motor.read_angle().valid);  // Rejeitar um filtro preserva a aquisição ativa.
    settings.filter_type = FilterType::IIR;
    settings.filter_order = LowPassFilter::maximum_iir_order + 1;
    assert(motor.prepare_settings(settings) == ESP_ERR_INVALID_ARG);
    assert(motor.read_angle().valid);
    settings.read_mode = ReadMode::I2C;
    settings.filter_type = FilterType::FIR;
    settings.filter_order = 16;
    assert(motor.prepare_settings(settings) == ESP_OK);
    motor.commit_settings(settings);
    assert(std::abs(motor.read_angle().angle_rad - full_turn_rad / 2) < 1e-6);
}

// O acumulador desembrulhado cresce sem limite com a roda girando: 60 s a
// ~10,5 rad/s acumulam ~628 rad. Em float, a soma dos incrementos acumulava
// ~4,3e-2 rad de erro; com o acumulador em double fica em ~7,4e-6 rad.
// O passo de 20 mV (1/120 de volta) mantém a rampa do ADC fake exata.
static void test_continuous_rotation_precision()
{
    AS5600_driver motor;
    BenchSettings settings;
    settings.motor_min_mv = 400;
    settings.motor_max_mv = 2800;
    settings.oversampling = 1;
    devices[0] = {};
    devices[0].config = 0x10;  // REDUCED, sem escrita de CONF.
    devices[0].status = 0x20;
    measured_mv = 1600;
    assert(motor.init({13, 0, 23, 5}, &measured_mv, settings, true) == ESP_OK);

    constexpr int sample_count = 12000;
    constexpr int reference_index = 1000;  // 5 s: transiente do filtro terminado.
    constexpr int voltage_step_mv = 20;
    constexpr int range_mv = 2400;  // uma volta completa em 400..2800 mV.
    float reference_angle_rad = 0.0F;
    float final_angle_rad = 0.0F;
    for (int index = 0; index < sample_count; ++index)
    {
        // Cada read_angle avança o relógio fake ~3 ms (5 ms quando atualiza a
        // referência I2C); reancorar o início da leitura mantém 5 ms de período.
        clock_us = 1000000 + static_cast<int64_t>(index) * 5000;
        measured_mv = settings.motor_min_mv + (1200 + index * voltage_step_mv) % range_mv;
        const auto sample = motor.read_angle();
        assert(sample.valid);
        if (index == reference_index)
            reference_angle_rad = sample.angle_rad;
        final_angle_rad = sample.angle_rad;
    }

    const double true_difference_rad = static_cast<double>(sample_count - 1 - reference_index) *
                                       voltage_step_mv / range_mv * full_turn_rad;
    const double measured_difference_rad =
      static_cast<double>(angle_difference(final_angle_rad, reference_angle_rad));
    const double error_rad = std::abs(std::remainder(measured_difference_rad - true_difference_rad,
                                                     full_turn_rad));
    // Medido: 4,33e-02 rad com o acumulador em float e 7,39e-06 rad com double.
    assert(error_rad < 5e-3);
}

static void test_independent_encoder_cutoffs()
{
    AS5600_driver motor, pendulum;
    BenchSettings settings;
    // Igualar períodos e faixas isola o efeito dos cortes sobre o mesmo degrau.
    settings.motor_period_us = settings.pendulum_period_us = 10000;
    settings.motor_min_mv = settings.pendulum_min_mv = 400;
    settings.motor_max_mv = settings.pendulum_max_mv = 2800;
    settings.oversampling = 1;
    devices[0] = {};
    devices[1] = {};
    devices[0].config = 0x10;
    devices[1].config = 0x10;
    assert(motor.init({13, 0, 23, 5}, &measured_mv, settings, true) == ESP_OK);
    assert(pendulum.init({15, 1, 19, 18}, &measured_mv, settings, false) == ESP_OK);
    for (const auto type : {FilterType::IIR, FilterType::FIR})
    {
        settings.filter_type = type;
        settings.filter_order = type == FilterType::IIR ? 1 : 16;
        for (const bool swapped : {false, true})
        {
            settings.motor_filter_cutoff_hz = swapped ? 10 : 20;
            settings.pendulum_filter_cutoff_hz = swapped ? 20 : 10;
            assert(motor.prepare_settings(settings) == ESP_OK);
            assert(pendulum.prepare_settings(settings) == ESP_OK);
            motor.commit_settings(settings);
            pendulum.commit_settings(settings);
            measured_mv = 1600;
            assert(motor.read_angle().valid && pendulum.read_angle().valid);
            measured_mv = 2100;
            // O FIR pode oscilar no início do degrau; compare logo após o centro da janela.
            AngleSample motor_sample, pendulum_sample;
            for (int index = 0; index < (type == FilterType::IIR ? 1 : 9); ++index)
            {
                motor_sample = motor.read_angle();
                pendulum_sample = pendulum.read_angle();
                assert(motor_sample.valid && pendulum_sample.valid);
            }
            const double motor_change = motor_sample.angle_rad - full_turn_rad / 2;
            const double pendulum_change = pendulum_sample.angle_rad - full_turn_rad / 2;
            assert(swapped ? motor_change < pendulum_change : motor_change > pendulum_change);
        }
    }
}

// A referência I2C de comparação atualiza a cada quatro amostras no modo
// analógico: a 1ª, 5ª, 9ª... Após uma amostra com referência, consome as três
// intermediárias e devolve a próxima, que lê a referência de verdade.
static AngleSample read_reference_sample(AS5600_driver & driver)
{
    for (int index = 0; index < 3; ++index)
        driver.read_angle();
    return driver.read_angle();
}

static void test_i2c_comparison()
{
    AS5600_driver motor;
    BenchSettings settings;
    settings.motor_min_mv = 400;
    settings.motor_max_mv = 2800;
    settings.oversampling = 1;
    devices[0] = {};
    devices[0].config = 0x10;
    measured_mv = 1600;
    assert(motor.init({13, 0, 23, 5}, &measured_mv, settings, true) == ESP_OK);
    const auto first = motor.read_angle();
    assert(first.valid && first.i2c_valid && first.i2c_error == ESP_OK);
    assert(first.i2c_time_us > first.time_us);
    assert(std::abs(first.i2c_angle_rad - full_turn_rad / 2) < 1e-6);
    assert(devices[0].angle_reads == 1);  // Uma transação para STATUS e ANGLE.

    // A referência I2C de comparação é atualizada na 1ª, 5ª, 9ª... amostra do
    // modo analógico. As três seguintes reaproveitam a última leitura real,
    // mantendo o timestamp original (a curva I2C do sensor anda em degraus).
    measured_mv = 2100;
    devices[0].status = 0x30;
    const auto reused = motor.read_angle();  // 2ª amostra: reaproveita a 1ª.
    assert(reused.valid && reused.i2c_valid && reused.i2c_error == ESP_OK);
    assert(reused.magnet_status == first.magnet_status);
    assert(reused.i2c_angle_rad == first.i2c_angle_rad);
    assert(reused.i2c_time_us == first.i2c_time_us);  // Timestamp original.
    for (int index = 0; index < 2; ++index)
        assert(motor.read_angle().valid);  // 3ª e 4ª: só conversão ADC.
    assert(devices[0].angle_reads == 1);

    const auto weak_magnet = motor.read_angle();  // 5ª: atualiza a referência.
    assert(weak_magnet.valid && weak_magnet.i2c_valid);
    assert(weak_magnet.i2c_error == ESP_OK && weak_magnet.magnet_status == 0x30);
    assert(weak_magnet.angle_rad != weak_magnet.raw_angle_rad);
    assert(devices[0].angle_reads == 2);

    devices[0].status = 0x10;
    const auto missing_magnet = read_reference_sample(motor);
    assert(missing_magnet.valid && !missing_magnet.i2c_valid);
    assert(missing_magnet.i2c_error == ESP_ERR_INVALID_RESPONSE);
    devices[0].status_error = ESP_FAIL;
    const auto failed_reference = read_reference_sample(motor);
    assert(failed_reference.valid && failed_reference.error == ESP_OK);
    assert(!failed_reference.i2c_valid && failed_reference.i2c_error == ESP_FAIL);
    assert(failed_reference.angle_rad != failed_reference.raw_angle_rad);
    devices[0].status_error = ESP_OK;
    devices[0].status = 0x20;
    measured_mv = 4095;
    const auto saturated = read_reference_sample(motor);
    assert(!saturated.valid && saturated.i2c_valid);
    assert(std::strcmp(saturated.stage, "ADC_SATURATED") == 0);
    measured_mv = 3000;
    const auto outside_range = read_reference_sample(motor);
    assert(!outside_range.valid && outside_range.i2c_valid);
    assert(outside_range.voltage_mv == 3000);
    assert(std::strcmp(outside_range.stage, "ADC_RANGE") == 0);

    settings.motor_zero_mdeg = 90000;
    settings.motor_reverse = 1;
    assert(motor.prepare_settings(settings) == ESP_OK);
    motor.commit_settings(settings);
    measured_mv = 1600;
    const auto adjusted = motor.read_angle();
    assert(adjusted.valid && adjusted.i2c_valid);
    assert(std::abs(adjusted.angle_rad - 3 * full_turn_rad / 4) < 1e-6);
    assert(adjusted.angle_rad == adjusted.i2c_angle_rad);

    settings.read_mode = ReadMode::I2C;
    assert(motor.prepare_settings(settings) == ESP_OK);
    motor.commit_settings(settings);
    const int reads_before = devices[0].angle_reads;
    const auto digital = motor.read_angle();
    assert(digital.valid && digital.i2c_valid);
    assert(digital.i2c_time_us == digital.time_us && digital.i2c_angle_rad == digital.angle_rad);
    assert(devices[0].angle_reads == reads_before + 1);
}

static void test_analog_acquisition_cost()
{
    // O modo analógico deve pagar no máximo uma transação I2C por amostra, e
    // não duas: a conferência de CONF vale 100 ms e a referência de comparação
    // atualiza a cada quatro amostras. Sem os caches, essas 8 amostras
    // custariam 16 transações I2C (8 de CONF + 8 de referência).
    AS5600_driver motor;
    BenchSettings settings;
    settings.motor_min_mv = 400;
    settings.motor_max_mv = 2800;
    settings.oversampling = 1;
    devices[0] = {};
    devices[0].config = 0x10;  // REDUCED, sem watchdog: a conferência não escreve.
    devices[0].status = 0x20;
    measured_mv = 1600;
    assert(motor.init({13, 0, 23, 5}, &measured_mv, settings, true) == ESP_OK);
    const int reads_before = devices[0].angle_reads;
    const int configurations_before = configuration_reads;

    for (int index = 0; index < 8; ++index)
        assert(motor.read_angle().valid);
    // Amostras 1 e 5 atualizam a referência; a conferência de CONF ocorre uma
    // vez e vale até o prazo de 100 ms.
    assert(devices[0].angle_reads == reads_before + 2);
    assert(configuration_reads == configurations_before + 1);
    assert(devices[0].writes == 0);

    // Vencido o prazo, a conferência volta a acontecer e o ciclo de referência
    // continua a cada quatro amostras.
    clock_us += 100001;
    for (int index = 0; index < 8; ++index)
        assert(motor.read_angle().valid);
    assert(devices[0].angle_reads == reads_before + 4);
    assert(configuration_reads == configurations_before + 2);
    assert(devices[0].writes == 0);
}

static void test_adc_curve()
{
    devices[0] = {};
    devices[0].config = 0x10;
    AS5600_driver motor;
    BenchSettings settings;
    settings.motor_min_mv = 400;
    settings.motor_max_mv = 2800;
    for (unsigned index = 0; index < 31; ++index)
        settings.motor_adc_correction_mv[index] = 2 * std::min(index + 1, 31 - index);
    assert(valid_settings(settings));
    assert(motor.init({13, 0, 23, 5}, &measured_mv, settings, true) == ESP_OK);
    for (unsigned index = 0; index <= 32; ++index)
    {
        measured_mv = 400 + 75 * index + 2 * std::min(index, 32 - index);
        auto reading = motor.read_angle();
        assert(reading.valid);
        assert(std::abs(angle_difference(reading.raw_angle_rad,
                                        wrap_angle(index * full_turn_rad / 32))) < 1e-6);
    }
    settings.motor_adc_correction_mv[0] = -120;
    assert(!valid_settings(settings));  // Tabela que inverte uma faixa é rejeitada.
}

static void test_reduced_output_range()
{
    // A haste em OUT REDUCED (10–90% VCC) reproduz a volta inteira em
    // 330..2970 mV. A tensão nominal fica abaixo do fundo de escala do ADC de
    // 12 dB (~3,1 V), então raw 4095 só aparece com saturação real e é descartado.
    AS5600_driver motor, pendulum;
    BenchSettings settings;
    devices[0] = {};
    devices[1] = {};
    devices[0].config = 0xcf;  // FULL antes da configuração do driver.
    devices[1].config = 0xee;  // PWM antes da configuração do driver.
    assert(motor.init({13, 0, 23, 5}, &measured_mv, settings, true) == ESP_OK);
    assert(pendulum.init({15, 1, 19, 18}, &measured_mv, settings, false) == ESP_OK);
    assert(settings.pendulum_min_mv == 330 && settings.pendulum_max_mv == 2970);
    assert(motor.read_angle().error == ESP_ERR_NOT_FINISHED);
    assert(pendulum.read_angle().error == ESP_ERR_NOT_FINISHED);
    assert(devices[0].config == 0xdc && devices[1].config == 0xdc);  // REDUCED

    settings.oversampling = 1;
    assert(motor.prepare_settings(settings) == ESP_OK);
    motor.commit_settings(settings);
    measured_mv = (settings.pendulum_min_mv + settings.pendulum_max_mv) / 2;
    auto sample = motor.read_angle();
    assert(sample.valid);
    assert(std::abs(sample.angle_rad - full_turn_rad / 2) < 1e-6);

    // Extremos nominais da faixa: 330 mV = 0° e 2970 mV = 0° (uma volta).
    motor.commit_settings(settings);
    measured_mv = settings.pendulum_min_mv;
    sample = motor.read_angle();
    assert(sample.valid && std::abs(angle_difference(sample.raw_angle_rad, 0.0)) < 1e-6);
    motor.commit_settings(settings);
    measured_mv = settings.pendulum_max_mv;
    sample = motor.read_angle();
    assert(sample.valid && std::abs(angle_difference(sample.raw_angle_rad, 0.0)) < 1e-6);

    // Com 12 dB, 3100 mV correspondem ao fundo de escala (~raw 4095).
    const int nominal_raw = settings.pendulum_max_mv * 4095 / 3100;
    assert(nominal_raw < 4095);

    // Acima da faixa REDUCED a leitura falha por faixa, sem confundir com saturação.
    motor.commit_settings(settings);
    measured_mv = 3300;
    sample = motor.read_angle();
    assert(!sample.valid && std::strcmp(sample.stage, "ADC_RANGE") == 0);
    measured_mv = 4095;
    sample = motor.read_angle();
    assert(!sample.valid && std::strcmp(sample.stage, "ADC_SATURATED") == 0);

    // No modo I2C, OUT não é reconfigurado: a faixa analógica não é usada.
    devices[0].status = 0x20;
    devices[0].config = 0x20;  // FULL montado manualmente.
    settings.read_mode = ReadMode::I2C;
    assert(motor.prepare_settings(settings) == ESP_OK);
    motor.commit_settings(settings);
    sample = motor.read_angle();
    assert(sample.valid && devices[0].config == 0x20);
    devices[0].config = 0x10;
    devices[0].status = 0;
}

int main()
{
    test_nvs();
    test_settings_loader_and_signed_calibration();
    test_encoder_outputs();
    test_encoder_filters();
    test_continuous_rotation_precision();
    test_independent_encoder_cutoffs();
    test_i2c_comparison();
    test_analog_acquisition_cost();
    test_adc_curve();
    test_reduced_output_range();
}
