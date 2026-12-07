#include <cassert>
#include <cmath>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "config/bench_settings.h"
#include "encoders/AS5600_driver.h"
#include "encoders/acquisition_schedule.h"
#include "encoders/angle_math.h"
#include "storage/NVSManager.h"
#include "storage/firmware_storage.h"

static FakeDevice devices[2];
static uint8_t config_high[2]{};
static int measured_mv = 1650;
static int adc_reads = 0;
static int configuration_reads = 0;  // Transações de leitura de CONF (0x07).
static int bus_resets = 0;           // i2c_master_bus_reset após falhas seguidas.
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
esp_err_t i2c_master_bus_reset(i2c_master_bus_handle_t)
{
    ++bus_resets;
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
    assert(manager.save_blob(firmware_settings_key, &calibration, sizeof(calibration)) ==
           ESP_ERR_INVALID_STATE);
    assert(manager.init() == ESP_OK);
    size_t length = sizeof(calibration);
    BenchSettings loaded;
    assert(manager.load_blob("missing", &loaded, length) == ESP_ERR_NVS_NOT_FOUND);
    assert(closes == 1);
    assert(manager.save_blob(firmware_settings_key, &calibration, sizeof(calibration)) == ESP_OK);
    NVSManager reboot("pendulum");
    assert(reboot.init() == ESP_OK);
    assert(reboot.load_blob(firmware_settings_key, &loaded, length) == ESP_OK);
    assert(length == sizeof(calibration));
    assert(std::memcmp(&loaded, &calibration, length) == 0);
    assert(loaded.motor_supply_mv == 24000);
    assert(loaded.motor_filter_cutoff_hz == 30 && loaded.pendulum_filter_cutoff_hz == 12);
    const auto saved = stored;
    calibration.motor_min_mv = 400;
    commit_error = ESP_FAIL;
    assert(manager.save_blob(firmware_settings_key, &calibration, sizeof(calibration)) == ESP_FAIL);
    assert(stored == saved && pending.empty());
    commit_error = ESP_OK;
    const int committed_before = commits;
    write_error = ESP_FAIL;
    assert(manager.save_blob(firmware_settings_key, &calibration, sizeof(calibration)) == ESP_FAIL);
    assert(commits == committed_before && pending.empty());
    write_error = ESP_OK;
    open_error = ESP_FAIL;
    const int closed_before = closes;
    assert(manager.load_blob(firmware_settings_key, &loaded, length) == ESP_FAIL);
    assert(manager.save_blob(firmware_settings_key, &calibration, sizeof(calibration)) == ESP_FAIL);
    assert(closes == closed_before);
    open_error = ESP_OK;
    assert(manager.save_blob(firmware_settings_key, nullptr, 2) == ESP_ERR_INVALID_ARG);
    length = 1;
    assert(manager.load_blob(firmware_settings_key, &loaded, length) == ESP_ERR_NVS_INVALID_LENGTH);
    init_error = ESP_ERR_NVS_NEW_VERSION_FOUND;
    assert(reboot.init() == init_error);
    assert(reboot.save_blob(firmware_settings_key, &calibration, sizeof(calibration)) ==
           init_error);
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
    assert(std::strcmp(firmware_settings_key, "settings") == 0);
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
    assert(manager.save_blob("settings", &calibrated, sizeof(calibrated)) == ESP_OK);
    const BalanceCalibration analog_balance{1, 40, 120};
    const BalanceCalibration i2c_balance{1, 41, -300};
    const MotorAlignment alignment{1, 123, 456, 7, 0.25F, 1.0F};
    assert(manager.save_blob("balance_adc", &analog_balance, sizeof(analog_balance)) == ESP_OK);
    assert(manager.save_blob("balance_i2c", &i2c_balance, sizeof(i2c_balance)) == ESP_OK);
    assert(manager.save_blob("motor_align", &alignment, sizeof(alignment)) == ESP_OK);
    const int committed = commits;
    FirmwareStorage storage;
    const auto initial = storage.load();
    auto loaded = initial.settings;
    assert(std::memcmp(&loaded, &calibrated, sizeof(loaded)) == 0);
    assert(initial.balance[0].reference_mdeg == analog_balance.reference_mdeg);
    assert(initial.balance[1].reference_mdeg == i2c_balance.reference_mdeg);
    assert(std::memcmp(&initial.alignment, &alignment, sizeof(alignment)) == 0);
    assert(commits == committed);  // Boot lê; o commit exige SAVE.

    // Chaves de outros formatos são ignoradas no boot; não há migração.
    stored.clear();
    auto older = calibrated;
    assert(manager.save_blob("settings_v10", &older, sizeof(older)) == ESP_OK);
    const int committed_legacy = commits;
    loaded = storage.load().settings;
    assert_default_settings(loaded);
    assert(commits == committed_legacy);

    // Blob truncado sob a chave atual também é rejeitado.
    stored.clear();
    assert(manager.save_blob(
             firmware_settings_key, &calibrated, offsetof(BenchSettings, filter_type)) == ESP_OK);
    const int committed_truncated = commits;
    loaded = storage.load().settings;
    assert_default_settings(loaded);
    assert(commits == committed_truncated);

    // Blob do tamanho atual, mas fora das faixas, não substitui os defaults.
    stored.clear();
    auto invalid = calibrated;
    invalid.motor_min_mv = -501;
    assert(!valid_settings(invalid));
    assert(manager.save_blob(firmware_settings_key, &invalid, sizeof(invalid)) == ESP_OK);
    const int committed_invalid = commits;
    loaded = storage.load().settings;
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
    assert(motor.init({13, 0, 23, 5}, &measured_mv, motor_encoder_settings(settings)) == ESP_OK);
    assert(pendulum.init({15, 1, 19, 18}, &measured_mv, pendulum_encoder_settings(settings)) ==
           ESP_OK);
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
    const auto write_failed = motor.read_angle();
    assert(write_failed.valid && write_failed.error == ESP_OK);  // falha transitória
    devices[0].write_error = ESP_OK;
    devices[0].read_error = ESP_FAIL;
    const int reads_before = adc_reads;
    const auto transient = motor.read_angle();
    assert(transient.valid && transient.error == ESP_OK);  // CONF é diagnóstico
    assert(adc_reads > reads_before);                      // ADC continua sendo lido
    // A referência de comparação é independente do ADC: a falha de CONF não
    // apaga a última leitura I2C válida guardada para a curva verde.
    assert(transient.i2c_valid);
    devices[0].read_error = ESP_OK;
    assert(motor.read_angle().valid);  // checagem de CONF foi reagendada
    clock_us += 100001;                // vence o novo prazo: reescreve e descarta o settle
    assert(!motor.read_angle().valid);
    assert(motor.read_angle().valid && devices[0].config == 0xdc);
    settings.motor_min_mv = 400;
    settings.motor_max_mv = 2800;
    assert(motor.prepare_settings(motor_encoder_settings(settings)) == ESP_OK);
    motor.commit_settings(motor_encoder_settings(settings));
    measured_mv = 1600;
    assert(std::abs(motor.read_angle().angle_rad - full_turn_rad / 2) < 1e-6);
    auto failing = settings;
    failing.i2c_hz = 100000;
    create_error = ESP_FAIL;
    assert(motor.prepare_settings(motor_encoder_settings(failing)) == ESP_FAIL);
    motor.cancel_settings();
    assert(motor.read_angle().valid);  // Recursos ativos sobreviveram à falha.
    create_error = ESP_OK;
    settings.read_mode = ReadMode::I2C;
    assert(motor.prepare_settings(motor_encoder_settings(settings)) == ESP_OK);
    motor.commit_settings(motor_encoder_settings(settings));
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
    assert(motor.prepare_settings(motor_encoder_settings(settings)) == ESP_OK);
    motor.commit_settings(motor_encoder_settings(settings));

    // Falhas transitórias de CONF não invalidam a amostra; a checagem reagenda.
    devices[0].read_error = ESP_ERR_INVALID_STATE;
    auto diagnostic_sample = motor.read_angle();
    assert(diagnostic_sample.valid && diagnostic_sample.error == ESP_OK);
    assert(diagnostic_sample.config_register == -1 && diagnostic_sample.magnet_status == -1);
    devices[0].read_error = ESP_OK;
    devices[0].config = 0xcf;
    devices[0].write_error = ESP_ERR_INVALID_STATE;
    diagnostic_sample = motor.read_angle();
    assert(diagnostic_sample.valid && diagnostic_sample.error == ESP_OK);
    devices[0].write_error = ESP_OK;
    devices[0].verify_error = ESP_ERR_INVALID_STATE;
    diagnostic_sample = motor.read_angle();
    assert(diagnostic_sample.valid && diagnostic_sample.error == ESP_OK);
    devices[0].verify_error = ESP_OK;
    devices[0].config = 0xcf;
    clock_us += 100001;  // vence o prazo reagendado: grava CONF e descarta o settle
    diagnostic_sample = motor.read_angle();
    assert(std::strcmp(diagnostic_sample.stage, "SETTLING") == 0);
    assert(diagnostic_sample.config_register == 0xdc);
    settings.read_mode = ReadMode::I2C;
    assert(motor.prepare_settings(motor_encoder_settings(settings)) == ESP_OK);
    motor.commit_settings(motor_encoder_settings(settings));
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

// Confere a projeção por canal em bench_settings (campos e fases de
// manutenção de motor e haste).
static void test_encoder_settings_projection()
{
    BenchSettings settings;
    settings.motor_period_us = 1111;
    settings.pendulum_period_us = 2222;
    settings.motor_filter_cutoff_hz = 7;
    settings.pendulum_filter_cutoff_hz = 9;
    settings.motor_min_mv = 111;
    settings.motor_max_mv = 2111;
    settings.pendulum_min_mv = 222;
    settings.pendulum_max_mv = 2222;
    settings.motor_zero_mdeg = 11111;
    settings.pendulum_zero_mdeg = 22222;
    settings.motor_reverse = 1;
    settings.pendulum_reverse = 0;
    settings.motor_adc_correction_mv[3] = 7;
    settings.pendulum_adc_correction_mv[4] = -9;

    const EncoderSettings motor = motor_encoder_settings(settings);
    const EncoderSettings pendulum = pendulum_encoder_settings(settings);
    assert(motor.period_us == settings.motor_period_us);
    assert(pendulum.period_us == settings.pendulum_period_us);
    assert(motor.filter_cutoff_hz == settings.motor_filter_cutoff_hz);
    assert(pendulum.filter_cutoff_hz == settings.pendulum_filter_cutoff_hz);
    assert(motor.min_mv == settings.motor_min_mv && motor.max_mv == settings.motor_max_mv);
    assert(pendulum.min_mv == settings.pendulum_min_mv);
    assert(pendulum.max_mv == settings.pendulum_max_mv);
    assert(motor.zero_mdeg == settings.motor_zero_mdeg);
    assert(pendulum.zero_mdeg == settings.pendulum_zero_mdeg);
    assert(motor.reverse && !pendulum.reverse);
    assert(motor.adc_correction_mv == settings.motor_adc_correction_mv);
    assert(pendulum.adc_correction_mv == settings.pendulum_adc_correction_mv);
    assert(motor.schedule.reference_phase_us == 25000);
    assert(pendulum.schedule.reference_phase_us == 75000);
    assert(motor.schedule.config_phase_us == 0);
    assert(pendulum.schedule.config_phase_us == 50000);
    assert(!motor.schedule.stagger_reference && pendulum.schedule.stagger_reference);
}

static void test_encoder_filters()
{
    AS5600_driver motor;
    BenchSettings settings;
    settings.motor_min_mv = 400;
    settings.motor_max_mv = 2800;
    settings.oversampling = 1;
    devices[0].config = 0x10;
    assert(motor.init({13, 0, 23, 5}, &measured_mv, motor_encoder_settings(settings)) == ESP_OK);
    for (const auto type : {FilterType::IIR, FilterType::FIR})
    {
        for (uint32_t order = 1;
             order <= (type == FilterType::IIR ? LowPassFilter::maximum_iir_order : 1U);
             ++order)
        {
            settings.filter_type = type;
            settings.filter_order = type == FilterType::IIR ? order : 16;
            assert(motor.prepare_settings(motor_encoder_settings(settings)) == ESP_OK);
            motor.commit_settings(motor_encoder_settings(settings));
            measured_mv = 1600;
            assert(std::abs(motor.read_angle().angle_rad - full_turn_rad / 2) < 1e-6);
            measured_mv = 2100;
            const double raw_rad = (2100.0 - 400) / 2400 * full_turn_rad;
            const auto filtered = motor.read_angle();
            assert(filtered.valid);
            assert(std::abs(filtered.raw_angle_rad - raw_rad) < 1e-6);
            assert(std::abs(filtered.angle_rad - full_turn_rad / 2) <
                   std::abs(raw_rad - full_turn_rad / 2));
            // Falha de CONF não invalida o ADC, mas reinicia o histórico do filtro.
            devices[0].read_error = ESP_FAIL;
            clock_us += 100001;  // Vence o cache de CONF para a falha chegar ao driver.
            const auto failed_conf = motor.read_angle();
            assert(failed_conf.valid && failed_conf.error == ESP_OK);
            assert(std::abs(failed_conf.angle_rad - raw_rad) < 1e-6);
            devices[0].read_error = ESP_OK;
            assert(std::abs(motor.read_angle().angle_rad - raw_rad) < 1e-6);
            measured_mv = 1000;
            clock_us += 1000000;
            assert(std::abs(motor.read_angle().angle_rad - full_turn_rad / 4) < 1e-6);
            // Filtrar perto de 0/2pi não pode atravessar o meio da volta.
            motor.commit_settings(motor_encoder_settings(settings));
            measured_mv = 2790;
            assert(motor.read_angle().valid);
            measured_mv = 410;
            const auto crossed = motor.read_angle();
            assert(crossed.valid && std::abs(angle_difference(crossed.angle_rad, 0.0)) < 0.1);
        }
    }
    settings.filter_order = 2;
    assert(motor.prepare_settings(motor_encoder_settings(settings)) == ESP_ERR_INVALID_ARG);
    assert(motor.read_angle().valid);  // Rejeitar um filtro preserva a aquisição ativa.
    settings.filter_type = FilterType::IIR;
    settings.filter_order = LowPassFilter::maximum_iir_order + 1;
    assert(motor.prepare_settings(motor_encoder_settings(settings)) == ESP_ERR_INVALID_ARG);
    assert(motor.read_angle().valid);
    settings.read_mode = ReadMode::I2C;
    settings.filter_type = FilterType::FIR;
    settings.filter_order = 16;
    assert(motor.prepare_settings(motor_encoder_settings(settings)) == ESP_OK);
    motor.commit_settings(motor_encoder_settings(settings));
    assert(std::abs(motor.read_angle().angle_rad - full_turn_rad / 2) < 1e-6);
}

// O acumulador desembrulhado cresce sem limite com a roda girando: 60 s a
// ~10,5 rad/s acumulam ~628 rad. O acumulador em double preserva a precisão
// angular ao longo de muitas voltas (erro residual na casa de microrradianos).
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
    assert(motor.init({13, 0, 23, 5}, &measured_mv, motor_encoder_settings(settings)) == ESP_OK);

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
    const double error_rad =
      std::abs(std::remainder(measured_difference_rad - true_difference_rad, full_turn_rad));
    // O erro residual esperado em double fica bem abaixo de 5e-3 rad (~7,4e-6 rad).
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
    assert(motor.init({13, 0, 23, 5}, &measured_mv, motor_encoder_settings(settings)) == ESP_OK);
    assert(pendulum.init({15, 1, 19, 18}, &measured_mv, pendulum_encoder_settings(settings)) ==
           ESP_OK);
    for (const auto type : {FilterType::IIR, FilterType::FIR})
    {
        settings.filter_type = type;
        settings.filter_order = type == FilterType::IIR ? 1 : 16;
        for (const bool swapped : {false, true})
        {
            settings.motor_filter_cutoff_hz = swapped ? 10 : 20;
            settings.pendulum_filter_cutoff_hz = swapped ? 20 : 10;
            assert(motor.prepare_settings(motor_encoder_settings(settings)) == ESP_OK);
            assert(pendulum.prepare_settings(pendulum_encoder_settings(settings)) == ESP_OK);
            motor.commit_settings(motor_encoder_settings(settings));
            pendulum.commit_settings(pendulum_encoder_settings(settings));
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

// No modo analógico com período >= 2 ms, a referência I2C de comparação
// atualiza no passe a cada quatro amostras (fora da conferência de CONF);
// abaixo de 2 ms, segue a grade de 100 ms em service_reference(). Este auxiliar
// consome as três intermediárias e devolve a amostra que lê a referência.
static AngleSample read_reference_sample(AS5600_driver & driver)
{
    for (int index = 0; index < 3; ++index) driver.read_angle();
    return driver.read_angle();
}

static void test_i2c_comparison()
{
    // Relógio determinístico: a grade das conferências de CONF é absoluta.
    clock_us = 0;
    AS5600_driver motor;
    BenchSettings settings;
    settings.motor_min_mv = 400;
    settings.motor_max_mv = 2800;
    settings.oversampling = 1;
    devices[0] = {};
    devices[0].config = 0x10;
    measured_mv = 1600;
    assert(motor.init({13, 0, 23, 5}, &measured_mv, motor_encoder_settings(settings)) == ESP_OK);

    // A primeira amostra depois de aplicar ajustes confere CONF_H/L e pula a
    // referência I2C de comparação: somar as duas transações (~720 us) no mesmo
    // passe encostaria na guarda de 1,5 período do filtro angular em 2 ms.
    const int configurations_before = configuration_reads;
    const auto first = motor.read_angle();
    assert(first.valid && first.error == ESP_OK);
    assert(!first.i2c_valid);
    assert(configuration_reads == configurations_before + 1);
    assert(devices[0].angle_reads == 0);

    // A cadência da referência continua a cada quatro amostras: a 1ª atualização
    // real cai na 5ª amostra. As quatro primeiras não têm referência.
    for (int index = 0; index < 3; ++index)
    {
        const auto reused = motor.read_angle();
        assert(reused.valid && !reused.i2c_valid);
    }
    assert(devices[0].angle_reads == 0);

    measured_mv = 2100;
    devices[0].status = 0x30;
    const auto reference = motor.read_angle();  // 5ª amostra: lê a referência.
    assert(reference.valid && reference.i2c_valid && reference.i2c_error == ESP_OK);
    assert(reference.i2c_time_us > reference.time_us);
    assert(std::abs(reference.i2c_angle_rad - full_turn_rad / 2) < 1e-6);
    assert(reference.magnet_status == 0x30);
    assert(reference.angle_rad != reference.raw_angle_rad);
    assert(devices[0].angle_reads == 1);  // Uma transação para STATUS e ANGLE.

    // Depois de uma referência, três amostras reaproveitam os campos e o
    // timestamp original (a curva I2C do sensor anda em degraus); a 4ª seguinte
    // lê a referência de novo.
    devices[0].status = 0x10;
    for (int index = 0; index < 3; ++index)
    {
        const auto reused = motor.read_angle();
        assert(reused.valid && reused.i2c_valid && reused.i2c_error == ESP_OK);
        assert(reused.i2c_angle_rad == reference.i2c_angle_rad);
        assert(reused.i2c_time_us == reference.i2c_time_us);
    }
    assert(devices[0].angle_reads == 1);

    // Coloca o relógio no meio da janela para a conferência de CONF não vencer
    // no meio de um ciclo de referência (a grade é de 100 ms).
    clock_us = (clock_us / 100000 + 1) * 100000 + 50000;
    assert(motor.read_angle().valid);  // Consome a conferência vencida da janela.
    const auto missing_magnet = read_reference_sample(motor);
    assert(missing_magnet.valid && !missing_magnet.i2c_valid);
    assert(missing_magnet.i2c_error == ESP_ERR_INVALID_RESPONSE);
    devices[0].status_error = ESP_FAIL;
    clock_us = (clock_us / 100000 + 1) * 100000 + 50000;
    const auto failed_reference = read_reference_sample(motor);
    assert(failed_reference.valid && failed_reference.error == ESP_OK);
    assert(!failed_reference.i2c_valid && failed_reference.i2c_error == ESP_FAIL);
    devices[0].status_error = ESP_OK;
    devices[0].status = 0x20;
    measured_mv = 4095;
    clock_us = (clock_us / 100000 + 1) * 100000 + 50000;
    const auto saturated = read_reference_sample(motor);
    assert(!saturated.valid && saturated.i2c_valid);
    assert(std::strcmp(saturated.stage, "ADC_SATURATED") == 0);
    measured_mv = 3000;
    clock_us = (clock_us / 100000 + 1) * 100000 + 50000;
    const auto outside_range = read_reference_sample(motor);
    assert(!outside_range.valid && outside_range.i2c_valid);
    assert(outside_range.voltage_mv == 3000);
    assert(std::strcmp(outside_range.stage, "ADC_RANGE") == 0);

    settings.motor_zero_mdeg = 90000;
    settings.motor_reverse = 1;
    assert(motor.prepare_settings(motor_encoder_settings(settings)) == ESP_OK);
    measured_mv = 1600;
    clock_us = (clock_us / 100000 + 1) * 100000 + 50000;
    motor.commit_settings(motor_encoder_settings(settings));
    // Depois de aplicar ajustes a 1ª amostra confere CONF e não lê a
    // referência; o helper devolve a amostra que já traz a referência.
    assert(motor.read_angle().valid);
    const auto adjusted = read_reference_sample(motor);
    assert(adjusted.valid && adjusted.i2c_valid);
    assert(std::abs(adjusted.i2c_angle_rad - 3 * full_turn_rad / 4) < 1e-6);
    assert(std::abs(adjusted.raw_angle_rad - adjusted.i2c_angle_rad) < 1e-6);

    settings.read_mode = ReadMode::I2C;
    assert(motor.prepare_settings(motor_encoder_settings(settings)) == ESP_OK);
    motor.commit_settings(motor_encoder_settings(settings));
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
    // Relógio determinístico: a grade das conferências de CONF é absoluta.
    clock_us = 0;
    AS5600_driver motor;
    BenchSettings settings;
    settings.motor_min_mv = 400;
    settings.motor_max_mv = 2800;
    settings.oversampling = 1;
    devices[0] = {};
    devices[0].config = 0x10;  // REDUCED, sem watchdog: a conferência não escreve.
    devices[0].status = 0x20;
    measured_mv = 1600;
    assert(motor.init({13, 0, 23, 5}, &measured_mv, motor_encoder_settings(settings)) == ESP_OK);
    const int reads_before = devices[0].angle_reads;
    const int configurations_before = configuration_reads;

    for (int index = 0; index < 8; ++index) assert(motor.read_angle().valid);
    // A 1ª amostra confere CONF e pula a referência; a referência seguinte cai
    // na 5ª amostra. Uma transação de cada tipo por janela de 8 amostras.
    assert(devices[0].angle_reads == reads_before + 1);
    assert(configuration_reads == configurations_before + 1);
    assert(devices[0].writes == 0);

    // Vencido o prazo, a conferência volta a acontecer e o ciclo de referência
    // continua a cada quatro amostras.
    clock_us += 100001;
    for (int index = 0; index < 8; ++index) assert(motor.read_angle().valid);
    assert(devices[0].angle_reads == reads_before + 2);
    assert(configuration_reads == configurations_before + 2);
    assert(devices[0].writes == 0);
}

static void test_config_checks_are_staggered()
{
    // As conferências de CONF dos dois encoders não podem cair no mesmo passe:
    // em 2 ms, as duas transações (~660 us) somadas a uma referência I2C
    // encostariam na guarda de 1,5 período do filtro angular. O motor confere na
    // grade de 100 ms; a haste, 50 ms depois.
    AS5600_driver motor, pendulum;
    BenchSettings settings;
    settings.motor_min_mv = settings.pendulum_min_mv = 400;
    settings.motor_max_mv = settings.pendulum_max_mv = 2800;
    settings.oversampling = 1;
    devices[0] = {};
    devices[1] = {};
    devices[0].config = 0x10;
    devices[1].config = 0x10;
    measured_mv = 1600;
    assert(motor.init({13, 0, 23, 5}, &measured_mv, motor_encoder_settings(settings)) == ESP_OK);
    assert(pendulum.init({15, 1, 19, 18}, &measured_mv, pendulum_encoder_settings(settings)) ==
           ESP_OK);
    // Primeira leitura: os dois conferem CONF (necessário para configurar OUT
    // REDUCED) e nenhum lê a referência I2C.
    const int configurations_before = configuration_reads;
    const auto motor_first = motor.read_angle();
    const auto pendulum_first = pendulum.read_angle();
    assert(motor_first.valid && pendulum_first.valid);
    assert(!motor_first.i2c_valid && !pendulum_first.i2c_valid);
    assert(configuration_reads == configurations_before + 2);

    // Daqui em diante vale a fase: em cada leitura do par, no máximo um dos
    // encoders confere CONF.
    int motor_checks = 0;
    int pendulum_checks = 0;
    for (int index = 0; index < 40; ++index)
    {
        const int before_motor = configuration_reads;
        assert(motor.read_angle().valid);
        const int after_motor = configuration_reads;
        assert(pendulum.read_angle().valid);
        const int after_both = configuration_reads;
        motor_checks += after_motor - before_motor;
        pendulum_checks += after_both - after_motor;
        assert((after_motor - before_motor) + (after_both - after_motor) <= 1);
    }
    assert(motor_checks >= 2 && pendulum_checks >= 2);
}

static void test_fast_acquisition_reads_the_reference_outside_the_pass()
{
    // Abaixo de 2 ms por encoder (mais de 500 Hz) a referência I2C de
    // comparação sai do passe: a transação de ~390 us encostaria na guarda de
    // 1,5 período do filtro angular. A task de aquisição a lê em
    // service_reference(), só quando a folga até o próximo prazo comporta a
    // transação, e as amostras seguintes levam o resultado em cache (10 Hz).
    AS5600_driver motor;
    BenchSettings settings;
    settings.motor_min_mv = 400;
    settings.motor_max_mv = 2800;
    settings.oversampling = 1;
    settings.motor_period_us = 1000;
    devices[0] = {};
    devices[0].config = 0x10;
    devices[0].status = 0x30;
    measured_mv = 1600;
    clock_us = 0;
    assert(motor.init({13, 0, 23, 5}, &measured_mv, motor_encoder_settings(settings)) == ESP_OK);
    const int reads_fast = devices[0].angle_reads;
    const int configs_fast = configuration_reads;
    for (int index = 0; index < 8; ++index)
    {
        const auto sample = motor.read_angle();
        assert(sample.valid);
        assert(!sample.i2c_valid);  // Nada lido no passe de 1 kHz.
        assert(sample.i2c_time_us == 0);
    }
    assert(devices[0].angle_reads == reads_fast);
    assert(configuration_reads == configs_fast);  // Conferência fora do passe.
    motor.service_config();
    assert(configuration_reads == configs_fast + 1);

    // Sem folga para a transação (~500 us a 400 kHz), o serviço adia.
    int64_t now_us = clock_us;
    assert(!motor.service_reference(now_us, now_us + 400));
    assert(devices[0].angle_reads == reads_fast);

    // Com folga, lê uma vez e a amostra seguinte já recebe a referência.
    assert(motor.service_reference(now_us, now_us + 1000));
    assert(devices[0].angle_reads == reads_fast + 1);
    const auto cached = motor.read_angle();
    assert(cached.valid && cached.i2c_valid && cached.i2c_error == ESP_OK);
    assert(cached.i2c_time_us > 0);
    assert(std::abs(cached.i2c_angle_rad - full_turn_rad / 2) < 1e-6);

    // A grade de 100 ms impede ler de novo logo no passe seguinte.
    now_us = clock_us;
    assert(!motor.service_reference(now_us, now_us + 1000));
    assert(devices[0].angle_reads == reads_fast + 1);

    // Uma falha na referência só invalida a curva verde; o ADC continua válido.
    devices[0].status_error = ESP_FAIL;
    clock_us += 100001;
    now_us = clock_us;
    assert(motor.service_reference(now_us, now_us + 1000));
    const auto failed = motor.read_angle();
    assert(failed.valid && failed.error == ESP_OK);
    assert(!failed.i2c_valid && failed.i2c_error == ESP_FAIL);

    // Uma amostra analógica inválida (ADC saturado) não apaga a referência.
    devices[0].status_error = ESP_OK;
    clock_us += 100001;
    now_us = clock_us;
    assert(motor.service_reference(now_us, now_us + 1000));
    const int64_t reference_us = clock_us;
    measured_mv = 4095;
    const auto saturated = motor.read_angle();
    assert(!saturated.valid && std::strcmp(saturated.stage, "ADC_SATURATED") == 0);
    assert(saturated.i2c_valid);
    assert(saturated.i2c_time_us > 0 && saturated.i2c_time_us < reference_us + 10000);
    measured_mv = 1600;

    // Durante a calibração a aquisição força a referência mesmo fora do prazo e
    // sem folga; sem isso a amostra carrega referência de até 100 ms e a coleta
    // da curva (limite de 5 ms) rejeita todas as leituras.
    const int reads_forced = devices[0].angle_reads;
    now_us = clock_us + 1;
    assert(motor.service_reference(now_us, now_us, true));
    assert(devices[0].angle_reads == reads_forced + 1);
    assert(!motor.service_reference(now_us, now_us));

    // No modo I2C o serviço não faz nada: a leitura principal já é a referência.
    settings.read_mode = ReadMode::I2C;
    assert(motor.prepare_settings(motor_encoder_settings(settings)) == ESP_OK);
    motor.commit_settings(motor_encoder_settings(settings));
    const int reads_before = devices[0].angle_reads;
    now_us = clock_us;
    assert(!motor.service_reference(now_us, now_us + 100000));
    assert(devices[0].angle_reads == reads_before);

    // De volta a 2 ms (500 Hz), a referência volta ao passe na 5ª amostra.
    settings.read_mode = ReadMode::ANALOG;
    settings.motor_period_us = 2000;
    assert(motor.prepare_settings(motor_encoder_settings(settings)) == ESP_OK);
    motor.commit_settings(motor_encoder_settings(settings));
    clock_us = (clock_us / 100000 + 1) * 100000 + 50000;
    assert(motor.read_angle().valid);
    const auto reference = read_reference_sample(motor);
    assert(reference.valid && reference.i2c_valid && reference.i2c_error == ESP_OK);
    assert(devices[0].angle_reads == reads_before + 1);
}

static void test_fast_acquisition_defers_the_config_check()
{
    // Em 1 kHz a conferência de CONF sai do passe de leitura: ela custa ~330 us
    // e deslocaria o timestamp da amostra. A task de aquisição a executa em
    // service_config(), depois das duas leituras.
    AS5600_driver motor;
    BenchSettings settings;
    settings.motor_min_mv = 400;
    settings.motor_max_mv = 2800;
    settings.oversampling = 1;
    settings.motor_period_us = 1000;
    devices[0] = {};
    devices[0].config = 0xcf;  // FULL: a conferência precisa escrever.
    measured_mv = 1600;
    clock_us = 0;
    assert(motor.init({13, 0, 23, 5}, &measured_mv, motor_encoder_settings(settings)) == ESP_OK);
    const int configs_before = configuration_reads;
    assert(motor.read_angle().valid);  // Leitura sem conferência no passe.
    assert(configuration_reads == configs_before);
    motor.service_config();  // Conferência fora do passe: escreve OUT REDUCED.
    assert(devices[0].writes == 1 && devices[0].config == 0xdc);
    // A primeira leitura depois da escrita é descartada para o DAC estabilizar.
    const auto settling = motor.read_angle();
    assert(!settling.valid && settling.error == ESP_ERR_NOT_FINISHED);
    assert(motor.read_angle().valid);
    assert(configuration_reads == configs_before + 2);  // Leitura + verificação.

    // Em 2 ms a conferência volta a acontecer dentro do passe de leitura.
    settings.motor_period_us = 2000;
    devices[0] = {};
    devices[0].config = 0x10;
    assert(motor.prepare_settings(motor_encoder_settings(settings)) == ESP_OK);
    motor.commit_settings(motor_encoder_settings(settings));
    const int configs_2ms = configuration_reads;
    assert(motor.read_angle().valid);
    assert(configuration_reads == configs_2ms + 1);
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
    assert(motor.init({13, 0, 23, 5}, &measured_mv, motor_encoder_settings(settings)) == ESP_OK);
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
    assert(motor.init({13, 0, 23, 5}, &measured_mv, motor_encoder_settings(settings)) == ESP_OK);
    assert(pendulum.init({15, 1, 19, 18}, &measured_mv, pendulum_encoder_settings(settings)) ==
           ESP_OK);
    assert(settings.pendulum_min_mv == 330 && settings.pendulum_max_mv == 2970);
    assert(motor.read_angle().error == ESP_ERR_NOT_FINISHED);
    assert(pendulum.read_angle().error == ESP_ERR_NOT_FINISHED);
    assert(devices[0].config == 0xdc && devices[1].config == 0xdc);  // REDUCED

    settings.oversampling = 1;
    assert(motor.prepare_settings(motor_encoder_settings(settings)) == ESP_OK);
    motor.commit_settings(motor_encoder_settings(settings));
    measured_mv = (settings.pendulum_min_mv + settings.pendulum_max_mv) / 2;
    auto sample = motor.read_angle();
    assert(sample.valid);
    assert(std::abs(sample.angle_rad - full_turn_rad / 2) < 1e-6);

    // Extremos nominais da faixa: 330 mV = 0° e 2970 mV = 0° (uma volta).
    motor.commit_settings(motor_encoder_settings(settings));
    measured_mv = settings.pendulum_min_mv;
    sample = motor.read_angle();
    assert(sample.valid && std::abs(angle_difference(sample.raw_angle_rad, 0.0)) < 1e-6);
    motor.commit_settings(motor_encoder_settings(settings));
    measured_mv = settings.pendulum_max_mv;
    sample = motor.read_angle();
    assert(sample.valid && std::abs(angle_difference(sample.raw_angle_rad, 0.0)) < 1e-6);

    // Com 12 dB, 3100 mV correspondem ao fundo de escala (~raw 4095).
    const int nominal_raw = settings.pendulum_max_mv * 4095 / 3100;
    assert(nominal_raw < 4095);

    // Acima da faixa REDUCED a leitura falha por faixa, sem confundir com saturação.
    motor.commit_settings(motor_encoder_settings(settings));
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
    assert(motor.prepare_settings(motor_encoder_settings(settings)) == ESP_OK);
    motor.commit_settings(motor_encoder_settings(settings));
    sample = motor.read_angle();
    assert(sample.valid && devices[0].config == 0x20);
    devices[0].config = 0x10;
    devices[0].status = 0;
}

static void test_config_i2c_errors_are_recoverable()
{
    // Três falhas seguidas de I2C na conferência: a amostra analógica continua
    // válida (CONF é diagnóstico) e o barramento é resetado uma vez.
    AS5600_driver motor;
    BenchSettings settings;
    devices[0] = {};
    devices[0].config = 0x10;  // Já em REDUCED, sem escrita de CONF.
    measured_mv = 1600;
    assert(motor.init({13, 0, 23, 5}, &measured_mv, motor_encoder_settings(settings)) == ESP_OK);
    assert(motor.read_angle().valid);  // CONF ok e primeira amostra válida
    const int adc_before = adc_reads;
    const int resets_before = bus_resets;
    devices[0].read_error = ESP_ERR_INVALID_STATE;
    for (int attempt = 0; attempt < 3; ++attempt)
    {
        clock_us += 100001;  // vence o prazo reagendado após cada falha
        const auto sample = motor.read_angle();
        assert(sample.valid && sample.error == ESP_OK);
    }
    assert(adc_reads >= adc_before + 3);
    assert(bus_resets == resets_before + 1);
    devices[0].read_error = ESP_OK;
    clock_us += 100001;
    const auto recovered = motor.read_angle();
    assert(recovered.valid && recovered.error == ESP_OK);
}

static void test_no_filter_bypass_at_driver()
{
    // FilterType::NONE: a amostra analógica chega ao estimador sem filtragem,
    // para comparar o efeito do filtro no equilíbrio.
    AS5600_driver motor;
    BenchSettings settings;
    devices[0] = {};
    devices[0].config = 0x10;
    settings.oversampling = 1;
    assert(motor.init({13, 0, 23, 5}, &measured_mv, motor_encoder_settings(settings)) == ESP_OK);
    settings.filter_type = FilterType::NONE;
    settings.filter_order = 1;
    assert(valid_settings(settings));
    assert(motor.prepare_settings(motor_encoder_settings(settings)) == ESP_OK);
    motor.commit_settings(motor_encoder_settings(settings));
    measured_mv = 1600;
    const auto sample = motor.read_angle();
    assert(sample.valid);
    assert(std::abs(angle_difference(sample.angle_rad, sample.raw_angle_rad)) < 1e-6);
    auto invalid = settings;
    invalid.filter_type = static_cast<FilterType>(3);
    assert(!valid_settings(invalid));
}

static void test_acquisition_deadlines()
{
    // Faltam 200 us para ler o motor: não esperar outro tick de 1 ms.
    assert(acquisition_wait_us(1800, 2000, 2500, 5000, true) == 200);
    assert(acquisition_wait_us(1800, 2500, 2000, 5000, true) == 200);
    assert(acquisition_wait_us(1800, 2500, 2600, 1900, true) == 100);
    assert(acquisition_wait_us(1800, 2500, 2600, 1900, false) == 700);
    assert(acquisition_wait_us(3000, 2000, 2500, 5000, true) == 1);

    // Trabalho variável não desloca os próximos inícios de uma aquisição
    // a 500 Hz. A fase arbitrária não precisa coincidir com milissegundos.
    const int64_t start_us = 1000123;
    int64_t now_us = start_us;
    int64_t deadline_us = start_us;
    uint32_t missed_periods = 0;
    const int64_t work_us[] = {700, 1400, 600, 1800, 900};
    for (int index = 0; index < 100; ++index)
    {
        assert(now_us == start_us + index * 2000);
        advance_acquisition_deadline(now_us, 2000, deadline_us, missed_periods);
        now_us += work_us[index % 5];
        now_us += acquisition_wait_us(now_us, deadline_us, deadline_us, 0, false);
    }
    assert(missed_periods == 0);

    // Uma sobrecarga real preserva a contagem de períodos perdidos e
    // reancora na grade original, sem esconder os prazos vencidos.
    now_us = deadline_us + 4500;
    const int64_t previous_deadline_us = deadline_us;
    advance_acquisition_deadline(now_us, 2000, deadline_us, missed_periods);
    assert(missed_periods == 2);
    assert(deadline_us == previous_deadline_us + 6000);
}

static void test_service_config_resets_bus_after_three_i2c_failures()
{
    // Caracterização: service_config() também recupera o barramento após três
    // falhas seguidas de I2C na conferência de CONF.
    AS5600_driver motor;
    BenchSettings settings;
    settings.motor_min_mv = 400;
    settings.motor_max_mv = 2800;
    settings.oversampling = 1;
    settings.motor_period_us = 1000;
    devices[0] = {};
    devices[0].config = 0x10;
    measured_mv = 1600;
    clock_us = 0;
    assert(motor.init({13, 0, 23, 5}, &measured_mv, motor_encoder_settings(settings)) == ESP_OK);
    assert(motor.read_angle().valid);
    const int resets_before = bus_resets;
    devices[0].read_error = ESP_ERR_INVALID_STATE;
    for (int attempt = 0; attempt < 3; ++attempt)
    {
        clock_us += 100001;
        motor.service_config();
    }
    assert(bus_resets == resets_before + 1);
    devices[0].read_error = ESP_OK;
}

static void test_config_i2c_failure_preserves_analog_filter_state()
{
    // Uma falha transitória de I2C na conferência de CONF não pode reiniciar o
    // filtro IIR analógico e injetar um degrau na posição filtrada.
    AS5600_driver pendulum;
    BenchSettings settings;
    settings.pendulum_min_mv = 400;
    settings.pendulum_max_mv = 2800;
    settings.oversampling = 1;
    settings.pendulum_period_us = 1000;
    settings.filter_type = FilterType::IIR;
    settings.filter_order = 3;
    settings.pendulum_filter_cutoff_hz = 10;
    devices[0] = {};
    devices[0].config = 0x10;
    measured_mv = 1600;
    clock_us = 0;
    assert(pendulum.init({15, 0, 19, 18}, &measured_mv, pendulum_encoder_settings(settings)) ==
           ESP_OK);
    const auto initial = pendulum.read_angle();
    assert(initial.valid);

    // Aplica um degrau na leitura bruta e avança alguns ciclos para deixar o
    // IIR3 bem abaixo do valor bruto (esp_timer_get_time avança +1000 us/chamada).
    measured_mv = 2000;
    AngleSample before;
    for (int step = 0; step < 5; ++step)
    {
        clock_us = initial.time_us + (step + 1) * 1000LL - 1500;
        before = pendulum.read_angle();
        assert(before.valid);
    }
    assert(std::abs(angle_difference(before.raw_angle_rad, before.angle_rad)) > 0.3F);

    // Simula falha transitória de I2C em service_config(): o filtro deve continuar
    // evoluindo suavemente sem saltar para raw_angle_rad.
    devices[0].read_error = ESP_ERR_INVALID_STATE;
    clock_us = 50000;
    pendulum.service_config();
    clock_us = before.time_us + 1000 - 1500;
    const auto after = pendulum.read_angle();
    assert(after.valid);
    assert(std::abs(angle_difference(after.angle_rad, before.angle_rad)) < 0.05F);
    assert(std::abs(angle_difference(after.raw_angle_rad, after.angle_rad)) > 0.25F);
    devices[0].read_error = ESP_OK;
}

int main()
{
    test_acquisition_deadlines();
    test_nvs();
    test_settings_loader_and_signed_calibration();
    test_encoder_outputs();
    test_encoder_settings_projection();
    test_encoder_filters();
    test_config_i2c_errors_are_recoverable();
    test_service_config_resets_bus_after_three_i2c_failures();
    test_config_i2c_failure_preserves_analog_filter_state();
    test_no_filter_bypass_at_driver();
    test_continuous_rotation_precision();
    test_independent_encoder_cutoffs();
    test_i2c_comparison();
    test_analog_acquisition_cost();
    test_config_checks_are_staggered();
    test_fast_acquisition_reads_the_reference_outside_the_pass();
    test_fast_acquisition_defers_the_config_check();
    test_adc_curve();
    test_reduced_output_range();
}
