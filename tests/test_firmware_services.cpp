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
    assert(manager.save_blob("settings_v5", &calibration, sizeof(calibration)) ==
           ESP_ERR_INVALID_STATE);
    assert(manager.init() == ESP_OK);
    size_t length = sizeof(calibration);
    BenchSettings loaded;
    assert(manager.load_blob("missing", &loaded, length) == ESP_ERR_NVS_NOT_FOUND);
    assert(closes == 1);
    assert(manager.save_blob("settings_v5", &calibration, sizeof(calibration)) == ESP_OK);
    NVSManager reboot("pendulum");
    assert(reboot.init() == ESP_OK);
    assert(reboot.load_blob("settings_v5", &loaded, length) == ESP_OK);
    assert(length == sizeof(calibration));
    assert(std::memcmp(&loaded, &calibration, length) == 0);
    assert(loaded.motor_supply_mv == 24000);
    assert(loaded.motor_filter_cutoff_hz == 30 && loaded.pendulum_filter_cutoff_hz == 12);
    const auto saved = stored;
    calibration.motor_min_mv = 400;
    commit_error = ESP_FAIL;
    assert(manager.save_blob("settings_v5", &calibration, sizeof(calibration)) == ESP_FAIL);
    assert(stored == saved && pending.empty());
    commit_error = ESP_OK;
    const int committed_before = commits;
    write_error = ESP_FAIL;
    assert(manager.save_blob("settings_v5", &calibration, sizeof(calibration)) == ESP_FAIL);
    assert(commits == committed_before && pending.empty());
    write_error = ESP_OK;
    open_error = ESP_FAIL;
    const int closed_before = closes;
    assert(manager.load_blob("settings_v5", &loaded, length) == ESP_FAIL);
    assert(manager.save_blob("settings_v5", &calibration, sizeof(calibration)) == ESP_FAIL);
    assert(closes == closed_before);
    open_error = ESP_OK;
    assert(manager.save_blob("settings_v5", nullptr, 2) == ESP_ERR_INVALID_ARG);
    length = 1;
    assert(manager.load_blob("settings_v5", &loaded, length) == ESP_ERR_NVS_INVALID_LENGTH);
    init_error = ESP_ERR_NVS_NEW_VERSION_FOUND;
    assert(reboot.init() == init_error);
    assert(reboot.save_blob("settings_v5", &calibration, sizeof(calibration)) == init_error);
    assert(stored == saved);  // Falha de inicialização não apaga calibrações.
    init_error = ESP_OK;
    assert(manager.init() == ESP_OK);
    const size_t legacy_size = offsetof(BenchSettings, filter_type);
    assert(legacy_size == 72 && sizeof(BenchSettings) == 260);
    assert(manager.save_blob("settings_v2", &loaded, legacy_size) == ESP_OK);
    BenchSettings migrated;
    length = legacy_size;
    const int commits_before_migration = commits;
    assert(manager.load_blob("settings_v2", &migrated, length) == ESP_OK);
    migrated.pendulum_filter_cutoff_hz = migrated.motor_filter_cutoff_hz;
    assert(migrated.motor_min_mv == 345 && migrated.motor_max_mv == 2930);
    assert(migrated.pendulum_min_mv == 15 && migrated.pendulum_max_mv == 3280);
    assert(migrated.filter_type == FilterType::IIR && migrated.filter_order == 1);
    assert(migrated.motor_supply_mv == 12000);
    assert(migrated.motor_filter_cutoff_hz == 30 && migrated.pendulum_filter_cutoff_hz == 30);
    assert(valid_settings(migrated) && commits == commits_before_migration);
    const size_t v3_size = offsetof(BenchSettings, motor_supply_mv);
    assert(v3_size == 80);
    assert(manager.save_blob("settings_v3", &loaded, v3_size) == ESP_OK);
    migrated = {};
    length = v3_size;
    const int commits_before_v3 = commits;
    assert(manager.load_blob("settings_v3", &migrated, length) == ESP_OK);
    migrated.pendulum_filter_cutoff_hz = migrated.motor_filter_cutoff_hz;
    assert(migrated.motor_min_mv == 345 && migrated.motor_max_mv == 2930);
    assert(migrated.filter_type == FilterType::FIR && migrated.filter_order == 16);
    assert(migrated.motor_supply_mv == 12000);
    assert(migrated.motor_filter_cutoff_hz == 30 && migrated.pendulum_filter_cutoff_hz == 30);
    assert(valid_settings(migrated) && commits == commits_before_v3);
    const size_t v4_size = offsetof(BenchSettings, pendulum_filter_cutoff_hz);
    assert(v4_size == 84);
    assert(manager.save_blob("settings_v4", &loaded, v4_size) == ESP_OK);
    migrated = {};
    length = v4_size;
    const int commits_before_v4 = commits;
    assert(manager.load_blob("settings_v4", &migrated, length) == ESP_OK);
    migrated.pendulum_filter_cutoff_hz = migrated.motor_filter_cutoff_hz;
    assert(migrated.motor_filter_cutoff_hz == 30 && migrated.pendulum_filter_cutoff_hz == 30);
    assert(migrated.motor_supply_mv == 24000);
    assert(migrated.motor_min_mv == 345 && migrated.motor_max_mv == 2930);
    assert(migrated.filter_type == FilterType::FIR && migrated.filter_order == 16);
    assert(valid_settings(migrated) && commits == commits_before_v4);
}

static void test_settings_loader_and_signed_calibration()
{
    stored.clear();
    pending.clear();
    NVSManager manager("pendulum");
    assert(manager.init() == ESP_OK);
    BenchSettings calibrated;
    calibrated.motor_min_mv = -35;
    calibrated.motor_max_mv = 3350;
    calibrated.pendulum_min_mv = -60;
    calibrated.pendulum_max_mv = 3400;
    calibrated.motor_filter_cutoff_hz = 30;
    calibrated.pendulum_filter_cutoff_hz = 12;
    assert(valid_settings(calibrated));
    calibrated.motor_rate_cutoff_hz = 17;
    calibrated.pendulum_rate_cutoff_hz = 9;
    assert(manager.save_blob("settings_v10", &calibrated, sizeof(calibrated)) == ESP_OK);
    const int committed = commits;
    auto loaded = load_settings();
    assert(std::memcmp(&loaded, &calibrated, sizeof(loaded)) == 0);
    assert(commits == committed);  // Boot lê; o commit exige SAVE.
    stored.clear();
    assert(manager.save_blob("settings_v9", &calibrated,
                             offsetof(BenchSettings, balance_adaptation_enabled)) == ESP_OK);
    const int committed_v9 = commits;
    loaded = load_settings();
    assert(loaded.motor_rate_cutoff_hz == 17 && loaded.pendulum_rate_cutoff_hz == 9);
    assert(loaded.balance_adaptation_enabled == 0 && loaded.balance_adaptation_time_ms == 5000);
    assert(loaded.pendulum_zero_mdeg == calibrated.pendulum_zero_mdeg);
    assert(commits == committed_v9 && stored.count("settings_v10") == 0);
    stored.clear();
    assert(manager.save_blob("settings_v8", &calibrated,
                             offsetof(BenchSettings, motor_rate_cutoff_hz)) == ESP_OK);
    const int committed_v8 = commits;
    loaded = load_settings();
    assert(loaded.motor_rate_cutoff_hz == calibrated.motor_filter_cutoff_hz);
    assert(loaded.pendulum_rate_cutoff_hz == calibrated.pendulum_filter_cutoff_hz);
    assert(loaded.pendulum_zero_mdeg == calibrated.pendulum_zero_mdeg);
    assert(loaded.pendulum_adc_correction_mv == calibrated.pendulum_adc_correction_mv);
    assert(commits == committed_v8 && stored.count("settings_v10") == 0);
    stored.clear();
    assert(manager.save_blob("settings_v7", &calibrated,
                             offsetof(BenchSettings, motor_adc_correction_mv)) == ESP_OK);
    const int committed_v7 = commits;
    loaded = load_settings();
    assert(loaded.motor_min_mv == calibrated.motor_min_mv);
    assert(loaded.motor_max_mv == calibrated.motor_max_mv);
    assert(loaded.motor_adc_correction_mv == calibrated.motor_adc_correction_mv);
    assert(commits == committed_v7 && stored.count("settings_v10") == 0);
    auto bad = calibrated;
    bad.motor_min_mv = -501;
    assert(!valid_settings(bad));
    bad = calibrated;
    bad.pendulum_max_mv = 4001;
    assert(!valid_settings(bad));

    stored.clear();
    calibrated.motor_min_mv = 330;
    calibrated.motor_max_mv = 2970;
    calibrated.pendulum_min_mv = 0;
    calibrated.pendulum_max_mv = 3300;
    calibrated.motor_rate_cutoff_hz = calibrated.motor_filter_cutoff_hz;
    calibrated.pendulum_rate_cutoff_hz = calibrated.pendulum_filter_cutoff_hz;
    assert(manager.save_blob("settings_v5", &calibrated, offsetof(BenchSettings, control_period_us)) == ESP_OK);
    const int committed_v5 = commits;
    loaded = load_settings();
    assert(std::memcmp(&loaded, &calibrated, sizeof(loaded)) == 0);
    assert(loaded.motor_filter_cutoff_hz == 30 && loaded.pendulum_filter_cutoff_hz == 12);
    assert(commits == committed_v5 && stored.count("settings_v7") == 0);

    stored.clear();
    const size_t size_v4 = offsetof(BenchSettings, pendulum_filter_cutoff_hz);
    assert(manager.save_blob("settings_v4", &calibrated, size_v4) == ESP_OK);
    loaded = load_settings();
    assert(loaded.motor_filter_cutoff_hz == 30 && loaded.pendulum_filter_cutoff_hz == 30);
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
    assert(devices[0].config == 0xdc && devices[1].config == 0xcc);
    assert(adc_reads == 0);  // Espera estabilizar OUT antes de aceitar ADC.
    const auto sample = motor.read_angle();
    assert(sample.valid && std::abs(sample.angle_rad - full_turn_rad / 2) < 1e-6);
    assert(pendulum.read_angle().valid);
    assert(devices[0].writes == 1 && devices[1].writes == 1);
    devices[0].config = 0xcf;  // Simula reset isolado do AS5600.
    assert(!motor.read_angle().valid);
    assert(motor.read_angle().valid && devices[0].config == 0xdc);
    devices[0].config = 0xcf;
    devices[0].ignore_write = true;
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
        for (uint32_t order = 1; order <= (type == FilterType::IIR ? 3U : 1U); ++order)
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
    settings.read_mode = ReadMode::I2C;
    settings.filter_order = 16;
    assert(motor.prepare_settings(settings) == ESP_OK);
    motor.commit_settings(settings);
    assert(std::abs(motor.read_angle().angle_rad - full_turn_rad / 2) < 1e-6);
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
    devices[1].config = 0x00;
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

    measured_mv = 2100;
    devices[0].status = 0x30;
    const auto weak_magnet = motor.read_angle();
    assert(weak_magnet.valid && weak_magnet.i2c_valid);
    assert(weak_magnet.i2c_error == ESP_OK && weak_magnet.magnet_status == 0x30);
    assert(weak_magnet.angle_rad != weak_magnet.raw_angle_rad);
    devices[0].status = 0x10;
    const auto missing_magnet = motor.read_angle();
    assert(missing_magnet.valid && !missing_magnet.i2c_valid);
    assert(missing_magnet.i2c_error == ESP_ERR_INVALID_RESPONSE);
    devices[0].status_error = ESP_FAIL;
    const auto failed_reference = motor.read_angle();
    assert(failed_reference.valid && failed_reference.error == ESP_OK);
    assert(!failed_reference.i2c_valid && failed_reference.i2c_error == ESP_FAIL);
    assert(failed_reference.angle_rad != failed_reference.raw_angle_rad);
    devices[0].status_error = ESP_OK;
    devices[0].status = 0x20;
    measured_mv = 4095;
    const auto saturated = motor.read_angle();
    assert(!saturated.valid && saturated.i2c_valid);
    assert(std::strcmp(saturated.stage, "ADC_SATURATED") == 0);
    measured_mv = 3000;
    const auto outside_range = motor.read_angle();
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

int main()
{
    test_nvs();
    test_settings_loader_and_signed_calibration();
    test_encoder_outputs();
    test_encoder_filters();
    test_independent_encoder_cutoffs();
    test_i2c_comparison();
    test_adc_curve();
}
