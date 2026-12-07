#pragma once

#include <cstddef>
#include <cstdint>

// Interface mínima do SDK para executar os serviços reais com periféricos simulados.
using esp_err_t = int;
constexpr int ESP_OK = 0;
constexpr int ESP_FAIL = -1;
constexpr int ESP_ERR_TIMEOUT = 0x107;
constexpr int ESP_ERR_INVALID_ARG = 0x102;
constexpr int ESP_ERR_INVALID_STATE = 0x103;
constexpr int ESP_ERR_INVALID_RESPONSE = 0x108;
constexpr int ESP_ERR_NOT_FINISHED = 0x10c;
constexpr int ESP_ERR_NVS_NOT_FOUND = 0x1102;
constexpr int ESP_ERR_NVS_INVALID_LENGTH = 0x110c;
constexpr int ESP_ERR_NVS_NEW_VERSION_FOUND = 0x1110;

using gpio_num_t = int;
constexpr int GPIO_NUM_0 = 0;
using i2c_port_num_t = int;
using adc_unit_t = int;
using adc_channel_t = int;
constexpr int ADC_UNIT_2 = 2;
constexpr int ADC_CHANNEL_0 = 0;
constexpr int ADC_ATTEN_DB_12 = 12;
constexpr int ADC_BITWIDTH_12 = 12;
constexpr int I2C_CLK_SRC_DEFAULT = 0;
constexpr int I2C_ADDR_BIT_LEN_7 = 7;
using QueueHandle_t = void *;
constexpr int pdTRUE = 1;
struct FakeDevice
{
    uint8_t config = 0;
    esp_err_t read_error = ESP_OK;
    esp_err_t write_error = ESP_OK;
    esp_err_t status_error = ESP_OK;
    esp_err_t angle_error = ESP_OK;
    esp_err_t verify_error = ESP_OK;
    uint8_t status = 0x20;
    bool verify_pending = false;
    bool ignore_write = false;
    int writes = 0;
    int angle_reads = 0;
};
using i2c_master_bus_handle_t = FakeDevice *;
using i2c_master_dev_handle_t = FakeDevice *;
using adc_oneshot_unit_handle_t = void *;
using adc_cali_handle_t = void *;
struct i2c_master_bus_config_t
{
    int i2c_port, sda_io_num, scl_io_num, clk_source, glitch_ignore_cnt;
};
struct i2c_device_config_t
{
    int dev_addr_length, device_address;
    uint32_t scl_speed_hz;
};
struct adc_oneshot_chan_cfg_t
{
    int atten, bitwidth;
};
struct adc_cali_line_fitting_config_t
{
    int unit_id, atten, bitwidth;
    uint32_t default_vref;
};
esp_err_t i2c_new_master_bus(const i2c_master_bus_config_t *, i2c_master_bus_handle_t *);
esp_err_t i2c_del_master_bus(i2c_master_bus_handle_t);
esp_err_t i2c_master_bus_add_device(i2c_master_bus_handle_t,
                                    const i2c_device_config_t *,
                                    i2c_master_dev_handle_t *);
esp_err_t i2c_master_bus_rm_device(i2c_master_dev_handle_t);
esp_err_t i2c_master_bus_reset(i2c_master_bus_handle_t);
esp_err_t i2c_master_transmit_receive(
  i2c_master_dev_handle_t, const uint8_t *, size_t, uint8_t *, size_t, int);
esp_err_t i2c_master_transmit(i2c_master_dev_handle_t, const uint8_t *, size_t, int);
esp_err_t adc_oneshot_io_to_channel(int, adc_unit_t *, adc_channel_t *);
esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t,
                                     adc_channel_t,
                                     const adc_oneshot_chan_cfg_t *);
esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t, adc_channel_t, int *);
esp_err_t adc_cali_create_scheme_line_fitting(const adc_cali_line_fitting_config_t *,
                                              adc_cali_handle_t *);
esp_err_t adc_cali_delete_scheme_line_fitting(adc_cali_handle_t);
esp_err_t adc_cali_raw_to_voltage(adc_cali_handle_t, int, int *);
int64_t esp_timer_get_time();
int xQueuePeek(QueueHandle_t, void *, int);

using nvs_handle_t = uint32_t;
enum nvs_open_mode_t
{
    NVS_READONLY,
    NVS_READWRITE
};
esp_err_t nvs_flash_init();
esp_err_t nvs_open(const char *, nvs_open_mode_t, nvs_handle_t *);
esp_err_t nvs_get_blob(nvs_handle_t, const char *, void *, size_t *);
esp_err_t nvs_set_blob(nvs_handle_t, const char *, const void *, size_t);
esp_err_t nvs_commit(nvs_handle_t);
void nvs_close(nvs_handle_t);
