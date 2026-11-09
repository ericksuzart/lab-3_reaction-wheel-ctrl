#pragma once

#include "esp_idf.h"

constexpr int ESP_ERR_TIMEOUT = 0x107;
constexpr int ADC_UNIT_1 = 1;
constexpr int GPIO_MODE_OUTPUT = 1;
constexpr int GPIO_MODE_INPUT_OUTPUT = 3;
constexpr int LEDC_HIGH_SPEED_MODE = 0;
constexpr int LEDC_TIMER_11_BIT = 11;
constexpr int LEDC_TIMER_0 = 0;
constexpr int LEDC_USE_APB_CLK = 0;
using ledc_channel_t = int;
#define GPIO_IS_VALID_OUTPUT_GPIO(pin) ((pin) > 0 && (pin) < 34)
#define CONFIG_M0_IN1_GPIO 32
#define CONFIG_M0_IN2_GPIO 33
#define CONFIG_M0_IN3_GPIO 25
#define CONFIG_M0_EN_GPIO 22
#define CONFIG_M0_OUT1_CS_GPIO 39
#define CONFIG_M0_OUT2_CS_GPIO 36
struct ledc_timer_config_t
{
    int speed_mode, duty_resolution, timer_num, freq_hz, clk_cfg;
};
struct ledc_channel_config_t
{
    int gpio_num, speed_mode, channel, timer_sel;
    uint32_t duty;
};
struct adc_oneshot_unit_init_cfg_t
{
    int unit_id;
};
esp_err_t gpio_set_level(gpio_num_t, int);
esp_err_t gpio_set_direction(gpio_num_t, int);
int gpio_get_level(gpio_num_t);
esp_err_t ledc_timer_config(const ledc_timer_config_t *);
esp_err_t ledc_channel_config(const ledc_channel_config_t *);
esp_err_t ledc_set_duty(int, ledc_channel_t, uint32_t);
esp_err_t ledc_update_duty(int, ledc_channel_t);
uint32_t ledc_get_duty(int, ledc_channel_t);
esp_err_t adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t *, adc_oneshot_unit_handle_t *);
void esp_rom_delay_us(uint32_t);

// Interface mínima do ADC contínuo (DMA) para o harness nativo do MotorDriver.
using adc_continuous_handle_t = void *;
using adc_digi_convert_mode_t = int;
using adc_digi_output_format_t = int;
constexpr int ADC_CONV_SINGLE_UNIT_1 = 1;
constexpr int ADC_DIGI_OUTPUT_FORMAT_TYPE1 = 0;
struct adc_digi_pattern_config_t
{
    uint8_t atten, channel, unit, bit_width;
};
struct adc_continuous_handle_cfg_t
{
    uint32_t max_store_buf_size, conv_frame_size;
    struct
    {
        uint32_t flush_pool : 1;
    } flags;
};
struct adc_continuous_config_t
{
    uint32_t pattern_num;
    adc_digi_pattern_config_t * adc_pattern;
    uint32_t sample_freq_hz;
    adc_digi_convert_mode_t conv_mode;
    adc_digi_output_format_t format;
};
esp_err_t adc_continuous_new_handle(const adc_continuous_handle_cfg_t *, adc_continuous_handle_t *);
esp_err_t adc_continuous_config(adc_continuous_handle_t, const adc_continuous_config_t *);
esp_err_t adc_continuous_start(adc_continuous_handle_t);
esp_err_t adc_continuous_read(adc_continuous_handle_t,
                              uint8_t *,
                              uint32_t,
                              uint32_t *,
                              uint32_t);
esp_err_t adc_continuous_stop(adc_continuous_handle_t);
esp_err_t adc_continuous_io_to_channel(int, adc_unit_t *, adc_channel_t *);
