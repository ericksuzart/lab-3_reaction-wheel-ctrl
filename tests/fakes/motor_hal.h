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
