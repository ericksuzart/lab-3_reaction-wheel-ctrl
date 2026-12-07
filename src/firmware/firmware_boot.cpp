#include "firmware_boot.h"

#include <driver/gpio.h>
#include <esp_log.h>
#include <esp_task_wdt.h>

#include "encoders/encoder_calibration.h"
#include "sdkconfig.h"
#include "telemetry/burst_capture.h"
#include "telemetry/generated/telemetry_bp.h"

/**
 * @brief Liga o watchdog de tarefa com reinício da placa e alimentação das tasks.
 * @details O timeout de 5 s e as tasks ociosas vêm do Kconfig; a política de panic
 * fica no firmware para que uma task travada desarme a ponte no reboot.
 */
void configure_task_watchdog()
{
    esp_task_wdt_config_t config{};
    config.timeout_ms = 5000;
    config.idle_core_mask = (1U << 0) | (1U << 1);
    config.trigger_panic = true;
    const esp_err_t error = esp_task_wdt_reconfigure(&config);
    if (error == ESP_ERR_INVALID_STATE)
        ESP_ERROR_CHECK(esp_task_wdt_init(&config));
    else
        ESP_ERROR_CHECK(error);
}

/**
 * @brief Mantém os sinais de habilitação das duas pontes em nível baixo.
 */
void disable_motor_bridges()
{
    ESP_ERROR_CHECK(gpio_set_level(static_cast<gpio_num_t>(CONFIG_M0_EN_GPIO), 0));
    ESP_ERROR_CHECK(gpio_set_level(static_cast<gpio_num_t>(CONFIG_M1_EN_GPIO), 0));
    ESP_ERROR_CHECK(
      gpio_set_direction(static_cast<gpio_num_t>(CONFIG_M0_EN_GPIO), GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(
      gpio_set_direction(static_cast<gpio_num_t>(CONFIG_M1_EN_GPIO), GPIO_MODE_OUTPUT));
}

/**
 * @brief Cria as filas compartilhadas e aborta o boot se faltar memória.
 * @param[out] channels Recursos que recebem os handles das filas.
 */
void create_firmware_queues(FirmwareChannels & channels)
{
    channels.queues.latest_samples = xQueueCreate(1, sizeof(EncoderSamples));
    channels.queues.telemetry_frames = xQueueCreate(1, sizeof(TelemetryFrame));
    channels.settings_commands = xQueueCreate(1, sizeof(SettingsCommand));
    channels.queues.settings_replies = xQueueCreate(4, sizeof(SettingsReply));
    channels.queues.control_commands = xQueueCreate(4, sizeof(SettingsCommand));
    channels.acquisition_replies = xQueueCreate(1, sizeof(SettingsReply));
    channels.queues.control_frames = xQueueCreate(1, sizeof(ControlFrame));
    channels.queues.burst_frames = xQueueCreate(BurstCapture::queue_depth, sizeof(BurstTelemetry));
    channels.calibration_commands = xQueueCreate(1, sizeof(EncoderCalibrationSignal));
    channels.queues.calibration_results = xQueueCreate(1, sizeof(EncoderCalibrationResult));
    channels.queues.calibration_frames = xQueueCreate(1, sizeof(EncoderCalibrationStatus));

    ESP_ERROR_CHECK(
      channels.queues.latest_samples == nullptr || channels.queues.telemetry_frames == nullptr ||
          channels.settings_commands == nullptr || channels.queues.settings_replies == nullptr ||
          channels.queues.control_commands == nullptr || channels.acquisition_replies == nullptr ||
          channels.queues.control_frames == nullptr || channels.queues.burst_frames == nullptr ||
          channels.calibration_commands == nullptr ||
          channels.queues.calibration_results == nullptr ||
          channels.queues.calibration_frames == nullptr
        ? ESP_ERR_NO_MEM
        : ESP_OK);
}

/**
 * @brief Inicializa o ADC compartilhado e aplica os ajustes de cada encoder.
 * @param motor_encoder Driver do encoder do motor.
 * @param pendulum_encoder Driver do encoder da haste.
 * @param initial_settings Ajustes recuperados no boot.
 */
void init_encoders(AS5600_driver & motor_encoder,
                   AS5600_driver & pendulum_encoder,
                   const BenchSettings & initial_settings)
{
    adc_oneshot_unit_init_cfg_t adc_config{};
    adc_config.unit_id = ADC_UNIT_2;
    adc_config.ulp_mode = ADC_ULP_MODE_DISABLE;
    adc_oneshot_unit_handle_t adc_handle = nullptr;
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&adc_config, &adc_handle));

    const AS5600_config motor_config{CONFIG_ENCODER1_ADC_GPIO,
                                     I2C_NUM_1,
                                     static_cast<gpio_num_t>(CONFIG_SDA_1_GPIO),
                                     static_cast<gpio_num_t>(CONFIG_SCL_1_GPIO)};

    const AS5600_config pendulum_config{CONFIG_ENCODER2_ADC_GPIO,
                                        I2C_NUM_0,
                                        static_cast<gpio_num_t>(CONFIG_SDA_0_GPIO),
                                        static_cast<gpio_num_t>(CONFIG_SCL_0_GPIO)};

    ESP_ERROR_CHECK(
      motor_encoder.init(motor_config, adc_handle, motor_encoder_settings(initial_settings)));
    ESP_ERROR_CHECK(pendulum_encoder.init(
      pendulum_config, adc_handle, pendulum_encoder_settings(initial_settings)));

    esp_log_level_set("i2c.master", ESP_LOG_NONE);
    esp_log_level_set("i2c.common", ESP_LOG_NONE);
}

/**
 * @brief Prepara a UART e conecta o enlace aos recursos das outras tasks.
 * @param[out] config Configuração do enlace serial.
 * @param channels Recursos compartilhados pelas tasks.
 * @param store Interface de persistência.
 * @param initial_settings Ajustes recuperados no boot.
 * @param uart Porta do console.
 */
void init_bench_link(BenchLinkConfig & config,
                     FirmwareChannels & channels,
                     BenchLinkStore & store,
                     const BenchSettings & initial_settings,
                     uart_port_t uart)
{
    ESP_LOGI("MAIN", "Bancada: motores desabilitados, ajustes recebidos pelo pendulum_bench");
    // Após o boot, a bancada é a única escritora da UART de console.
    // Logs assíncronos entre bytes de um quadro invalidariam seu CRC.

    esp_log_level_set("*", ESP_LOG_NONE);

    ESP_ERROR_CHECK(uart_driver_install(uart, 2048, 0, 0, nullptr, 0));
    ESP_ERROR_CHECK(uart_set_baudrate(uart, BAUD_RATE));

    config.queues = channels.queues;
    config.atomics = {&channels.last_heartbeat_us,
                      &channels.stop_requested,
                      &channels.bench_tx_pending,
                      &channels.balance_save_completed,
                      &channels.balance_save_error,
                      &channels.control_work_us,
                      &channels.control_work_max_us,
                      &channels.foc_work_us,
                      &channels.foc_work_max_us};
    config.store = &store;
    config.settings = initial_settings;
    config.control_task_handle = &channels.control_task_handle;
    config.acquisition_task_handle = &channels.acquisition_task_handle;
}
