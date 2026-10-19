#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <nvs.h>

#include <atomic>

#include "encoders/AS5600_driver.h"
#include "sdkconfig.h"
#include "storage/NVSManager.h"
#include "telemetry/serial_protocol.h"

static AS5600_driver pendulum_encoder;
static AS5600_driver motor_encoder;
static QueueHandle_t latest_samples = nullptr;
static QueueHandle_t telemetry_frames = nullptr;
static QueueHandle_t settings_commands = nullptr;
static QueueHandle_t settings_replies = nullptr;
static BenchSettings initial_settings;
static NVSManager nvs_manager("pendulum");
static TaskHandle_t bench_task_handle = nullptr;
static std::atomic<bool> bench_tx_pending{false};
static constexpr const char * settings_key = "settings_v6";

struct SettingsReply
{
    uint32_t request_id;
    BenchSettings settings;
    bool applied;
};

static BenchSettings load_settings()
{
    BenchSettings settings;
    const esp_err_t initialized = nvs_manager.init();

    if (initialized != ESP_OK)
    {
        ESP_LOGW(
          "MAIN", "NVS indisponível: %s; usando valores iniciais", esp_err_to_name(initialized));
        return settings;
    }

    BenchSettings stored;
    size_t size = sizeof(stored);
    const esp_err_t error = nvs_manager.load_blob(settings_key, &stored, size);

    if (error == ESP_OK && size == sizeof(stored) && valid_settings(stored))
        return stored;

    if (error == ESP_ERR_NVS_NOT_FOUND)
    {
        const struct
        {
            const char * key;
            size_t length;
        } legacy_records[] = {{"settings_v5", sizeof(BenchSettings)},
                              {"settings_v4", offsetof(BenchSettings, pendulum_filter_cutoff_hz)},
                              {"settings_v3", offsetof(BenchSettings, motor_supply_mv)},
                              {"settings_v2", offsetof(BenchSettings, filter_type)}};

        for (const auto & record : legacy_records)
        {
            stored = {};
            size = record.length;
            const esp_err_t legacy_error = nvs_manager.load_blob(record.key, &stored, size);

            // Até v4 o corte era compartilhado. A v5 já conserva os dois cortes.
            if (record.length < sizeof(BenchSettings))
                stored.pendulum_filter_cutoff_hz = stored.motor_filter_cutoff_hz;

            if (legacy_error == ESP_OK && size == record.length && valid_settings(stored))
            {
                ESP_LOGI("MAIN",
                         "Ajustes %s carregados com cortes preservados; SAVE grava a v6",
                         record.key);
                return stored;
            }

            if (legacy_error != ESP_ERR_NVS_NOT_FOUND)
                break;
        }
    }

    return settings;
}

static void acquisition_tick(void * argument)
{
    xTaskNotifyGive(static_cast<TaskHandle_t>(argument));

    // A mesma referência de 1 ms retoma apenas um envio parcial, sem polling ativo.
    if (bench_tx_pending.load(std::memory_order_relaxed))
        xTaskNotifyGive(bench_task_handle);
}

static void advance_deadline(int64_t now_us,
                             uint32_t period_us,
                             int64_t & deadline_us,
                             uint32_t & missed_periods)
{
    const int64_t elapsed_periods = (now_us - deadline_us) / period_us + 1;
    missed_periods += static_cast<uint32_t>(elapsed_periods - 1);
    deadline_us += elapsed_periods * period_us;
}

static void acquisition_task(void *)
{
    BenchSettings settings = initial_settings;
    EncoderSamples samples;
    samples.read_mode = settings.read_mode;

    int64_t next_motor_us = esp_timer_get_time();
    int64_t next_pendulum_us = next_motor_us;
    int64_t next_telemetry_us = next_motor_us;

    uint32_t telemetry_sequence = 0;
    uint32_t telemetry_missed_periods = 0;

    esp_timer_create_args_t timer_config{};
    timer_config.callback = acquisition_tick;
    timer_config.arg = xTaskGetCurrentTaskHandle();
    timer_config.dispatch_method = ESP_TIMER_TASK;
    timer_config.name = "encoder_tick";
    timer_config.skip_unhandled_events = true;
    esp_timer_handle_t timer = nullptr;

    ESP_ERROR_CHECK(esp_timer_create(&timer_config, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, 1000));

    while (true)
    {
        SettingsCommand command;
        if (xQueueReceive(settings_commands, &command, 0) == pdTRUE)
        {
            // Preparar recursos dos dois antes de alterar o conjunto ativo.
            const bool applied = motor_encoder.prepare_settings(command.settings) == ESP_OK &&
                                 pendulum_encoder.prepare_settings(command.settings) == ESP_OK;
            if (applied)
            {
                motor_encoder.commit_settings(command.settings);
                pendulum_encoder.commit_settings(command.settings);
                settings = command.settings;
                samples.read_mode = settings.read_mode;
                next_motor_us = next_pendulum_us = next_telemetry_us = esp_timer_get_time();
                telemetry_missed_periods = 0;
                // Descarta um quadro anterior à troca, inclusive ao desativar telemetria.
                xQueueReset(telemetry_frames);
            }
            else
            {
                motor_encoder.cancel_settings();
                pendulum_encoder.cancel_settings();
            }
            const SettingsReply reply{command.request_id, settings, applied};
            xQueueOverwrite(settings_replies, &reply);
        }

        bool updated = false;
        int64_t now_us = esp_timer_get_time();
        if (now_us >= next_motor_us)
        {
            advance_deadline(
              now_us, settings.motor_period_us, next_motor_us, samples.motor_missed_periods);
            samples.motor = motor_encoder.read_angle();
            updated = true;
        }

        now_us = esp_timer_get_time();

        if (now_us >= next_pendulum_us)
        {
            advance_deadline(now_us,
                             settings.pendulum_period_us,
                             next_pendulum_us,
                             samples.pendulum_missed_periods);
            samples.pendulum = pendulum_encoder.read_angle();
            updated = true;
        }

        if (updated)
        {
            ++samples.sequence;
            xQueueOverwrite(latest_samples, &samples);
        }

        now_us = esp_timer_get_time();

        if (settings.telemetry_enabled && now_us >= next_telemetry_us)
        {
            advance_deadline(now_us,
                             settings.telemetry_period_ms * 1000,
                             next_telemetry_us,
                             telemetry_missed_periods);
            telemetry_sequence += telemetry_missed_periods + 1;
            telemetry_missed_periods = 0;
            const TelemetryFrame frame{samples, telemetry_sequence, now_us};
            xQueueOverwrite(telemetry_frames, &frame);
        }

        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
}

static void bench_link_task(void *)
{
    constexpr uart_port_t uart = static_cast<uart_port_t>(CONFIG_ESP_CONSOLE_UART_NUM);
    SerialCommandParser parser;
    BenchSettings settings = initial_settings;
    bool awaiting_settings = false;
    int64_t next_status_us = 0;
    unsigned status_step = 0;
    EncoderSamples diagnostic_samples;
    SerialPacket outgoing;
    std::size_t sent = 0;

    while (true)
    {
        if (sent < outgoing.length)
        {
            // Copiar apenas o que cabe no FIFO. Nunca esperar a UART transmitir.
            const int written = uart_tx_chars(
              uart, reinterpret_cast<const char *>(outgoing.data + sent), outgoing.length - sent);
            ESP_ERROR_CHECK(written < 0 ? ESP_FAIL : ESP_OK);
            sent += static_cast<std::size_t>(written);
            if (sent < outgoing.length)
            {
                bench_tx_pending.store(true, std::memory_order_relaxed);
                ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
                continue;
            }
            bench_tx_pending.store(false, std::memory_order_relaxed);
        }
        outgoing.length = sent = 0;
        SettingsReply reply;
        if (xQueueReceive(settings_replies, &reply, 0) == pdTRUE)
        {
            settings = reply.settings;
            outgoing = encode_settings(1, reply.request_id, reply.applied ? 0 : 3, settings);
            awaiting_settings = false;
            status_step = 0;
        }
        else
        {
            // Um comando por passagem; bytes seguintes permanecem no buffer RX.
            uint8_t byte = 0;
            for (std::size_t index = 0; index < serial_packet_capacity; ++index)
            {
                if (uart_read_bytes(uart, &byte, 1, 0) != 1)
                    break;

                SettingsCommand command;

                if (!parser.feed(byte, command))
                    continue;

                uint8_t status = 0;
                if (awaiting_settings)
                    status = 1;
                else if (command.action == SettingsAction::SAVE)
                {
                    status =
                      nvs_manager.save_blob(settings_key, &settings, sizeof(settings)) == ESP_OK
                        ? 0
                        : 3;
                }
                else if (command.action == SettingsAction::SET)
                {
                    if (!valid_settings(command.settings))
                        status = 2;

                    else if (xQueueSend(settings_commands, &command, 0) == pdTRUE)
                    {
                        awaiting_settings = true;
                        break;
                    }
                    else
                        status = 1;
                }

                outgoing = encode_settings(
                  static_cast<uint8_t>(command.action), command.request_id, status, settings);
                break;
            }
        }

        if (outgoing.length != 0)
            continue;

        const int64_t now_us = esp_timer_get_time();
        if (now_us >= next_status_us)
        {
            // Identificação passiva funciona mesmo com o envio de ângulos desativado.
            outgoing = encode_settings(3, 0, 0, settings);
            next_status_us = now_us + 1000000;
            status_step = xQueuePeek(latest_samples, &diagnostic_samples, 0) == pdTRUE ? 1 : 0;
        }
        else if (status_step != 0)
        {
            const bool motor = status_step == 2;
            outgoing =
              encode_diagnostic(motor ? diagnostic_samples.motor : diagnostic_samples.pendulum,
                                diagnostic_samples.read_mode,
                                motor);
            status_step = motor ? 0 : 2;
        }
        else
        {
            TelemetryFrame frame;
            if (xQueueReceive(telemetry_frames, &frame, pdMS_TO_TICKS(10)) == pdTRUE)
                outgoing = encode_telemetry(frame);
        }
    }
}

extern "C" void app_main(void)
{
    ESP_ERROR_CHECK(gpio_set_level(static_cast<gpio_num_t>(CONFIG_M0_EN_GPIO), 0));
    ESP_ERROR_CHECK(gpio_set_level(static_cast<gpio_num_t>(CONFIG_M1_EN_GPIO), 0));
    ESP_ERROR_CHECK(
      gpio_set_direction(static_cast<gpio_num_t>(CONFIG_M0_EN_GPIO), GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(
      gpio_set_direction(static_cast<gpio_num_t>(CONFIG_M1_EN_GPIO), GPIO_MODE_OUTPUT));

    initial_settings = load_settings();
    latest_samples = xQueueCreate(1, sizeof(EncoderSamples));
    telemetry_frames = xQueueCreate(1, sizeof(TelemetryFrame));
    settings_commands = xQueueCreate(1, sizeof(SettingsCommand));
    settings_replies = xQueueCreate(1, sizeof(SettingsReply));

    ESP_ERROR_CHECK(latest_samples == nullptr || telemetry_frames == nullptr ||
                        settings_commands == nullptr || settings_replies == nullptr
                      ? ESP_ERR_NO_MEM
                      : ESP_OK);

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
      motor_encoder.init(motor_config, adc_handle, initial_settings, true, latest_samples));
    ESP_ERROR_CHECK(pendulum_encoder.init(pendulum_config, adc_handle, initial_settings, false));

    esp_log_level_set("i2c.master", ESP_LOG_NONE);
    esp_log_level_set("i2c.common", ESP_LOG_NONE);

    ESP_LOGI("MAIN", "Bancada: motores desabilitados, ajustes recebidos pelo pendulum_bench");
    // Após o boot, a bancada é a única escritora da UART de console.
    // Logs assíncronos entre bytes de um quadro invalidariam seu CRC.

    esp_log_level_set("*", ESP_LOG_NONE);
    constexpr uart_port_t uart = static_cast<uart_port_t>(CONFIG_ESP_CONSOLE_UART_NUM);

    ESP_ERROR_CHECK(uart_driver_install(uart, 2048, 0, 0, nullptr, 0));
    ESP_ERROR_CHECK(uart_set_baudrate(uart, BAUD_RATE));

    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(
                      bench_link_task, "bench_link", 4096, nullptr, 2, &bench_task_handle, 0) ==
                        pdPASS
                      ? ESP_OK
                      : ESP_ERR_NO_MEM);

    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(
                      acquisition_task, "acquisition", 4096, nullptr, 10, nullptr, 0) == pdPASS
                      ? ESP_OK
                      : ESP_ERR_NO_MEM);
}
