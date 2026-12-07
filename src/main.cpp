#include <esp_task_wdt.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "control/control_loop.h"
#include "encoders/encoder_acquisition.h"
#include "firmware/firmware_boot.h"
#include "sdkconfig.h"
#include "storage/firmware_storage.h"

static FirmwareChannels channels;
static FirmwareStorage storage;
static FirmwareSettings initial;
static AS5600_driver pendulum_encoder;
static AS5600_driver motor_encoder;
static EncoderCalibration encoder_calibration;
static ControlLoop control(channels);
static BenchLinkConfig bench_link_config;
static constexpr uart_port_t uart = static_cast<uart_port_t>(CONFIG_ESP_CONSOLE_UART_NUM);

/**
 * @brief Inicializa a aquisição e atende os prazos de amostragem.
 * @param argument Contexto da task, sem uso.
 */
static void acquisition_task(void * argument)
{
    (void)argument;
    EncoderAcquisition acquisition(channels, motor_encoder, pendulum_encoder, encoder_calibration);
    acquisition.init(initial.settings);
    ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));

    while (true)
    {
        acquisition.step();
        acquisition.wait_for_next_acquisition();
        esp_task_wdt_reset();
    }
}

/**
 * @brief Inicializa o controle e executa um ciclo a cada tick do FOC.
 * @param argument Contexto da task, sem uso.
 */
static void IRAM_ATTR control_task(void * argument)
{
    (void)argument;
    control.init(initial);
    ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));

    while (true)
    {
        const bool active = control.step();
        control.wait_next_tick(active);
    }
}

/**
 * @brief Alimenta o watchdog e atende o enlace serial.
 * @param argument Contexto da task, sem uso.
 */
static void bench_link_task(void * argument)
{
    (void)argument;
    BenchLink link(bench_link_config);
    ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));

    while (true)
    {
        esp_task_wdt_reset();
        link.process_pending(uart);
    }
}

/**
 * @brief Inicializa os recursos do firmware e cria as três tasks.
 */
extern "C" void app_main(void)
{
    configure_task_watchdog();
    disable_motor_bridges();
    initial = storage.load();
    create_firmware_queues(channels);
    init_encoders(motor_encoder, pendulum_encoder, initial.settings);
    init_bench_link(bench_link_config, channels, storage, initial.settings, uart);

    ESP_ERROR_CHECK(
      xTaskCreatePinnedToCore(
        bench_link_task, "bench_link", 8192, nullptr, 2, &channels.bench_task_handle, 0) == pdPASS
        ? ESP_OK
        : ESP_ERR_NO_MEM);

    ESP_ERROR_CHECK(
      xTaskCreatePinnedToCore(
        control_task, "control", 6144, nullptr, 10, &channels.control_task_handle, 1) == pdPASS
        ? ESP_OK
        : ESP_ERR_NO_MEM);

    ESP_ERROR_CHECK(
      xTaskCreatePinnedToCore(
        acquisition_task, "acquisition", 6144, nullptr, 10, &channels.acquisition_task_handle, 0) ==
          pdPASS
        ? ESP_OK
        : ESP_ERR_NO_MEM);
}
