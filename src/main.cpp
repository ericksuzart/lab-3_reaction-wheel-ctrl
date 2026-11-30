#if defined(ESP_PLATFORM)
#include <esp_attr.h>
#else
#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif
#endif

#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_log.h>
#include <esp_rom_sys.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <nvs.h>

#include <algorithm>
#include <atomic>
#include <cmath>

#include "control/Controller.h"
#include "encoders/AS5600_driver.h"
#include "encoders/acquisition_schedule.h"
#include "motor/MotorDriver.h"
#include "sdkconfig.h"
#include "storage/NVSManager.h"
#include "telemetry/serial_protocol.h"

static AS5600_driver pendulum_encoder;
static AS5600_driver motor_encoder;
static QueueHandle_t latest_samples = nullptr;
static QueueHandle_t telemetry_frames = nullptr;
static QueueHandle_t settings_commands = nullptr;
static QueueHandle_t settings_replies = nullptr;
static QueueHandle_t control_commands = nullptr;
static QueueHandle_t acquisition_replies = nullptr;
static QueueHandle_t control_frames = nullptr;
static QueueHandle_t burst_frames = nullptr;
static std::atomic<int64_t> last_heartbeat_us{0};
static std::atomic<bool> stop_requested{false};
static BenchSettings initial_settings;
static MotorAlignment initial_alignment;
static BalanceCalibration initial_balance[2];
static std::atomic<uint32_t> balance_save_completed{0};
static std::atomic<esp_err_t> balance_save_error{ESP_OK};
static NVSManager nvs_manager("pendulum");
static TaskHandle_t bench_task_handle = nullptr;
static TaskHandle_t control_task_handle = nullptr;
static TaskHandle_t acquisition_task_handle = nullptr;
static std::atomic<bool> bench_tx_pending{false};
// Durações medidas no alvo (task de controle). Publicadas no diagnóstico do
// sistema a 1 Hz; os máximos são zerados a cada relatório.
static std::atomic<uint32_t> control_work_us{0};
static std::atomic<uint32_t> control_work_max_us{0};
static std::atomic<uint32_t> foc_work_us{0};
static std::atomic<uint32_t> foc_work_max_us{0};
// Período do tick de controle (FOC + LQR). O padrão é 500 us (2 kHz); builds de
// bancada podem ampliar via -D CONTROL_TICK_US=<us> para comparar taxas.
#ifndef CONTROL_TICK_US
#define CONTROL_TICK_US 500
#endif
static constexpr int64_t control_tick_us = CONTROL_TICK_US;
// Rajada de telemetria de alta taxa: um quadro por tick do FOC por 2 s após o
// comando BURST. A fila absorve o intervalo entre o FOC (2 kHz) e a UART; se
// encher, o quadro é descartado e a lacuna de sequence fica visível na bancada.
static constexpr int64_t burst_duration_us = 2000000;
static constexpr UBaseType_t burst_queue_depth = 16;
static std::atomic<uint32_t> burst_dropped{0};

// Converte um float para a largura int16 do protocolo, com saturação.
static int16_t wire_milli(float value, double scale)
{
    if (!std::isfinite(value))
        return 0;
    const double scaled = std::clamp(value * scale, -32768.0, 32767.0);
    return static_cast<int16_t>(std::lround(scaled));
}
// Campos de 32 bits da rajada: os tetos da bancada não cabem em 16 bits.
static int32_t wire_wide(float value, double scale)
{
    if (!std::isfinite(value))
        return 0;
    const double scaled = std::clamp(value * scale, -2147483648.0, 2147483647.0);
    return static_cast<int32_t>(std::lround(scaled));
}
static constexpr const char * settings_key = "settings_v11";
static constexpr const char * alignment_key = "motor_align_v1";
static const char * balance_key(ReadMode mode)
{
    return mode == ReadMode::ANALOG ? "balance_adc_v1" : "balance_i2c_v1";
}

struct SettingsReply
{
    uint32_t request_id;
    BenchSettings settings;
    bool applied;
    SettingsAction action = SettingsAction::SET;
    MotorAlignment alignment{};
    BalanceCalibration balance{};
    uint32_t balance_generation = 0;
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

    if (error != ESP_ERR_NVS_NOT_FOUND)
        ESP_LOGW("MAIN",
                 "Registro %s inválido ou incompatível (%s); usando valores iniciais",
                 settings_key,
                 esp_err_to_name(error));

    return settings;
}

static void acquisition_tick(void * argument)
{
    xTaskNotifyGive(static_cast<TaskHandle_t>(argument));

    // A mesma referência de 1 ms retoma apenas um envio parcial, sem polling ativo.
    if (bench_tx_pending.load(std::memory_order_relaxed))
        xTaskNotifyGive(bench_task_handle);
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

    while (true)
    {
        bool reply_pending = false;
        SettingsReply pending_reply{};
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
            pending_reply = {command.request_id, settings, applied};
            reply_pending = true;
        }

        int64_t now_us = esp_timer_get_time();
        if (now_us >= next_motor_us)
        {
            advance_acquisition_deadline(
              now_us, settings.motor_period_us, next_motor_us, samples.motor_missed_periods);
            samples.motor = motor_encoder.read_angle();
            // Não reter o ângulo do motor durante a leitura do outro encoder.
            ++samples.sequence;
            xQueueOverwrite(latest_samples, &samples);
        }

        now_us = esp_timer_get_time();

        if (now_us >= next_pendulum_us)
        {
            advance_acquisition_deadline(now_us,
                                         settings.pendulum_period_us,
                                         next_pendulum_us,
                                         samples.pendulum_missed_periods);
            samples.pendulum = pendulum_encoder.read_angle();
            ++samples.sequence;
            xQueueOverwrite(latest_samples, &samples);
        }

        // Em taxas altas a conferência de CONF roda depois das duas leituras:
        // ela custa ~330 us e, no início do passe, deslocaria o timestamp da
        // amostra e encostaria na guarda de 1,5 período.
        motor_encoder.service_config();
        pendulum_encoder.service_config();

        // Abaixo de 2 ms a referência I2C de comparação também sai do passe. A
        // leitura acontece só quando a folga até o próximo prazo comporta a
        // transação; a amostra seguinte já leva o resultado em cache.
        now_us = esp_timer_get_time();
        const int64_t next_encoder_us =
          next_motor_us < next_pendulum_us ? next_motor_us : next_pendulum_us;
        motor_encoder.service_reference(now_us, next_encoder_us);
        now_us = esp_timer_get_time();
        pendulum_encoder.service_reference(now_us, next_encoder_us);

        if (reply_pending)
            xQueueOverwrite(acquisition_replies, &pending_reply);

        now_us = esp_timer_get_time();

        if (settings.telemetry_enabled && now_us >= next_telemetry_us)
        {
            advance_acquisition_deadline(now_us,
                                         settings.telemetry_period_ms * 1000,
                                         next_telemetry_us,
                                         telemetry_missed_periods);
            telemetry_sequence += telemetry_missed_periods + 1;
            telemetry_missed_periods = 0;
            const TelemetryFrame frame{samples, telemetry_sequence, now_us};
            xQueueOverwrite(telemetry_frames, &frame);
        }

        // Esperar o prazo mais próximo, descontando o trabalho já executado.
        // A grade periódica de 1 ms arredondava a espera para o próximo tick,
        // somando até 1 ms de atraso a uma aquisição configurada para 2 ms.
        const int64_t wait_us = acquisition_wait_us(esp_timer_get_time(),
                                                    next_motor_us,
                                                    next_pendulum_us,
                                                    next_telemetry_us,
                                                    settings.telemetry_enabled);
        ESP_ERROR_CHECK(esp_timer_start_once(timer, wait_us));
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
}

static void control_tick(void * argument)
{
    xTaskNotifyGive(static_cast<TaskHandle_t>(argument));
}

static void IRAM_ATTR control_task(void *)
{
    BenchSettings settings = initial_settings;
    Controller controller;
    MotorDriver motor_driver;
    controller.apply_settings(settings);
    BalanceCalibration saved_balance[2] = {initial_balance[0], initial_balance[1]};
    controller.restore_balance(saved_balance[static_cast<unsigned>(settings.read_mode)]);
    BalanceCalibration submitted_balance;
    unsigned submitted_balance_mode = 0;
    uint32_t balance_generation = 0, balance_pending_generation = 0;
    esp_err_t last_balance_save_error = ESP_OK;
    bool balance_save_requested = false;
    esp_err_t driver_error = motor_driver.init(settings);
    const bool driver_initialized = driver_error == ESP_OK;
    if (driver_initialized)
        motor_driver.restore_alignment(initial_alignment);
    bool applying_settings = false;
    bool stop_inhibit = false;
    // P7: a primeira leitura depois de aplicar ajustes pode esperar ~2 ms pelo
    // primeiro frame do ADC contínuo. Esse pico não é trabalho do tick e não
    // pode virar máximo do diagnóstico; ignorar a medição por 2 ticks.
    unsigned work_measure_skip_ticks = 0;
    // Armar mantém a ponte ligada com alvo zero; o LQR só aplica torque quando habilitado.
    bool armed = false;
    EncoderSamples samples;
    // Depois de aplicar ajustes, a primeira amostra publicada antes da troca
    // não pode entrar no estimador: comparada com a amostra de 1 ms do conjunto
    // novo, ela dispararia a falha 4 de temporização.
    int64_t controller_not_before_us = 0;
    uint32_t missed_periods = 0;
    int64_t last_wake_us = 0;
    int64_t next_telemetry_us = 0;
    int64_t burst_end_us = 0;
    uint32_t burst_sequence = 0;
    esp_timer_create_args_t timer_config{};
    timer_config.callback = control_tick;
    timer_config.arg = xTaskGetCurrentTaskHandle();
    timer_config.dispatch_method = ESP_TIMER_TASK;
    timer_config.name = "foc_tick";
    timer_config.skip_unhandled_events = true;
    esp_timer_handle_t timer = nullptr;
    ESP_ERROR_CHECK(esp_timer_create(&timer_config, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, control_tick_us));

    while (true)
    {
        const int64_t work_started_us = esp_timer_get_time();
        int64_t now_us = work_started_us;
        const bool lqr_was_enabled = controller.get_state().enabled;
        const bool motor_was_active = motor_driver.is_enabled() || motor_driver.is_calibrating();
        if (balance_pending_generation != 0 &&
            balance_save_completed.load(std::memory_order_acquire) == balance_pending_generation)
        {
            last_balance_save_error = balance_save_error.load(std::memory_order_relaxed);
            if (last_balance_save_error == ESP_OK)
            {
                saved_balance[submitted_balance_mode] = submitted_balance;
                balance_save_requested = false;
                if (submitted_balance_mode == static_cast<unsigned>(settings.read_mode))
                    controller.restore_balance(submitted_balance);
            }
            balance_pending_generation = 0;
        }
        if (stop_requested.exchange(false))
        {
            stop_inhibit = true;
            controller.disable();
            motor_driver.disable();
            armed = false;
        }
        SettingsReply reply;
        if (xQueueReceive(acquisition_replies, &reply, 0) == pdTRUE)
        {
            if (reply.applied)
                settings = reply.settings;
            else
                motor_driver.cancel_settings();
            // Mesmo uma tentativa rejeitada reinicia a estimação, sempre desarmada.
            controller.apply_settings(settings);
            controller.restore_balance(saved_balance[static_cast<unsigned>(settings.read_mode)]);
            motor_driver.apply_settings(settings);
            controller_not_before_us = now_us;
            if (driver_initialized)
                driver_error = ESP_OK;
            applying_settings = false;
            // Recomeça a janela de máxima: o pico da primeira leitura do ADC
            // contínuo (até ~2 ms) não pertence ao regime de trabalho medido.
            control_work_max_us.store(0, std::memory_order_relaxed);
            foc_work_max_us.store(0, std::memory_order_relaxed);
            work_measure_skip_ticks = 2;
            xQueueSend(settings_replies, &reply, 0);
        }
        if (!applying_settings)
        {
            xQueuePeek(latest_samples, &samples, 0);
            now_us =
              esp_timer_get_time();  // O timestamp publicado no outro núcleo já pode ter avançado.
            if (samples.motor.time_us > controller_not_before_us &&
                samples.pendulum.time_us > controller_not_before_us)
                controller.update(samples, now_us);
        }
        SettingsCommand command;
        if (xQueueReceive(control_commands, &command, 0) == pdTRUE)
        {
            bool applied = false;
            if (command.action == SettingsAction::SET)
            {
                if (!applying_settings)
                {
                    controller.disable();
                    motor_driver.disable();
                    armed = false;
                    applied = (!driver_initialized ||
                               motor_driver.prepare_settings(command.settings) == ESP_OK) &&
                              xQueueSend(settings_commands, &command, 0) == pdTRUE;
                    if (!applied)
                        motor_driver.cancel_settings();
                    applying_settings = applied;
                }
            }
            else if (command.action == SettingsAction::BURST)
            {
                // Janela curta de alta taxa: não mexe no acionamento nem nos
                // ajustes, só liga o envio de um quadro por tick do FOC. A
                // bancada desliga a telemetria de ângulos durante a rajada.
                burst_end_us = now_us + burst_duration_us;
                burst_sequence = 0;
                xQueueReset(burst_frames);
                applied = true;
            }
            else if (command.action == SettingsAction::DISABLE ||
                     command.action == SettingsAction::SAVE)
            {
                if (command.action == SettingsAction::DISABLE)
                    stop_inhibit = false;
                controller.disable();
                motor_driver.disable();
                armed = false;
                if (driver_initialized && driver_error != ESP_OK)
                {
                    motor_driver.apply_settings(settings);
                    driver_error = ESP_OK;
                }
                applied = true;
            }
            else if (!applying_settings && !stop_inhibit && driver_error == ESP_OK &&
                     !balance_save_requested && balance_pending_generation == 0)
            {
                if (command.action == SettingsAction::ENABLE)
                {
                    applied =
                      now_us - last_heartbeat_us.load() <= settings.command_timeout_ms * 1000LL &&
                      !motor_driver.is_calibrating() && controller.enable() &&
                      motor_driver.enable();
                    // O LQR passou a comandar o torque; armar deixou de ser o modo.
                    armed = false;
                    if (!applied)
                    {
                        controller.disable();
                        motor_driver.disable();
                    }
                }
                else if (command.action == SettingsAction::ARM)
                {
                    controller.disable();
                    applied =
                      now_us - last_heartbeat_us.load() <= settings.command_timeout_ms * 1000LL &&
                      !motor_driver.is_calibrating() && motor_driver.arm();
                    armed = applied;
                    if (!applied)
                        motor_driver.disable();
                }
                else if (command.action == SettingsAction::MOTOR)
                {
                    controller.disable();
                    armed = false;
                    applied = now_us - last_heartbeat_us.load() <= settings.command_timeout_ms * 1000LL &&
                              motor_driver.command_motion(command.motor, samples.motor, now_us);
                    if (!applied)
                        motor_driver.disable();
                }
                else
                {
                    armed = false;
                    controller.disable();
                    motor_driver.disable();
                    if (command.action == SettingsAction::CALIBRATE)
                        applied = motor_driver.calibrate(samples.motor, now_us);
                    else if (command.action == SettingsAction::MEASURE_RL)
                        applied = motor_driver.measure_rl(samples.motor, now_us);
                    else if (command.action == SettingsAction::TEST_DRIVE)
                        applied = motor_driver.test_drive(samples.motor, now_us);
                    else if (command.action == SettingsAction::MEASURE_KV)
                        applied = motor_driver.measure_kv(samples.motor, now_us);
                    else if (command.action == SettingsAction::SPIN)
                        applied = motor_driver.spin(samples.motor, now_us);
                }
            }
            if (command.action != SettingsAction::SET || !applied)
            {
                if (!applied && command.action == SettingsAction::ENABLE)
                    next_telemetry_us = 0;  // Publicar a causa atual da recusa.
                reply = {command.request_id, settings, applied, command.action};
                if (command.action == SettingsAction::SAVE)
                {
                    reply.alignment = motor_driver.get_alignment();
                    reply.balance = controller.get_balance_calibration();
                    if (reply.balance.version == 1)
                        reply.balance_generation = balance_generation + 1;
                }
                if (xQueueSend(settings_replies, &reply, 0) == pdTRUE && reply.balance_generation != 0)
                {
                    balance_pending_generation = ++balance_generation;
                    submitted_balance = reply.balance;
                    submitted_balance_mode = static_cast<unsigned>(settings.read_mode);
                    balance_save_requested = false;
                }
            }
        }
        now_us = esp_timer_get_time();
        // Armar também mantém a ponte ligada: a perda de conexão precisa desligá-la.
        const bool active = motor_driver.is_enabled() || motor_driver.is_calibrating();
        if (active && now_us - last_heartbeat_us.load() > settings.command_timeout_ms * 1000LL)
        {
            controller.trip(ControlFault::CONNECTION_TIMEOUT);
            motor_driver.disable();
            armed = false;
        }
        if (!controller.get_state().enabled && !armed &&
            motor_driver.get_mode() == MotorMode::DISABLED && motor_driver.is_enabled())
            motor_driver.disable();
        // Sem LQR, o acionamento armado fica com alvo zero.
        if (motor_driver.get_mode() == MotorMode::DISABLED)
            motor_driver.set_torque(controller.get_state().enabled ? controller.get_state().torque_nm
                                                                  : 0.0F);
        if (!applying_settings && driver_error == ESP_OK)
        {
            const int64_t foc_started_us = esp_timer_get_time();
            driver_error = motor_driver.update(samples.motor, now_us);
            const uint32_t foc_elapsed_us =
              static_cast<uint32_t>(esp_timer_get_time() - foc_started_us);
            if (work_measure_skip_ticks == 0)
            {
                foc_work_us.store(foc_elapsed_us, std::memory_order_relaxed);
                if (foc_elapsed_us > foc_work_max_us.load(std::memory_order_relaxed))
                    foc_work_max_us.store(foc_elapsed_us, std::memory_order_relaxed);
            }
            if (driver_error != ESP_OK)
            {
                controller.trip(ControlFault::DRIVER);
                armed = false;
            }
        }
        // Rajada de alta taxa para espectros: corrente de quadratura medida,
        // velocidade bruta do encoder e torque aplicado no tick do FOC.
        if (now_us < burst_end_us)
        {
            const BurstTelemetry burst{
              ++burst_sequence,
              static_cast<uint32_t>(now_us),
              wire_milli(motor_driver.get_current_q_a(), 1000.0),
              wire_wide(motor_driver.get_drive_diagnostic().speed_rad_s, 1000.0),
              // Torque comandado (alvo); a corrente de quadratura acima é a
              // resposta medida que mostra a rampa do alvo no FOC.
              wire_wide(motor_driver.get_torque_nm(), 1000000.0)};
            if (xQueueSend(burst_frames, &burst, 0) != pdTRUE)
                burst_dropped.fetch_add(1, std::memory_order_relaxed);
        }
        if (lqr_was_enabled && !controller.get_state().enabled)
            next_telemetry_us = 0;  // Publicar a primeira causa da parada imediatamente.
        const auto learned_balance = controller.get_balance_calibration();
        const auto & stored_balance = saved_balance[static_cast<unsigned>(settings.read_mode)];
        const bool balance_dirty = learned_balance.version == 1 &&
          (stored_balance.version != 1 || learned_balance.sensor_signature != stored_balance.sensor_signature ||
           learned_balance.reference_mdeg != stored_balance.reference_mdeg);
        if (motor_was_active && !motor_driver.is_enabled() && !motor_driver.is_calibrating() &&
            balance_dirty && balance_pending_generation == 0)
            balance_save_requested = true;
        if (balance_save_requested && balance_pending_generation == 0 &&
            !motor_driver.is_enabled() && !motor_driver.is_calibrating() &&
            motor_driver.get_drive_diagnostic().enable_level == 0)
        {
            // A gravação ocorre na task serial, somente com a ponte desligada.
            // Não persistir outros ajustes da sessão ao salvar a referência.
            SettingsReply save{0, settings, true, SettingsAction::SAVE_BALANCE};
            save.balance = learned_balance;
            save.balance_generation = balance_generation + 1;
            if (xQueueSend(settings_replies, &save, 0) == pdTRUE)
            {
                balance_pending_generation = ++balance_generation;
                submitted_balance = learned_balance;
                submitted_balance_mode = static_cast<unsigned>(settings.read_mode);
                balance_save_requested = false;
            }
        }
        if (now_us >= next_telemetry_us)
        {
            MotorDiagnostic diagnostic = motor_driver.get_diagnostic();
            if (!driver_initialized)
            {
                diagnostic.time_us = now_us;
                diagnostic.fault = MotorFault::NOT_READY;
                diagnostic.error = driver_error;
            }
            const ControlFrame frame{now_us,
                                     controller.get_state(),
                                     motor_driver.is_calibrating(),
                                     motor_driver.is_calibrated(),
                                     driver_error,
                                     motor_driver.get_target_current_a(),
                                     motor_driver.get_current_d_a(),
                                     motor_driver.get_current_q_a(),
                                     missed_periods,
                                     motor_driver.get_identification(),
                                     diagnostic,
                                     motor_driver.get_drive_diagnostic(),
                                     motor_driver.get_motion_command(),
                                     motor_driver.get_position_rad(),
                                     motor_driver.get_speed_rad_s(),
                                     motor_driver.get_torque_nm(),
                                     static_cast<uint8_t>(balance_pending_generation != 0 ? 3 :
                                       balance_dirty ? (last_balance_save_error != ESP_OK ? 4 : 2) :
                                       learned_balance.version == 1 ? 1 : 0),
                                     last_balance_save_error};
            xQueueOverwrite(control_frames, &frame);
            next_telemetry_us = now_us + 50000;  // Estado e identificação a 20 Hz.
        }
        if (work_measure_skip_ticks == 0)
        {
            const uint32_t control_elapsed_us =
              static_cast<uint32_t>(esp_timer_get_time() - work_started_us);
            control_work_us.store(control_elapsed_us, std::memory_order_relaxed);
            if (control_elapsed_us > control_work_max_us.load(std::memory_order_relaxed))
                control_work_max_us.store(control_elapsed_us, std::memory_order_relaxed);
        }
        else
            --work_measure_skip_ticks;
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        // Contagem por tempo absoluto: skip_unhandled_events coalesce os ticks
        // atrasados, então notifications-1 subconta. O intervalo real entre
        // despertadas diz quantos períodos do FOC foram pulados.
        const int64_t wake_us = esp_timer_get_time();
        if (last_wake_us != 0)
        {
            const int64_t elapsed_us = wake_us - last_wake_us;
            if (elapsed_us > control_tick_us * 3 / 2)
            {
                const uint32_t skipped = static_cast<uint32_t>(elapsed_us / control_tick_us) - 1;
                missed_periods += skipped;
                if (skipped > 4 && active)
                {
                    controller.trip(ControlFault::CONTROL_TIMING);
                    motor_driver.disable();
                    armed = false;
                    next_telemetry_us = 0;
                }
            }
        }
        last_wake_us = wake_us;
    }
}

static void bench_link_task(void *)
{
    constexpr uart_port_t uart = static_cast<uart_port_t>(CONFIG_ESP_CONSOLE_UART_NUM);
    SerialCommandParser parser;
    BenchSettings settings = initial_settings;
    bool awaiting_settings = false;
    uint32_t pending_request_id = 0;
    int64_t next_status_us = 0;
    unsigned status_step = 0;
    ControlFrame control_frame;
    unsigned control_status_step = 0;
    bool telemetry_turn = true;
    // Buffer de uma única task; armazenamento estático preserva a margem da pilha.
    static uint8_t incoming[serial_packet_capacity]{};
    std::size_t received = 0;
    std::size_t consumed = 0;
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
            if (reply.action == SettingsAction::SAVE_BALANCE)
            {
                const auto error = nvs_manager.save_blob(balance_key(reply.settings.read_mode),
                                                         &reply.balance, sizeof(reply.balance));
                balance_save_error.store(error, std::memory_order_relaxed);
                balance_save_completed.store(reply.balance_generation, std::memory_order_release);
                continue;
            }
            settings = reply.settings;
            if (reply.action == SettingsAction::SAVE && reply.applied)
            {
                // Gravar primeiro o alinhamento. Sua assinatura impede usá-lo
                // com ajustes incompatíveis se faltar energia entre os commits.
                esp_err_t error = nvs_manager.save_blob(alignment_key, &reply.alignment, sizeof(reply.alignment));
                if (error == ESP_OK && reply.balance.version == 1)
                    error = nvs_manager.save_blob(balance_key(settings.read_mode), &reply.balance, sizeof(reply.balance));
                if (error == ESP_OK)
                    error = nvs_manager.save_blob(settings_key, &settings, sizeof(settings));
                reply.applied = error == ESP_OK;
                if (reply.balance_generation != 0)
                {
                    balance_save_error.store(error, std::memory_order_relaxed);
                    balance_save_completed.store(reply.balance_generation, std::memory_order_release);
                }
            }
            outgoing = encode_settings(static_cast<uint8_t>(reply.action),
                                       reply.request_id,
                                       reply.applied ? 0 : 3,
                                       settings);
            if (reply.request_id == pending_request_id)
                awaiting_settings = false;
            status_step = 0;
        }
        else
        {
            // Ler em bloco evita chamar o driver UART para cada byte do heartbeat.
            // Processar um comando por passagem, conservando o restante do bloco.
            if (consumed == received)
            {
                const int count = uart_read_bytes(uart, incoming, sizeof(incoming), 0);
                ESP_ERROR_CHECK(count < 0 ? ESP_FAIL : ESP_OK);
                received = static_cast<std::size_t>(count);
                consumed = 0;
            }
            for (std::size_t index = 0; index < serial_packet_capacity; ++index)
            {
                if (consumed == received)
                    break;

                SettingsCommand command;

                if (!parser.feed(incoming[consumed++], command))
                    continue;

                uint8_t status = 0;
                if (command.action == SettingsAction::HEARTBEAT)
                {
                    last_heartbeat_us.store(esp_timer_get_time());
                    break;  // Sem resposta: evita concorrer com pedidos da interface.
                }
                if (command.action == SettingsAction::DISABLE)
                    stop_requested.store(true);
                if (awaiting_settings && command.action != SettingsAction::DISABLE)
                    status = 1;
                else if (command.action != SettingsAction::GET)
                {
                    if (command.action == SettingsAction::SET && !valid_settings(command.settings))
                        status = 2;

                    else if (xQueueSend(control_commands, &command, 0) == pdTRUE)
                    {
                        if (command.action != SettingsAction::DISABLE)
                        {
                            awaiting_settings = true;
                            pending_request_id = command.request_id;
                        }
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

        // Sem resposta/ comando pendente, a rajada tem prioridade sobre os
        // diagnósticos periódicos; os passos de status são retomados ao fim.
        BurstTelemetry burst{};
        if (xQueueReceive(burst_frames, &burst, 0) == pdTRUE)
        {
            outgoing = encode_burst(burst);
            continue;
        }

        const int64_t now_us = esp_timer_get_time();
        if (now_us >= next_status_us)
        {
            // Identificação passiva funciona mesmo com o envio de ângulos desativado.
            outgoing = encode_settings(3, 0, 0, settings);
            next_status_us = now_us + 1000000;
            status_step = xQueuePeek(latest_samples, &diagnostic_samples, 0) == pdTRUE ? 1 : 3;
        }
        else if (status_step != 0)
        {
            if (status_step == 3)
            {
                // Uma vez por segundo; não acrescentar leituras ao ciclo FOC.
                const auto bounded_us = [](uint32_t value) {
                    return static_cast<uint16_t>(std::min<uint32_t>(value, 0xFFFF));
                };
                const WireSystemDiagnostic diagnostic{
                  static_cast<uint64_t>(now_us),
                  static_cast<uint8_t>(esp_reset_reason()),
                  static_cast<uint8_t>(esp_rom_get_reset_reason(0)),
                  static_cast<uint8_t>(esp_rom_get_reset_reason(1)),
                  esp_get_free_heap_size(),
                  esp_get_minimum_free_heap_size(),
                  control_task_handle ? uxTaskGetStackHighWaterMark(control_task_handle) : 0,
                  acquisition_task_handle ? uxTaskGetStackHighWaterMark(acquisition_task_handle) : 0,
                  uxTaskGetStackHighWaterMark(nullptr),
                  bounded_us(control_work_us.load(std::memory_order_relaxed)),
                  bounded_us(control_work_max_us.exchange(0, std::memory_order_relaxed)),
                  bounded_us(foc_work_us.load(std::memory_order_relaxed)),
                  bounded_us(foc_work_max_us.exchange(0, std::memory_order_relaxed))};
                outgoing = encode_system_diagnostic(diagnostic);
                status_step = 0;
            }
            else
            {
                const bool motor = status_step == 2;
                outgoing =
                  encode_diagnostic(motor ? diagnostic_samples.motor : diagnostic_samples.pendulum,
                                    diagnostic_samples.read_mode,
                                    motor);
                ++status_step;
            }
        }
        else if (control_status_step == 1)
        {
            outgoing = encode_motor(control_frame.identification, control_frame.time_us);
            control_status_step = 2;
        }
        else if (control_status_step == 2)
        {
            outgoing = encode_motor_diagnostic(control_frame.motor_diagnostic);
            control_status_step = 3;
        }
        else if (control_status_step == 3)
        {
            outgoing = encode_motor_drive(control_frame.motor_drive_diagnostic);
            control_status_step = 4;
        }
        else if (control_status_step == 4)
        {
            outgoing = encode_current_sense(control_frame.motor_diagnostic);
            control_status_step = 5;
        }
        else if (control_status_step == 5)
        {
            outgoing = encode_inductance(control_frame.motor_diagnostic);
            control_status_step = 6;
        }
        else if (control_status_step == 6)
        {
            outgoing = encode_motion(control_frame);
            control_status_step = 7;
        }
        else if (control_status_step == 7)
        {
            outgoing = encode_balance(control_frame);
            control_status_step = 0;
            telemetry_turn = true;
        }
        else
        {
            TelemetryFrame frame;
            // Um lote novo de diagnósticos não pode impedir o envio de ângulos
            // quando o lote anterior demorou mais que o período do controle.
            const bool angle_ready =
              telemetry_turn && xQueueReceive(telemetry_frames, &frame, 0) == pdTRUE;
            if (!angle_ready)
            {
                if (xQueueReceive(control_frames, &control_frame, 0) == pdTRUE)
                {
                    outgoing = encode_control(control_frame);
                    control_status_step = 1;
                    continue;
                }
                if (xQueueReceive(telemetry_frames, &frame, pdMS_TO_TICKS(10)) != pdTRUE)
                    continue;
            }
            outgoing = encode_telemetry(frame);
            telemetry_turn = false;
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
    for (const auto mode : {ReadMode::ANALOG, ReadMode::I2C})
    {
        auto & calibration = initial_balance[static_cast<unsigned>(mode)];
        size_t size = sizeof(calibration);
        if (nvs_manager.load_blob(balance_key(mode), &calibration, size) != ESP_OK || size != sizeof(calibration))
            calibration = {};
    }
    size_t alignment_size = sizeof(initial_alignment);
    if (nvs_manager.load_blob(alignment_key, &initial_alignment, alignment_size) != ESP_OK ||
        alignment_size != sizeof(initial_alignment))
        initial_alignment = {};
    latest_samples = xQueueCreate(1, sizeof(EncoderSamples));
    telemetry_frames = xQueueCreate(1, sizeof(TelemetryFrame));
    settings_commands = xQueueCreate(1, sizeof(SettingsCommand));
    settings_replies = xQueueCreate(4, sizeof(SettingsReply));
    control_commands = xQueueCreate(4, sizeof(SettingsCommand));
    acquisition_replies = xQueueCreate(1, sizeof(SettingsReply));
    control_frames = xQueueCreate(1, sizeof(ControlFrame));
    burst_frames = xQueueCreate(burst_queue_depth, sizeof(BurstTelemetry));

    ESP_ERROR_CHECK(latest_samples == nullptr || telemetry_frames == nullptr ||
                        settings_commands == nullptr || settings_replies == nullptr ||
                        control_commands == nullptr || acquisition_replies == nullptr ||
                        control_frames == nullptr || burst_frames == nullptr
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

    ESP_ERROR_CHECK(motor_encoder.init(motor_config, adc_handle, initial_settings, true));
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

    // Quadros maiores e commits NVS compartilham esta task. Os 4 KiB anteriores
    // esgotaram a pilha na placa; manter margem também durante a gravação.
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(
                      bench_link_task, "bench_link", 8192, nullptr, 2, &bench_task_handle, 0) ==
                        pdPASS
                      ? ESP_OK
                      : ESP_ERR_NO_MEM);

    ESP_ERROR_CHECK(
      xTaskCreatePinnedToCore(control_task, "control", 6144, nullptr, 10, &control_task_handle, 1) == pdPASS
        ? ESP_OK
        : ESP_ERR_NO_MEM);

    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(
                      acquisition_task, "acquisition", 6144, nullptr, 10, &acquisition_task_handle, 0) == pdPASS
                      ? ESP_OK
                      : ESP_ERR_NO_MEM);
}
