#include "control_loop.h"

#include <esp_task_wdt.h>
#include <freertos/task.h>

#include <algorithm>
#include <cmath>

#include "encoders/angle_math.h"
#include "encoders/encoder_calibration.h"
#include "storage/firmware_storage.h"

/**
 * @brief Associa o laço de controle às filas e aos sinais da bancada.
 * @param shared Recursos de comunicação com as outras tasks.
 */
ControlLoop::ControlLoop(FirmwareChannels & shared) : channels(shared)
{
}

/**
 * @brief Notifica a tarefa que executa o próximo ciclo de controle.
 * @param argument Handle da tarefa a notificar.
 */
static void control_tick(void * argument)
{
    xTaskNotifyGive(static_cast<TaskHandle_t>(argument));
}

/**
 * @brief Executa o ensaio pedido depois de desarmar a ponte.
 * @param action Identificador da ação pedida pela bancada.
 * @param motor Controlador que executa o ensaio.
 * @param sample Amostra angular usada na operação.
 * @param now_us Instante atual em microssegundos.
 * @return Verdadeiro se o ensaio foi aceito pelo driver.
 */
static bool start_motor_test(SettingsAction action,
                             MotorController & motor,
                             const AngleSample & sample,
                             int64_t now_us)
{
    switch (action)
    {
        case SettingsAction::CALIBRATE:
            return motor.calibrate(sample, now_us);
        case SettingsAction::MEASURE_RL:
            return motor.measure_rl(sample, now_us);
        case SettingsAction::TEST_DRIVE:
            return motor.test_drive(sample, now_us);
        case SettingsAction::MEASURE_KV:
            return motor.measure_kv(sample, now_us);
        case SettingsAction::SPIN:
            return motor.spin(sample, now_us);
        default:
            return false;
    }
}

/**
 * @brief Inicializa o controlador, o eixo e o timer periódico.
 * @param initial Ajustes e calibrações carregados no boot.
 */
void ControlLoop::init(const FirmwareSettings & initial)
{
    settings = initial.settings;
    controller.apply_settings(settings);
    saved_balance = initial.balance;
    controller.restore_balance(saved_balance[balance_calibration_slot(settings.read_mode)]);

    driver_error = motor.init(settings);
    driver_initialized = driver_error == ESP_OK;
    const bool aligned = driver_initialized && motor.restore_alignment(initial.alignment);
    if (aligned && settings.lqr_angle_gain_micro != 0 && settings.torque_constant_unm_a > 0)
        autonomous_lqr = AutonomousLqr::WAITING_FOR_LIFT;

    esp_timer_create_args_t timer_config{};
    timer_config.callback = control_tick;
    timer_config.arg = xTaskGetCurrentTaskHandle();
    timer_config.dispatch_method = ESP_TIMER_TASK;
    timer_config.name = "foc_tick";
    timer_config.skip_unhandled_events = true;
    ESP_ERROR_CHECK(esp_timer_create(&timer_config, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, control_tick_us));
}

/**
 * @brief Confirma a gravação da referência de equilíbrio pedida anteriormente.
 */
inline void ControlLoop::complete_balance_save()
{
    if (balance_pending_generation == 0 ||
        channels.balance_save_completed.load(std::memory_order_acquire) !=
          balance_pending_generation)
        return;

    last_balance_save_error = channels.balance_save_error.load(std::memory_order_relaxed);
    if (last_balance_save_error == ESP_OK)
    {
        saved_balance[submitted_balance_mode] = submitted_balance;
        balance_save_requested = false;
        if (submitted_balance_mode == balance_calibration_slot(settings.read_mode))
            controller.restore_balance(submitted_balance);
    }
    balance_pending_generation = 0;
}

/**
 * @brief Atende um pedido de parada imediata da bancada.
 */
inline void ControlLoop::handle_stop_request()
{
    if (!channels.stop_requested.exchange(false))
        return;

    stop_inhibit = true;
    autonomous_lqr = AutonomousLqr::INHIBITED;
    if (calibration_active)
    {
        request_calibration_cancel();
        calibration_active = false;
    }
    controller.disable();
    motor.disable();
    armed = false;
}

/**
 * @brief Aplica a resposta da aquisição, inclusive um conjunto calibrado.
 * @param now_us Instante do início do ciclo.
 */
IRAM_ATTR void ControlLoop::handle_acquisition_reply(int64_t now_us)
{
    SettingsReply reply;
    if (xQueueReceive(channels.acquisition_replies, &reply, 0) != pdTRUE)
        return;

    if (reply.calibration)
    {
        // O conjunto calculado só pode ser aplicado com a ponte desligada.
        controller.disable();
        motor.disable();
        armed = false;
        calibration_active = false;
    }
    if (reply.applied)
        settings = reply.settings;
    else
        motor.cancel_settings();

    // Mesmo uma tentativa rejeitada reinicia a estimação, sempre desarmada.
    controller.apply_settings(settings);
    controller.restore_balance(saved_balance[balance_calibration_slot(settings.read_mode)]);
    motor.apply_settings(settings);
    controller_not_before_us = now_us;
    if (driver_initialized)
        driver_error = ESP_OK;
    applying_settings = false;
    // Recomeça a janela de máxima: o pico da primeira leitura do ADC
    // contínuo (até ~2 ms) não pertence ao regime de trabalho medido.
    channels.control_work_max_us.store(0, std::memory_order_relaxed);
    channels.foc_work_max_us.store(0, std::memory_order_relaxed);
    work_measure_skip_ticks = 2;

    if (!reply.calibration)
    {
        xQueueSend(channels.queues.settings_replies, &reply, 0);
    }
    else if (reply.applied && xQueueSend(channels.queues.settings_replies, &reply, 0) != pdTRUE)
    {
        EncoderCalibrationResult result{ESP_ERR_TIMEOUT};
        xQueueOverwrite(channels.queues.calibration_results, &result);
    }
}

/**
 * @brief Verifica se o link ainda está dentro do timeout de comando.
 * @param now_us Instante atual.
 * @return Verdadeiro se o último heartbeat é recente o bastante.
 */
inline bool ControlLoop::heartbeat_ok(int64_t now_us) const
{
    const int64_t received_us = channels.last_heartbeat_us.load();
    return received_us != 0 && now_us - received_us <= settings.command_timeout_ms * 1000LL;
}

/**
 * @brief Habilita o LQR e a ponte, desarmando ambos em caso de recusa.
 * @return Verdadeiro se o LQR e a ponte foram habilitados.
 */
bool ControlLoop::enable_lqr()
{
    const bool applied = !motor.is_calibrating() && controller.enable() && motor.enable();
    armed = false;
    if (!applied)
    {
        controller.disable();
        motor.disable();
    }
    return applied;
}

/**
 * @brief Captura a haste levantada manualmente na janela de equilíbrio.
 * @param now_us Instante atual em microssegundos.
 */
IRAM_ATTR void ControlLoop::try_autonomous_lqr(int64_t now_us)
{
    const auto & control = controller.get_state();
    if (!control.ready || control.fault != ControlFault::NONE || driver_error != ESP_OK ||
        stop_inhibit)
    {
        capture_since_us = 0;
        return;
    }

    constexpr float lift_angle_rad = static_cast<float>(10.0 * M_PI / 180.0);
    const float reference_rad = control.balance_validated_reference_rad;
    const float error_rad = std::abs(angle_difference(control.pendulum_angle_rad, reference_rad));
    const float raw_error_rad =
      std::abs(angle_difference(samples.pendulum.raw_angle_rad, reference_rad));
    if (autonomous_lqr == AutonomousLqr::WAITING_FOR_LIFT)
    {
        if (error_rad >= lift_angle_rad && raw_error_rad >= lift_angle_rad)
            autonomous_lqr = AutonomousLqr::WAITING_FOR_CAPTURE;
        return;
    }

    constexpr float capture_angle_rad = static_cast<float>(3.0 * M_PI / 180.0);
    constexpr float capture_speed_rad_s = 0.5F;
    constexpr int64_t capture_duration_us = 100000;
    const float angle_limit_rad = std::min(
      capture_angle_rad, settings.pendulum_limit_mdeg * static_cast<float>(M_PI / 360000.0));
    if (error_rad > angle_limit_rad || !(raw_error_rad <= angle_limit_rad) ||
        std::abs(control.pendulum_speed_rad_s) > capture_speed_rad_s ||
        std::abs(control.wheel_speed_rad_s) > settings.wheel_limit_mrad_s * 0.001F ||
        !std::isfinite(samples.motor.raw_angle_rad) || !motor.current_offsets_ready())
    {
        capture_since_us = 0;
        return;
    }

    // Os dois encoders precisam publicar durante a janela de captura.
    const int64_t sample_us = std::min(samples.pendulum.time_us, samples.motor.time_us);
    if (capture_since_us == 0)
        capture_since_us = now_us;
    if (sample_us - capture_since_us < capture_duration_us || channels.stop_requested.load())
        return;

    autonomous_lqr = enable_lqr() ? AutonomousLqr::ACTIVE : AutonomousLqr::INHIBITED;
    next_telemetry_us = 0;
}

/**
 * @brief Prepara um novo conjunto de ajustes e o envia à aquisição.
 * @param command Comando SET recebido.
 * @return Verdadeiro se a preparação e o envio foram aceitos.
 */
inline bool ControlLoop::prepare_settings_command(const SettingsCommand & command)
{
    if (applying_settings || calibration_active)
        return false;

    controller.disable();
    motor.disable();
    armed = false;
    const bool applied =
      (!driver_initialized || motor.prepare_settings(command.settings) == ESP_OK) &&
      xQueueSend(channels.settings_commands, &command, 0) == pdTRUE;
    if (!applied)
        motor.cancel_settings();
    applying_settings = applied;
    return applied;
}

/**
 * @brief Inicia ou cancela uma calibração de encoder.
 * @param command Comando de calibração.
 * @param now_us Instante atual.
 * @return Verdadeiro se o comando foi aceito.
 */
inline bool ControlLoop::handle_calibration_command(const SettingsCommand & command, int64_t now_us)
{
    EncoderCalibrationSignal signal;
    signal.request = command.calibration;

    switch (command.calibration.action)
    {
        case CalibrationAction::START:
        {
            if (applying_settings || stop_inhibit || driver_error != ESP_OK ||
                balance_save_requested || balance_pending_generation != 0 || calibration_active ||
                motor.is_calibrating() || motor.is_enabled() || controller.get_state().enabled)
                return false;

            controller.disable();
            motor.disable();
            armed = false;
            if (command.calibration.encoder == CalibrationEncoder::MOTOR &&
                !motor.spin(samples.motor, now_us))
                return false;

            if (xQueueOverwrite(channels.calibration_commands, &signal) != pdTRUE)
            {
                motor.disable();
                return false;
            }
            calibration_active = true;
            next_telemetry_us = 0;
            return true;
        }

        case CalibrationAction::FINISH:
            // A coleta continua ativa; só a aquisição pode fechá-la.
            if (!calibration_active)
                return false;
            return xQueueOverwrite(channels.calibration_commands, &signal) == pdTRUE;

        case CalibrationAction::CANCEL:
            request_calibration_cancel();
            calibration_active = false;
            controller.disable();
            motor.disable();
            armed = false;
            return true;
    }
    return false;
}

/**
 * @brief Executa DISABLE/SAVE: cancela ensaio, desarma e tenta reaplicar o driver.
 * @return Sempre verdadeiro.
 */
bool ControlLoop::handle_save_or_disable()
{
    if (calibration_active)
    {
        request_calibration_cancel();
        calibration_active = false;
    }
    controller.disable();
    motor.disable();
    armed = false;
    if (driver_initialized && driver_error != ESP_OK)
    {
        motor.apply_settings(settings);
        driver_error = ESP_OK;
    }
    return true;
}

/**
 * @brief Executa ENABLE, ARM, MOTOR ou um ensaio de motor.
 * @param command Comando recebido.
 * @param now_us Instante atual.
 * @return Verdadeiro se o comando foi aceito.
 */
IRAM_ATTR bool ControlLoop::handle_active_command(const SettingsCommand & command, int64_t now_us)
{
    // As ações que podem energizar a ponte dependem destas proteções.
    if (applying_settings || calibration_active || stop_inhibit || driver_error != ESP_OK ||
        balance_save_requested || balance_pending_generation != 0)
        return false;

    switch (command.action)
    {
        case SettingsAction::ENABLE:
            if (heartbeat_ok(now_us))
                return enable_lqr();
            armed = false;
            controller.disable();
            motor.disable();
            return false;

        case SettingsAction::ARM:
            controller.disable();
            armed = heartbeat_ok(now_us) && !motor.is_calibrating() && motor.arm();
            if (!armed)
                motor.disable();
            return armed;

        case SettingsAction::MOTOR:
            controller.disable();
            armed = false;
            if (!heartbeat_ok(now_us) ||
                !motor.command_motion(command.motor, samples.motor, now_us))
            {
                motor.disable();
                return false;
            }
            return true;

        default:
            armed = false;
            controller.disable();
            motor.disable();
            return start_motor_test(command.action, motor, samples.motor, now_us);
    }
}

/**
 * @brief Envia a resposta de um comando e registra a geração de gravação.
 * @param command Comando respondido.
 * @param applied Resultado da execução.
 */
inline void ControlLoop::send_command_reply(const SettingsCommand & command, bool applied)
{
    if (!applied && command.action == SettingsAction::ENABLE)
        next_telemetry_us = 0;  // Publicar a causa atual da recusa.

    SettingsReply reply{command.request_id, settings, applied, command.action};
    if (command.action == SettingsAction::SAVE)
    {
        reply.alignment = motor.get_alignment();
        reply.balance = controller.get_balance_calibration();
        if (reply.balance.valid == 1)
            reply.balance_generation = balance_generation + 1;
    }
    if (xQueueSend(channels.queues.settings_replies, &reply, 0) == pdTRUE &&
        reply.balance_generation != 0)
    {
        balance_pending_generation = ++balance_generation;
        submitted_balance = reply.balance;
        submitted_balance_mode = balance_calibration_slot(settings.read_mode);
        balance_save_requested = false;
    }
}

/**
 * @brief Recebe e executa um comando da bancada.
 * @param now_us Instante atual.
 */
IRAM_ATTR void ControlLoop::handle_control_command(int64_t now_us)
{
    SettingsCommand command;
    if (xQueueReceive(channels.queues.control_commands, &command, 0) != pdTRUE)
        return;

    bool applied = false;
    switch (command.action)
    {
        case SettingsAction::SET:
            applied = prepare_settings_command(command);
            break;
        case SettingsAction::BURST:
            burst.start(channels.queues.burst_frames, now_us);
            applied = true;
            break;
        case SettingsAction::CALIBRATION:
            applied = handle_calibration_command(command, now_us);
            break;
        case SettingsAction::DISABLE:
            stop_inhibit = false;
            applied = handle_save_or_disable();
            break;
        case SettingsAction::SAVE:
            applied = handle_save_or_disable();
            break;
        default:
            applied = handle_active_command(command, now_us);
            break;
    }
    if (command.action != SettingsAction::BURST && (applied || !controller.get_state().enabled))
        autonomous_lqr = AutonomousLqr::INHIBITED;
    if (command.action != SettingsAction::SET || !applied)
        send_command_reply(command, applied);
}

/**
 * @brief Desarma acionamentos e calibrações comandados se o heartbeat expirar.
 * @param now_us Instante atual.
 * @return Verdadeiro se o motor estava ativo no início da verificação.
 */
inline bool ControlLoop::handle_connection_timeout(int64_t now_us)
{
    const bool active = motor.is_enabled() || motor.is_calibrating();
    if (autonomous_lqr == AutonomousLqr::ACTIVE || (!active && !calibration_active) ||
        heartbeat_ok(now_us))
        return active;

    if (active)
    {
        controller.trip(ControlFault::CONNECTION_TIMEOUT);
        motor.disable();
        armed = false;
    }
    if (calibration_active)
    {
        request_calibration_cancel();
        calibration_active = false;
    }
    return active;
}

/**
 * @brief Aplica o torque do LQR ou do modo manual e atualiza o FOC.
 * @param now_us Instante atual.
 */
inline void ControlLoop::update_motor(int64_t now_us)
{
    if (!controller.get_state().enabled && !armed &&
        motor.get_motion_command().mode == MotorMode::DISABLED && motor.is_enabled())
        motor.disable();

    // Sem LQR, o acionamento armado fica com alvo zero.
    if (motor.get_motion_command().mode == MotorMode::DISABLED)
        motor.set_torque(controller.get_state().enabled ? controller.get_state().torque_nm : 0.0F);

    if (applying_settings || driver_error != ESP_OK)
        return;

    const int64_t foc_started_us = esp_timer_get_time();
    driver_error = motor.update(samples.motor, now_us);
    const uint32_t foc_elapsed_us = static_cast<uint32_t>(esp_timer_get_time() - foc_started_us);
    if (work_measure_skip_ticks == 0)
    {
        channels.foc_work_us.store(foc_elapsed_us, std::memory_order_relaxed);
        if (foc_elapsed_us > channels.foc_work_max_us.load(std::memory_order_relaxed))
            channels.foc_work_max_us.store(foc_elapsed_us, std::memory_order_relaxed);
    }
    if (driver_error != ESP_OK)
    {
        controller.trip(ControlFault::DRIVER);
        armed = false;
        if (calibration_active)
        {
            request_calibration_cancel();
            calibration_active = false;
        }
    }
}

/**
 * @brief Publica o quadro de controle e identificação a 20 Hz.
 * @param now_us Instante atual.
 * @param learned_balance Referência aprendida neste ciclo.
 * @param balance_dirty Indica diferença em relação à referência gravada.
 */
IRAM_ATTR void ControlLoop::publish_control_frame(int64_t now_us,
                                                  const BalanceCalibration & learned_balance,
                                                  bool balance_dirty)
{
    if (now_us < next_telemetry_us)
        return;

    controller.refresh_telemetry_state();
    MotorDiagnostic diagnostic = motor.get_diagnostic();
    if (!driver_initialized)
    {
        diagnostic.time_us = now_us;
        diagnostic.fault = MotorFault::NOT_READY;
        diagnostic.error = driver_error;
    }
    const ControlFrame frame{
      now_us,
      controller.get_state(),
      motor.is_calibrating(),
      motor.is_calibrated(),
      driver_error,
      motor.get_target_current_a(),
      motor.get_current_d_a(),
      motor.get_current_q_a(),
      missed_periods,
      motor.get_identification(),
      diagnostic,
      motor.get_drive_diagnostic(),
      motor.get_motion_command(),
      motor.get_position_rad(),
      motor.get_speed_rad_s(),
      motor.get_torque_nm(),
      static_cast<uint8_t>(balance_pending_generation != 0 ? 3
                           : balance_dirty ? (last_balance_save_error != ESP_OK ? 4 : 2)
                           : learned_balance.valid == 1 ? 1
                                                        : 0),
      last_balance_save_error};
    xQueueOverwrite(channels.queues.control_frames, &frame);
    next_telemetry_us = now_us + 50000;  // Estado e identificação a 20 Hz.
}

/**
 * @brief Registra a duração do ciclo de controle.
 * @param work_started_us Instante do início do ciclo.
 */
inline void ControlLoop::record_control_work(int64_t work_started_us)
{
    if (work_measure_skip_ticks != 0)
    {
        --work_measure_skip_ticks;
        return;
    }

    const uint32_t control_elapsed_us =
      static_cast<uint32_t>(esp_timer_get_time() - work_started_us);
    channels.control_work_us.store(control_elapsed_us, std::memory_order_relaxed);
    if (control_elapsed_us > channels.control_work_max_us.load(std::memory_order_relaxed))
        channels.control_work_max_us.store(control_elapsed_us, std::memory_order_relaxed);
}

/**
 * @brief Espera o próximo tick e contabiliza períodos perdidos.
 * @param active Indica se o motor estava ativo antes da atualização do FOC.
 */
void IRAM_ATTR ControlLoop::wait_next_tick(bool active)
{
    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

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
                motor.disable();
                armed = false;
                if (calibration_active)
                {
                    request_calibration_cancel();
                    calibration_active = false;
                }
                next_telemetry_us = 0;
            }
        }
    }
    last_wake_us = wake_us;
}

/**
 * @brief Pede à aquisição o cancelamento da coleta em andamento.
 */
inline void ControlLoop::request_calibration_cancel()
{
    EncoderCalibrationSignal signal;
    signal.request.action = CalibrationAction::CANCEL;
    xQueueOverwrite(channels.calibration_commands, &signal);
}

/**
 * @brief Executa um tick de controle, incluindo proteções, FOC e publicação.
 * @return Indica se o motor estava ativo antes da atualização do FOC.
 */
bool IRAM_ATTR ControlLoop::step()
{
    const int64_t work_started_us = esp_timer_get_time();
    int64_t now_us = work_started_us;
    const bool lqr_was_enabled = controller.get_state().enabled;
    const bool motor_was_active = motor.is_enabled() || motor.is_calibrating();

    complete_balance_save();
    handle_stop_request();
    handle_acquisition_reply(now_us);
    if (!applying_settings)
    {
        xQueuePeek(channels.queues.latest_samples, &samples, 0);
        now_us = esp_timer_get_time();
        if (samples.motor.time_us > controller_not_before_us &&
            samples.pendulum.time_us > controller_not_before_us)
            controller.update(samples, now_us);
    }
    handle_control_command(now_us);
    if (autonomous_lqr != AutonomousLqr::INHIBITED && autonomous_lqr != AutonomousLqr::ACTIVE)
        try_autonomous_lqr(now_us);
    now_us = esp_timer_get_time();
    const bool active = handle_connection_timeout(now_us);
    update_motor(now_us);
    if (autonomous_lqr == AutonomousLqr::ACTIVE && !controller.get_state().enabled)
        autonomous_lqr = AutonomousLqr::INHIBITED;
    if (burst.capture_due(now_us))
        burst.publish(channels.queues.burst_frames,
                      channels.burst_dropped,
                      now_us,
                      motor.get_current_q_a(),
                      motor.get_drive_diagnostic().speed_rad_s,
                      motor.get_torque_nm());

    if (lqr_was_enabled && !controller.get_state().enabled)
        next_telemetry_us = 0;  // Publicar a primeira causa da parada.

    const auto learned_balance = controller.get_balance_calibration();
    const auto & stored_balance = saved_balance[balance_calibration_slot(settings.read_mode)];
    const bool balance_dirty =
      learned_balance.valid == 1 &&
      (stored_balance.valid != 1 ||
       learned_balance.sensor_signature != stored_balance.sensor_signature ||
       learned_balance.reference_mdeg != stored_balance.reference_mdeg);
    if (motor_was_active && !motor.is_enabled() && !motor.is_calibrating() && balance_dirty &&
        balance_pending_generation == 0)
        balance_save_requested = true;
    if (balance_save_requested && balance_pending_generation == 0 && !motor.is_enabled() &&
        !motor.is_calibrating() && motor.get_drive_diagnostic().enable_level == 0)
    {
        // A gravação ocorre na task serial, somente com a ponte desligada.
        // Não persistir outros ajustes da sessão ao salvar a referência.
        SettingsReply save{0, settings, true, SettingsAction::SAVE_BALANCE};
        save.balance = learned_balance;
        save.balance_generation = balance_generation + 1;
        if (xQueueSend(channels.queues.settings_replies, &save, 0) == pdTRUE)
        {
            balance_pending_generation = ++balance_generation;
            submitted_balance = learned_balance;
            submitted_balance_mode = balance_calibration_slot(settings.read_mode);
            balance_save_requested = false;
        }
    }

    if (now_us >= next_telemetry_us)
        publish_control_frame(now_us, learned_balance, balance_dirty);
    record_control_work(work_started_us);
    // Alimenta o watchdog no máximo uma vez por segundo: o tick do FOC não
    // paga a chamada em todos os ciclos.
    if (now_us - last_wdt_feed_us >= 1000000)
    {
        esp_task_wdt_reset();
        last_wdt_feed_us = now_us;
    }
    return active;
}
