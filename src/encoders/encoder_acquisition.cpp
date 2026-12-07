#include "encoder_acquisition.h"

#include "encoders/acquisition_schedule.h"

/**
 * @brief Associa os dois encoders e a calibração à task de aquisição.
 * @param shared Recursos de comunicação com as outras tasks.
 * @param motor Driver do encoder do motor.
 * @param pendulum Driver do encoder da haste.
 * @param calibration Coletor de calibração dos encoders.
 */
EncoderAcquisition::EncoderAcquisition(const FirmwareChannels & shared,
                                       AS5600_driver & motor,
                                       AS5600_driver & pendulum,
                                       EncoderCalibration & calibration)
: channels(shared),
  motor_encoder(motor),
  pendulum_encoder(pendulum),
  encoder_calibration(calibration)
{
}

/**
 * @brief Acorda a aquisição e retoma uma transmissão serial parcial pendente.
 * @param argument Instância que possui o timer.
 */
void EncoderAcquisition::acquisition_tick(void * argument)
{
    const auto & acquisition = *static_cast<EncoderAcquisition *>(argument);
    xTaskNotifyGive(acquisition.task_handle);

    // O vencimento do próximo prazo de aquisição/telemetria também retoma um
    // envio serial parcial, sem polling ativo.
    if (acquisition.channels.bench_tx_pending.load(std::memory_order_relaxed))
        xTaskNotifyGive(acquisition.channels.bench_task_handle);
}

/**
 * @brief Publica o ângulo recém-lido antes de atender o próximo encoder.
 * @param encoder Driver do encoder a ser lido.
 * @param[out] sample Destino do ângulo recém-lido.
 */
void EncoderAcquisition::publish_angle(AS5600_driver & encoder, AngleSample & sample)
{
    sample = encoder.read_angle();
    ++samples.sequence;
    xQueueOverwrite(channels.queues.latest_samples, &samples);
}

/**
 * @brief Prepara e aplica o mesmo conjunto aos dois encoders.
 * @details Cada driver recebe só o canal já resolvido: a escolha dos campos e
 * das fases de manutenção pertence ao módulo de configuração da bancada.
 * @param requested Conjunto candidato.
 * @return Verdadeiro quando os dois encoders confirmaram a preparação.
 */
bool EncoderAcquisition::apply_encoder_settings(const BenchSettings & requested)
{
    const EncoderSettings motor_settings = motor_encoder_settings(requested);
    const EncoderSettings pendulum_settings = pendulum_encoder_settings(requested);
    if (motor_encoder.prepare_settings(motor_settings) != ESP_OK ||
        pendulum_encoder.prepare_settings(pendulum_settings) != ESP_OK)
    {
        motor_encoder.cancel_settings();
        pendulum_encoder.cancel_settings();
        return false;
    }
    motor_encoder.commit_settings(motor_settings);
    pendulum_encoder.commit_settings(pendulum_settings);
    settings = requested;
    return true;
}

/**
 * @brief Publica o último estado da calibração para a task serial.
 */
void EncoderAcquisition::publish_calibration_status()
{
    const EncoderCalibrationStatus status = encoder_calibration.get_status();
    xQueueOverwrite(channels.queues.calibration_frames, &status);
}

/**
 * @brief Define os prazos iniciais e cria o timer de disparo único da aquisição.
 * @param initial_settings Ajustes carregados no boot.
 */
void EncoderAcquisition::init(const BenchSettings & initial_settings)
{
    settings = initial_settings;
    samples.read_mode = settings.read_mode;
    next_motor_us = next_pendulum_us = next_telemetry_us = esp_timer_get_time();
    task_handle = xTaskGetCurrentTaskHandle();
    esp_timer_create_args_t timer_config{};
    timer_config.callback = acquisition_tick;
    timer_config.arg = this;
    timer_config.dispatch_method = ESP_TIMER_TASK;
    timer_config.name = "encoder_tick";
    timer_config.skip_unhandled_events = true;
    ESP_ERROR_CHECK(esp_timer_create(&timer_config, &timer));
}

/**
 * @brief Aplica um conjunto recebido e prepara a resposta adiada.
 */
void EncoderAcquisition::receive_settings_command()
{
    SettingsCommand command;
    if (xQueueReceive(channels.settings_commands, &command, 0) != pdTRUE)
        return;

    // Preparar recursos dos dois antes de alterar o conjunto ativo.
    const bool applied = apply_encoder_settings(command.settings);
    if (applied)
    {
        samples.read_mode = settings.read_mode;
        next_motor_us = next_pendulum_us = next_telemetry_us = esp_timer_get_time();
        telemetry_missed_periods = 0;
        // Descarta um quadro anterior à troca, inclusive ao desativar telemetria.
        xQueueReset(channels.queues.telemetry_frames);
    }
    pending_reply = {command.request_id, settings, applied};
    reply_pending = true;
}

/**
 * @brief Inicia ou cancela a coleta de calibração pedida pela bancada.
 */
void EncoderAcquisition::receive_calibration_command()
{
    EncoderCalibrationSignal signal;
    if (xQueueReceive(channels.calibration_commands, &signal, 0) != pdTRUE)
        return;

    switch (signal.request.action)
    {
        case CalibrationAction::CANCEL:
            encoder_calibration.cancel();
            break;
        case CalibrationAction::FINISH:
            if (encoder_calibration.is_collecting())
                encoder_calibration.request_finish();
            else
            {
                SettingsReply reply{0, settings, false, SettingsAction::CALIBRATION};
                reply.calibration = true;
                xQueueOverwrite(channels.acquisition_replies, &reply);
            }
            break;
        case CalibrationAction::START:
            if (!encoder_calibration.start(signal.request, settings, esp_timer_get_time()))
            {
                SettingsReply reply{0, settings, false, SettingsAction::CALIBRATION};
                reply.calibration = true;
                xQueueOverwrite(channels.acquisition_replies, &reply);
            }
            break;
    }
    next_calibration_status_us = 0;
    publish_calibration_status();
}

/**
 * @brief Confirma o resultado da aplicação da calibração.
 */
void EncoderAcquisition::receive_calibration_result()
{
    EncoderCalibrationResult result;
    if (xQueueReceive(channels.queues.calibration_results, &result, 0) == pdTRUE &&
        encoder_calibration.confirm_applied(result.error) != EncoderCalibration::Event::NONE)
        publish_calibration_status();
}

/**
 * @brief Executa a manutenção de configuração e referência dos encoders.
 */
void EncoderAcquisition::service_encoders() const
{
    // Em taxas altas a conferência de CONF roda depois das duas leituras:
    // ela custa ~330 us e, no início do passe, deslocaria o timestamp da
    // amostra e encostaria na guarda de 1,5 período do filtro angular.
    motor_encoder.service_config();
    pendulum_encoder.service_config();

    // Abaixo de 2 ms a referência I2C de comparação também sai do passe. A
    // leitura acontece só quando a folga até o próximo prazo comporta a
    // transação; a amostra seguinte já leva o resultado em cache.
    int64_t now_us = esp_timer_get_time();
    const int64_t next_encoder_us =
      next_motor_us < next_pendulum_us ? next_motor_us : next_pendulum_us;
    motor_encoder.service_reference(now_us, next_encoder_us);
    now_us = esp_timer_get_time();
    pendulum_encoder.service_reference(now_us, next_encoder_us);
}

/**
 * @brief Renova a referência I2C do encoder em calibração antes da amostra.
 * @details A coleta da curva usa a referência I2C como ângulo verdadeiro e
 * rejeita amostras com mais de 5 ms de atraso; a leitura normal é a 10 Hz para
 * não deslocar a grade de aquisição. Durante a calibração o motor está
 * desarmado, então uma transação extra por passe não atrapalha o controle.
 */
void EncoderAcquisition::refresh_calibration_reference()
{
    if (!encoder_calibration.is_collecting())
        return;
    const int64_t now_us = esp_timer_get_time();
    if (encoder_calibration.encoder() == CalibrationEncoder::MOTOR)
        motor_encoder.service_reference(now_us, 0, true);
    else
        pendulum_encoder.service_reference(now_us, 0, true);
}

/**
 * @brief Avança a coleta de calibração e aplica o conjunto calculado.
 */
void EncoderAcquisition::update_calibration()
{
    const int64_t now_us = esp_timer_get_time();
    if (encoder_calibration.is_collecting())
    {
        const auto event = encoder_calibration.update(samples, now_us);
        if (event == EncoderCalibration::Event::READY)
        {
            const bool applied = apply_encoder_settings(encoder_calibration.proposed_settings());
            samples.read_mode = settings.read_mode;
            // A calibração só aplica na RAM; a gravação é exclusiva do SAVE.
            SettingsReply reply{0, settings, applied, SettingsAction::SET};
            reply.calibration = true;
            xQueueOverwrite(channels.acquisition_replies, &reply);
            if (applied)
            {
                next_motor_us = next_pendulum_us = next_telemetry_us = now_us;
                telemetry_missed_periods = 0;
                xQueueReset(channels.queues.telemetry_frames);
            }
            else
                encoder_calibration.confirm_applied(ESP_ERR_INVALID_STATE);
            publish_calibration_status();
        }
        else if (event == EncoderCalibration::Event::FAILED)
        {
            SettingsReply reply{0, settings, false, SettingsAction::CALIBRATION};
            reply.calibration = true;
            xQueueOverwrite(channels.acquisition_replies, &reply);
            publish_calibration_status();
        }
    }
    if (encoder_calibration.is_active() && now_us >= next_calibration_status_us)
    {
        publish_calibration_status();
        next_calibration_status_us = now_us + 100000;
    }
}

/**
 * @brief Envia a resposta de ajustes que ficou pendente na passagem.
 */
void EncoderAcquisition::publish_pending_reply()
{
    if (reply_pending)
    {
        xQueueOverwrite(channels.acquisition_replies, &pending_reply);
        reply_pending = false;
    }
}

/**
 * @brief Publica um quadro de telemetria quando o período vence.
 */
void EncoderAcquisition::publish_telemetry()
{
    const int64_t now_us = esp_timer_get_time();
    if (settings.telemetry_enabled && now_us >= next_telemetry_us)
    {
        advance_acquisition_deadline(
          now_us, settings.telemetry_period_ms * 1000, next_telemetry_us, telemetry_missed_periods);
        telemetry_sequence += telemetry_missed_periods + 1;
        telemetry_missed_periods = 0;
        const TelemetryFrame frame{samples, telemetry_sequence, now_us};
        xQueueOverwrite(channels.queues.telemetry_frames, &frame);
    }
}

/**
 * @brief Espera o próximo prazo de aquisição ou telemetria.
 */
void EncoderAcquisition::wait_for_next_acquisition() const
{
    const int64_t wait_us = acquisition_wait_us(esp_timer_get_time(),
                                                next_motor_us,
                                                next_pendulum_us,
                                                next_telemetry_us,
                                                settings.telemetry_enabled);
    ESP_ERROR_CHECK(esp_timer_start_once(timer, wait_us));
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
}

/**
 * @brief Atende um passe de aquisição em ordem de leitura, manutenção e publicação.
 */
void EncoderAcquisition::step()
{
    receive_settings_command();
    receive_calibration_command();
    receive_calibration_result();
    refresh_calibration_reference();

    int64_t now_us = esp_timer_get_time();
    if (now_us >= next_motor_us)
    {
        advance_acquisition_deadline(
          now_us, settings.motor_period_us, next_motor_us, samples.motor_missed_periods);
        publish_angle(motor_encoder, samples.motor);
    }

    now_us = esp_timer_get_time();
    if (now_us >= next_pendulum_us)
    {
        advance_acquisition_deadline(
          now_us, settings.pendulum_period_us, next_pendulum_us, samples.pendulum_missed_periods);
        publish_angle(pendulum_encoder, samples.pendulum);
    }

    service_encoders();
    update_calibration();
    publish_pending_reply();
    publish_telemetry();
}
