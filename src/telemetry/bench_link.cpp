#include "bench_link.h"

#include <esp_rom_sys.h>
#include <esp_system.h>
#include <esp_timer.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>

#include "telemetry/serial_protocol.h"

// A task serial também grava na NVS; manter o buffer de leitura fora da pilha
// preserva a margem medida na placa. Só esta task usa a UART de console.
static uint8_t incoming[serial_packet_capacity]{};

/**
 * @brief Limita o tempo de execução à largura do campo de diagnóstico.
 * @param value Duração medida em microssegundos.
 * @return Duração em microssegundos, limitada a 65535.
 */
static uint16_t bounded_diagnostic_us(uint32_t value)
{
    return static_cast<uint16_t>(std::min<uint32_t>(value, 0xFFFF));
}

/**
 * @brief Constrói o estado do enlace a partir das dependências do boot.
 * @param configuration Filas, atômicos, armazenamento e ajustes iniciais.
 */
BenchLink::BenchLink(const BenchLinkConfig & configuration)
: config(&configuration), settings(configuration.settings)
{
}

/**
 * @brief Atende uma pendência do laço serial, na ordem de prioridade.
 * @details Retoma o envio parcial, atende confirmações, lê a UART e só então
 * publica calibração, rajada, status periódico e relatórios de controle.
 * @param uart Porta serial da bancada.
 */
void BenchLink::process_pending(uart_port_t uart)
{
    if (transmit_pending(uart))
        return;
    if (handle_settings_reply())
        return;
    if (handle_serial_command(uart) && outgoing.length != 0)
        return;
    if (outgoing.length != 0)
        return;
    if (publish_calibration_frame())
        return;
    if (publish_burst_frame())
        return;
    if (publish_periodic_status())
        return;
    publish_control_report();
}

/**
 * @brief Continua a transmissão pendente sem esperar a UART esvaziar.
 * @details Copia apenas o que cabe no FIFO; se ainda restar quadro, sinaliza o
 * envio pendente, espera a notificação de 10 ms e retorna ao laço. A aquisição
 * também notifica esta task enquanto houver envio pendente.
 * @param uart Porta serial da bancada.
 * @return Verdadeiro quando ainda há bytes a transmitir.
 */
bool BenchLink::transmit_pending(uart_port_t uart)
{
    if (sent >= outgoing.length)
    {
        outgoing.length = sent = 0;
        return false;
    }

    const int written = uart_tx_chars(
      uart, reinterpret_cast<const char *>(outgoing.data + sent), outgoing.length - sent);
    ESP_ERROR_CHECK(written < 0 ? ESP_FAIL : ESP_OK);
    sent += static_cast<std::size_t>(written);
    if (sent < outgoing.length)
    {
        config->atomics.bench_tx_pending->store(true, std::memory_order_relaxed);
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
        return true;
    }

    config->atomics.bench_tx_pending->store(false, std::memory_order_relaxed);
    outgoing.length = sent = 0;
    return false;
}

/**
 * @brief Publica o erro de gravação antes de sinalizar a geração concluída.
 * @param generation Geração do pedido de gravação.
 * @param error Código de erro da operação.
 */
void BenchLink::publish_balance_save(uint32_t generation, esp_err_t error)
{
    config->atomics.balance_save_error->store(error, std::memory_order_relaxed);
    config->atomics.balance_save_completed->store(generation, std::memory_order_release);
}

/**
 * @brief Grava somente a referência de equilíbrio pedida pelo controle.
 * @param reply Resposta com registro, modo e geração da gravação.
 */
void BenchLink::persist_balance_reference(const SettingsReply & reply)
{
    const esp_err_t error = config->store->save_blob(
      balance_key(reply.settings.read_mode), &reply.balance, sizeof(reply.balance));
    publish_balance_save(reply.balance_generation, error);
}

/**
 * @brief Aplica a calibração do encoder e publica o conjunto ativo.
 * @param reply Resposta com os ajustes calculados.
 */
void BenchLink::publish_calibration_reply(const SettingsReply & reply)
{
    settings = reply.settings;
    if (!reply.applied)
        return;
    // A calibração só aplica na RAM; a NVS muda exclusivamente no comando SAVE.
    EncoderCalibrationResult result{ESP_OK};
    xQueueOverwrite(config->queues.calibration_results, &result);
    // O conjunto calculado vira o ativo na interface sem um GET extra.
    outgoing = encode_settings(static_cast<uint8_t>(SettingsAction::STATUS),
                               0,
                               static_cast<uint8_t>(ReplyStatus::OK),
                               settings);
}

/**
 * @brief Grava alinhamento, referência e ajustes na ordem que protege o boot.
 * @param[in,out] reply Resposta com alinhamento, registro e geração.
 * @param settings Conjunto ativo já atualizado.
 */
void BenchLink::persist_session_settings(SettingsReply & reply, const BenchSettings & settings)
{
    // Gravar primeiro o alinhamento. Sua assinatura impede usá-lo
    // com ajustes incompatíveis se faltar energia entre os commits.
    esp_err_t error =
      config->store->save_blob(config->alignment_key, &reply.alignment, sizeof(reply.alignment));
    if (error == ESP_OK && reply.balance.valid == 1)
        error = config->store->save_blob(
          balance_key(settings.read_mode), &reply.balance, sizeof(reply.balance));
    if (error == ESP_OK)
        error = config->store->save_blob(config->settings_key, &settings, sizeof(settings));
    reply.applied = error == ESP_OK;
    if (reply.balance_generation != 0)
        publish_balance_save(reply.balance_generation, error);
}

/**
 * @brief Trata uma resposta do controle, inclusive gravação e calibração.
 * @return Verdadeiro quando a resposta consumiu a passagem.
 */
bool BenchLink::handle_settings_reply()
{
    SettingsReply reply;
    if (xQueueReceive(config->queues.settings_replies, &reply, 0) != pdTRUE)
        return false;

    if (reply.action == SettingsAction::SAVE_BALANCE)
    {
        persist_balance_reference(reply);
        return true;
    }

    if (reply.calibration)
    {
        publish_calibration_reply(reply);
        return true;
    }

    settings = reply.settings;
    if (reply.action == SettingsAction::SAVE && reply.applied)
        persist_session_settings(reply, settings);
    const auto status = reply.applied ? ReplyStatus::OK : ReplyStatus::REJECTED;
    outgoing = encode_settings(
      static_cast<uint8_t>(reply.action), reply.request_id, static_cast<uint8_t>(status), settings);
    if (reply.request_id == pending_request_id)
        awaiting_settings = false;
    periodic_report = PeriodicReport::IDLE;
    return true;
}

/**
 * @brief Lê e encaminha um comando da bancada, ou registra heartbeat.
 * @details DISABLE não espera o pedido pendente e sinaliza a parada imediata;
 * comandos com pedido pendente são recusados com BUSY, exceto um novo DISABLE.
 * @param uart Porta serial da bancada.
 * @return Verdadeiro quando um comando completo foi lido.
 */
bool BenchLink::handle_serial_command(uart_port_t uart)
{
    SettingsCommand command;
    if (!read_serial_command(uart, command))
        return false;

    const auto action = command.action;
    if (action == SettingsAction::HEARTBEAT)
    {
        // Sem resposta para não concorrer com pedidos da interface.
        config->atomics.last_heartbeat_us->store(esp_timer_get_time());
        return true;
    }

    if (action == SettingsAction::DISABLE)
        config->atomics.stop_requested->store(true);

    bool reply_now = true;
    bool busy = awaiting_settings && action != SettingsAction::DISABLE;
    bool invalid = false;
    if (!busy && action != SettingsAction::GET)
    {
        invalid = action == SettingsAction::SET && !valid_settings(command.settings);
        if (!invalid && xQueueSend(config->queues.control_commands, &command, 0) == pdTRUE)
        {
            if (action != SettingsAction::DISABLE)
            {
                awaiting_settings = true;
                pending_request_id = command.request_id;
            }
            reply_now = false;
        }
        else if (!invalid)
            busy = true;
    }
    auto status = busy      ? ReplyStatus::BUSY
                  : invalid ? ReplyStatus::INVALID_SETTINGS
                            : ReplyStatus::OK;
    if (reply_now)
        outgoing = encode_settings(
          static_cast<uint8_t>(action), command.request_id, static_cast<uint8_t>(status), settings);
    return true;
}

/**
 * @brief Lê blocos da UART e entrega até um comando válido por passagem.
 * @param uart Porta serial configurada para a bancada.
 * @param[out] command Comando decodificado quando o retorno é verdadeiro.
 * @return Verdadeiro quando o parser aceita um comando completo.
 */
bool BenchLink::read_serial_command(uart_port_t uart, SettingsCommand & command)
{
    if (consumed == received)
    {
        const int count = uart_read_bytes(uart, incoming, sizeof(incoming), 0);
        ESP_ERROR_CHECK(count < 0 ? ESP_FAIL : ESP_OK);
        received = static_cast<std::size_t>(count);
        consumed = 0;
    }
    while (consumed != received)
    {
        if (parser.feed(incoming[consumed++], command))
            return true;
    }
    return false;
}

/**
 * @brief Publica o próximo status de calibração disponível.
 * @return Verdadeiro quando um quadro foi montado.
 */
bool BenchLink::publish_calibration_frame()
{
    EncoderCalibrationStatus status;
    if (xQueueReceive(config->queues.calibration_frames, &status, 0) != pdTRUE)
        return false;
    outgoing = encode_calibration(status, esp_timer_get_time());
    return true;
}

/**
 * @brief Publica o próximo quadro de rajada disponível.
 * @return Verdadeiro quando um quadro foi montado.
 */
bool BenchLink::publish_burst_frame()
{
    BurstTelemetry burst{};
    if (xQueueReceive(config->queues.burst_frames, &burst, 0) != pdTRUE)
        return false;
    outgoing = encode_burst(burst);
    return true;
}

/**
 * @brief Publica o status periódico e os diagnósticos de encoder/sistema.
 * @details A cada segundo publica os ajustes ativos e encadeia, nas passagens
 * seguintes, os diagnósticos da haste, do motor e do sistema. A identificação
 * passiva funciona mesmo com o envio de ângulos desativado.
 * @return Verdadeiro quando um quadro foi montado.
 */
bool BenchLink::publish_periodic_status()
{
    const int64_t now_us = esp_timer_get_time();
    if (now_us >= next_status_us)
    {
        outgoing = encode_settings(static_cast<uint8_t>(SettingsAction::STATUS),
                                   0,
                                   static_cast<uint8_t>(ReplyStatus::OK),
                                   settings);
        next_status_us = now_us + 1000000;
        periodic_report =
          xQueuePeek(config->queues.latest_samples, &diagnostic_samples, 0) == pdTRUE
            ? PeriodicReport::PENDULUM
            : PeriodicReport::SYSTEM;
        return true;
    }

    if (periodic_report == PeriodicReport::IDLE)
        return false;

    if (periodic_report == PeriodicReport::SYSTEM)
    {
        // Uma vez por segundo; não acrescentar leituras ao ciclo FOC.
        const TaskHandle_t control_handle =
          config->control_task_handle != nullptr ? *config->control_task_handle : nullptr;
        const TaskHandle_t acquisition_handle =
          config->acquisition_task_handle != nullptr ? *config->acquisition_task_handle : nullptr;
        const WireSystemDiagnostic diagnostic{
          static_cast<uint64_t>(now_us),
          static_cast<uint8_t>(esp_reset_reason()),
          static_cast<uint8_t>(esp_rom_get_reset_reason(0)),
          static_cast<uint8_t>(esp_rom_get_reset_reason(1)),
          esp_get_free_heap_size(),
          esp_get_minimum_free_heap_size(),
          control_handle ? uxTaskGetStackHighWaterMark(control_handle) : 0,
          acquisition_handle ? uxTaskGetStackHighWaterMark(acquisition_handle) : 0,
          uxTaskGetStackHighWaterMark(nullptr),
          bounded_diagnostic_us(config->atomics.control_work_us->load(std::memory_order_relaxed)),
          bounded_diagnostic_us(
            config->atomics.control_work_max_us->exchange(0, std::memory_order_relaxed)),
          bounded_diagnostic_us(config->atomics.foc_work_us->load(std::memory_order_relaxed)),
          bounded_diagnostic_us(
            config->atomics.foc_work_max_us->exchange(0, std::memory_order_relaxed))};
        outgoing = encode_system_diagnostic(diagnostic);
        periodic_report = PeriodicReport::IDLE;
        return true;
    }

    const bool motor = periodic_report == PeriodicReport::MOTOR;
    outgoing = encode_diagnostic(motor ? diagnostic_samples.motor : diagnostic_samples.pendulum,
                                 diagnostic_samples.read_mode,
                                 motor);
    periodic_report = motor ? PeriodicReport::SYSTEM : PeriodicReport::MOTOR;
    return true;
}

/**
 * @brief Alterna os quadros de controle, movimento e ângulos.
 * @details Um lote de diagnóstico do controle (7 quadros) é seguido por um
 * quadro de ângulos; quando não há ângulo pronto, espera até 10 ms por um.
 */
void BenchLink::publish_control_report()
{
    switch (control_report)
    {
        case ControlReport::IDENTIFICATION:
            outgoing = encode_motor(control_frame.identification, control_frame.time_us);
            control_report = ControlReport::DRIVER;
            break;
        case ControlReport::DRIVER:
            outgoing = encode_motor_diagnostic(control_frame.motor_diagnostic);
            control_report = ControlReport::BRIDGE;
            break;
        case ControlReport::BRIDGE:
            outgoing = encode_motor_drive(control_frame.motor_drive_diagnostic);
            control_report = ControlReport::CURRENT;
            break;
        case ControlReport::CURRENT:
            outgoing = encode_current_sense(control_frame.motor_diagnostic);
            control_report = ControlReport::INDUCTANCE;
            break;
        case ControlReport::INDUCTANCE:
            outgoing = encode_inductance(control_frame.motor_diagnostic);
            control_report = ControlReport::MOTION;
            break;
        case ControlReport::MOTION:
            outgoing = encode_motion(control_frame);
            control_report = ControlReport::BALANCE;
            break;
        case ControlReport::BALANCE:
            outgoing = encode_balance(control_frame);
            control_report = ControlReport::IDLE;
            angles_first = true;
            break;
        case ControlReport::IDLE:
        {
            TelemetryFrame frame;
            // Depois de um lote, dê aos ângulos a primeira oportunidade de envio.
            const bool angle_ready =
              angles_first && xQueueReceive(config->queues.telemetry_frames, &frame, 0) == pdTRUE;
            if (!angle_ready)
            {
                if (xQueueReceive(config->queues.control_frames, &control_frame, 0) == pdTRUE)
                {
                    outgoing = encode_control(control_frame);
                    control_report = ControlReport::IDENTIFICATION;
                    break;
                }
                if (xQueueReceive(config->queues.telemetry_frames, &frame, pdMS_TO_TICKS(10)) !=
                    pdTRUE)
                    break;
            }
            outgoing = encode_telemetry(frame);
            angles_first = false;
            break;
        }
    }
}
