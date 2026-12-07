#include "firmware_storage.h"

#include <esp_log.h>
#include <nvs.h>

/**
 * @brief Lê e valida os ajustes ao iniciar a placa.
 * @return Ajustes persistidos válidos ou o conjunto inicial do firmware.
 */
BenchSettings FirmwareStorage::load_settings()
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
    const esp_err_t error = nvs_manager.load_blob(firmware_settings_key, &stored, size);

    if (error == ESP_OK && size == sizeof(stored) && valid_settings(stored))
        return stored;

    if (error != ESP_ERR_NVS_NOT_FOUND)
        ESP_LOGW("MAIN",
                 "Registro %s inválido ou incompatível (%s); usando valores iniciais",
                 firmware_settings_key,
                 esp_err_to_name(error));

    return settings;
}

/**
 * @brief Recupera os ajustes, alinhamento e referências dos dois modos de leitura.
 * @return Registros de inicialização, com valores padrão onde a leitura falhou.
 */
FirmwareSettings FirmwareStorage::load()
{
    FirmwareSettings initial;
    initial.settings = load_settings();
    for (const auto mode : {ReadMode::ANALOG, ReadMode::I2C})
    {
        auto & calibration = initial.balance[balance_calibration_slot(mode)];
        size_t size = sizeof(calibration);
        if (nvs_manager.load_blob(balance_key(mode), &calibration, size) != ESP_OK ||
            size != sizeof(calibration))
            calibration = {};
    }
    size_t alignment_size = sizeof(initial.alignment);
    if (nvs_manager.load_blob(firmware_alignment_key, &initial.alignment, alignment_size) !=
          ESP_OK ||
        alignment_size != sizeof(initial.alignment))
        initial.alignment = {};
    return initial;
}

/**
 * @brief Grava um registro solicitado pela task serial.
 * @param key Chave do registro na NVS.
 * @param data Dados binários a gravar.
 * @param length Comprimento em bytes.
 * @return ESP_OK ou erro de abertura, escrita ou confirmação da NVS.
 */
esp_err_t FirmwareStorage::save_blob(const char * key, const void * data, std::size_t length)
{
    return nvs_manager.save_blob(key, data, length);
}
