#include "NVSManager.h"

#include <nvs.h>
#include <nvs_flash.h>

/**
 * @brief Seleciona o namespace usado para os registros da bancada.
 * @param namespace_name Nome do namespace da partição de persistência.
 */
NVSManager::NVSManager(const char * namespace_name) : namespace_name(namespace_name)
{
}

/**
 * @brief Inicializa a partição de persistência e conserva o resultado.
 * @return ESP_OK ou erro de inicialização da NVS.
 */
esp_err_t NVSManager::init()
{
    // Não apagar calibrações existentes para recuperar falhas de inicialização.
    initialization_error = nvs_flash_init();
    return initialization_error;
}

/**
 * @brief Lê um registro binário e informa seu comprimento.
 * @param key Chave do registro na NVS.
 * @param[out] data Buffer que recebe os dados do registro.
 * @param[in,out] length Capacidade do buffer e comprimento efetivo em bytes.
 * @return ESP_OK ou erro de inicialização, chave, argumentos ou leitura.
 */
esp_err_t NVSManager::load_blob(const char * key, void * data, size_t & length) const
{
    if (initialization_error != ESP_OK)
        return initialization_error;

    if (key == nullptr || data == nullptr || length == 0)
        return ESP_ERR_INVALID_ARG;

    nvs_handle_t handle;
    esp_err_t error = nvs_open(namespace_name, NVS_READONLY, &handle);

    if (error != ESP_OK)
        return error;

    error = nvs_get_blob(handle, key, data, &length);
    nvs_close(handle);
    return error;
}

/**
 * @brief Grava e confirma um registro binário na partição.
 * @param key Chave do registro na NVS.
 * @param data Buffer com o conteúdo do registro.
 * @param length Comprimento do registro em bytes.
 * @return ESP_OK após o commit ou erro de inicialização, argumentos ou gravação.
 */
esp_err_t NVSManager::save_blob(const char * key, const void * data, size_t length) const
{
    if (initialization_error != ESP_OK)
        return initialization_error;

    if (key == nullptr || data == nullptr || length == 0)
        return ESP_ERR_INVALID_ARG;

    nvs_handle_t handle;
    esp_err_t error = nvs_open(namespace_name, NVS_READWRITE, &handle);

    if (error != ESP_OK)
        return error;

    error = nvs_set_blob(handle, key, data, length);

    if (error == ESP_OK)
        error = nvs_commit(handle);

    nvs_close(handle);
    return error;
}
