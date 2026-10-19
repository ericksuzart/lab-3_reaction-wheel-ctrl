#include "NVSManager.h"

#include <nvs.h>
#include <nvs_flash.h>

NVSManager::NVSManager(const char * namespace_name) : namespace_name(namespace_name)
{
}

esp_err_t NVSManager::init()
{
    // Não apagar calibrações existentes para recuperar falhas de inicialização.
    initialization_error = nvs_flash_init();
    return initialization_error;
}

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
