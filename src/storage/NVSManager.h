#pragma once

#include <esp_err.h>

#include <cstddef>

// O boot lê; depois, somente bench_link_task usa este gerenciador.
class NVSManager
{
   public:
    // Ciclo de vida e registros binários.
    explicit NVSManager(const char * namespace_name);
    esp_err_t init();
    esp_err_t load_blob(const char * key, void * data, size_t & length) const;
    esp_err_t save_blob(const char * key, const void * data, size_t length) const;

   private:
    const char * namespace_name;  // Namespace da partição de persistência.
    esp_err_t initialization_error = ESP_ERR_INVALID_STATE;  // Resultado de init().
};
