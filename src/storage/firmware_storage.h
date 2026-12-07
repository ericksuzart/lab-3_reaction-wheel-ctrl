#pragma once

#include <array>

#include "storage/NVSManager.h"
#include "telemetry/bench_link.h"

struct FirmwareSettings
{
    BenchSettings settings;
    MotorAlignment alignment;
    std::array<BalanceCalibration, 2> balance{};
};

// Lê os registros no boot e atende gravações solicitadas pelo enlace.
class FirmwareStorage final : public BenchLinkStore
{
   public:
    FirmwareSettings load();
    esp_err_t save_blob(const char * key, const void * data, std::size_t length) override;

   private:
    BenchSettings load_settings();
    NVSManager nvs_manager{"pendulum"};
};
