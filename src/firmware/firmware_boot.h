#pragma once

#include "encoders/AS5600_driver.h"
#include "firmware/firmware_channels.h"

void configure_task_watchdog();
void disable_motor_bridges();
void create_firmware_queues(FirmwareChannels & channels);
void init_encoders(AS5600_driver & motor_encoder,
                   AS5600_driver & pendulum_encoder,
                   const BenchSettings & initial_settings);
void init_bench_link(BenchLinkConfig & config,
                     FirmwareChannels & channels,
                     BenchLinkStore & store,
                     const BenchSettings & initial_settings,
                     uart_port_t uart);
