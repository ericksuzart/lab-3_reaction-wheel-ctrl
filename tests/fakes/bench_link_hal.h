#pragma once

#include <cassert>
#include <cstddef>
#include <cstdint>

#include "esp_idf.h"

// Interface mínima do SDK usada pelo módulo do enlace nos testes nativos:
// FreeRTOS, UART de console, relógio e diagnósticos do sistema. As funções são
// definidas pelo harness de cada teste; este header só declara os tipos.
using UBaseType_t = unsigned;
using TaskHandle_t = void *;
using uart_port_t = int;

constexpr int pdFALSE = 0;
constexpr int portMAX_DELAY = -1;

#define pdMS_TO_TICKS(ms) (ms)
#define ESP_ERROR_CHECK(error) assert((error) == ESP_OK)

int xQueueSend(QueueHandle_t queue, const void * item, int wait_ticks);
int xQueueReceive(QueueHandle_t queue, void * item, int wait_ticks);
int xQueueOverwrite(QueueHandle_t queue, const void * item);
int xQueueReset(QueueHandle_t queue);
int ulTaskNotifyTake(int clear_on_exit, int ticks_to_wait);
UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t task);
int uart_read_bytes(uart_port_t uart, void * buffer, std::size_t length, int wait_ticks);
int uart_tx_chars(uart_port_t uart, const char * data, std::size_t length);
int esp_reset_reason();
int esp_rom_get_reset_reason(int cpu);
uint32_t esp_get_free_heap_size();
uint32_t esp_get_minimum_free_heap_size();
