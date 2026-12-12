/* Host stand-in for the parts of Arduino-ESP32 + FreeRTOS the joint-link
 * firmware uses. Implemented in sim_platform.cpp. Not a general emulator. */
#pragma once

#include <climits>
#include <cmath>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>

#define IRAM_ATTR
#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define MSBFIRST 1

typedef std::string String;

void     pinMode(int pin, int mode);
void     digitalWrite(int pin, int level);
uint32_t millis(void);
void     delay(uint32_t ms);
void     delayMicroseconds(uint32_t us);

/* ---- FreeRTOS subset ---- */
typedef int      BaseType_t;
typedef unsigned UBaseType_t;
typedef uint32_t TickType_t;
#define pdTRUE  1
#define pdFALSE 0
#define portMAX_DELAY 0xFFFFFFFFu
#define configMAX_PRIORITIES 25

struct SimTask;
typedef SimTask *TaskHandle_t;
BaseType_t xTaskCreate(void (*fn)(void *), const char *name, uint32_t stack, void *arg,
                       UBaseType_t prio, TaskHandle_t *out);
BaseType_t xTaskCreatePinnedToCore(void (*fn)(void *), const char *name, uint32_t stack,
                                   void *arg, UBaseType_t prio, TaskHandle_t *out, int core);
uint32_t ulTaskNotifyTake(BaseType_t clear_on_exit, TickType_t wait);
void     vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t *woken);

struct SimQueue;
typedef SimQueue *QueueHandle_t;
QueueHandle_t xQueueCreate(UBaseType_t length, UBaseType_t item_size);
BaseType_t    xQueueSend(QueueHandle_t q, const void *item, TickType_t wait);
BaseType_t    xQueueReceive(QueueHandle_t q, void *item, TickType_t wait);

struct portMUX_TYPE { std::mutex mtx; };
#define portMUX_INITIALIZER_UNLOCKED {}
#define portENTER_CRITICAL(mux) (mux)->mtx.lock()
#define portEXIT_CRITICAL(mux) (mux)->mtx.unlock()

/* ---- esp_err ---- */
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
const char *esp_err_to_name(esp_err_t e);

/* ---- Serial / ESP ---- */
class LogSerial {
public:
    explicit LogSerial(const char *tag) : tag_(tag) {}
    void begin(unsigned long) {}
    void setTxTimeoutMs(uint32_t) {}
    int  printf(const char *fmt, ...);
    void println(const char *s = "");
    void print(const char *s);
private:
    void emit(const char *s);
    const char *tag_;
    std::string line_;
    std::mutex  mtx_;
};
extern LogSerial Serial;

struct EspClass { void restart(); };
extern EspClass ESP;
