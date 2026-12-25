#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
typedef int esp_err_t;
typedef int BaseType_t;
typedef unsigned UBaseType_t;
typedef uint32_t TickType_t;
typedef uint32_t EventBits_t;
#define BIT0                  1
#define BIT1                  2
#define BIT2                  4
#define BIT3                  8
#define BIT4                  16
#define BIT5                  32
#define BIT6                  64
#define BIT7                  128
#define ESP_OK                0
#define ESP_FAIL              -1
#define ESP_ERR_NO_MEM        0x101
#define ESP_ERR_INVALID_ARG   0x102
#define ESP_ERR_INVALID_STATE 0x103
#define pdTRUE                1
#define pdFALSE               0
#define pdPASS                1
#define portMAX_DELAY         0xffffffffu
#define pdMS_TO_TICKS(x)      ((TickType_t)((x) / 10))
typedef void *TaskHandle_t, *QueueHandle_t, *SemaphoreHandle_t, *EventGroupHandle_t;
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define taskENTER_CRITICAL(x)        ((void)(x))
#define taskEXIT_CRITICAL(x)         ((void)(x))
#define IRAM_ATTR
#define RTC_NOINIT_ATTR  __attribute__((section("rtcmem")))
#define ESP_LOGI(t, ...) ((void)(t))
#define ESP_LOGW(t, ...) hw_log(t, __VA_ARGS__)
#define ESP_LOGE(t, ...) hw_log(t, __VA_ARGS__)
#define ESP_LOGD(t, ...) ((void)(t))
void hw_log(const char *, const char *, ...);
#define ESP_RETURN_ON_ERROR(x, t, ...)                                                                                 \
    do                                                                                                                 \
    {                                                                                                                  \
        esp_err_t e_ = (x);                                                                                            \
        if (e_)                                                                                                        \
            return e_;                                                                                                 \
    } while (0)
#define ESP_RETURN_ON_FALSE(x, e, t, ...)                                                                              \
    do                                                                                                                 \
    {                                                                                                                  \
        if (!(x))                                                                                                      \
            return e;                                                                                                  \
    } while (0)
void vTaskDelay(TickType_t);
void vTaskDelete(void *);
int xTaskCreatePinnedToCore(void (*)(void *), const char *, int, void *, int, TaskHandle_t *, int);
QueueHandle_t xQueueCreate(int, int);
int xQueueSend(QueueHandle_t, const void *, TickType_t);
int xQueueReceive(QueueHandle_t, void *, TickType_t);
void vQueueDelete(QueueHandle_t);
SemaphoreHandle_t xSemaphoreCreateMutex(void);
int xSemaphoreTake(SemaphoreHandle_t, TickType_t);
int xSemaphoreGive(SemaphoreHandle_t);
uint32_t ulTaskNotifyTake(int, TickType_t);
void vTaskNotifyGiveFromISR(TaskHandle_t, BaseType_t *);
EventBits_t xEventGroupSetBits(EventGroupHandle_t, EventBits_t);
EventBits_t xEventGroupClearBits(EventGroupHandle_t, EventBits_t);
int64_t esp_timer_get_time(void);
uint64_t esp_rtc_get_time_us(void);
uint32_t esp_random(void);
uint32_t esp_rom_crc32_le(uint32_t, const uint8_t *, uint32_t);
typedef struct
{
    char version[32];
} esp_app_desc_t;
const esp_app_desc_t *esp_app_get_description(void);
#define ESP_MAC_WIFI_STA 0
int esp_read_mac(uint8_t *, int);
typedef enum
{
    ESP_RST_UNKNOWN,
    ESP_RST_POWERON,
    ESP_RST_SW,
    ESP_RST_BROWNOUT
} esp_reset_reason_t;
esp_reset_reason_t esp_reset_reason(void);
int esp_task_wdt_add(void *);
int esp_task_wdt_reset(void);
typedef void *esp_timer_handle_t;
typedef struct
{
    void (*callback)(void *);
    void *arg;
    const char *name;
} esp_timer_create_args_t;
int esp_timer_create(const esp_timer_create_args_t *, esp_timer_handle_t *);
int esp_timer_start_once(esp_timer_handle_t, uint64_t);
int esp_timer_stop(esp_timer_handle_t);
typedef int gpio_num_t;
int gpio_hold_dis(int);
int gpio_hold_en(int);
int gpio_set_level(int, int);
typedef void *gptimer_handle_t;
typedef struct
{
    int x;
} gptimer_alarm_event_data_t;
typedef struct
{
    int clk_src, direction;
    uint32_t resolution_hz;
} gptimer_config_t;
typedef struct
{
    uint64_t alarm_count;
    struct
    {
        uint32_t auto_reload_on_alarm;
    } flags;
} gptimer_alarm_config_t;
typedef struct
{
    bool (*on_alarm)(gptimer_handle_t, const gptimer_alarm_event_data_t *, void *);
} gptimer_event_callbacks_t;
#define GPTIMER_CLK_SRC_DEFAULT        0
#define GPTIMER_COUNT_UP               0
#define gptimer_new_timer(a, b)        (*(b) = 0, (void)(a), 0)
#define gptimer_set_alarm_action(a, b) ((void)(b), 0)
int gptimer_register_event_callbacks(gptimer_handle_t, const gptimer_event_callbacks_t *, void *);
#define gptimer_enable(a) 0
#define gptimer_start(a)  0
#ifndef __GLIBC_PREREQ
#define strl
#endif
size_t strlcpy(char *, const char *, size_t);
