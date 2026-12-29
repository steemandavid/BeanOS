// Runs the real signals task on a fake clock and prints each tone. Arguments: state, buzzer, battery state, faults, pyros armed, saved
#include "bean_signals.c"
#include <setjmp.h>
#include <stdlib.h>
static int64_t now_us;
static jmp_buf done;
static bean_flight_status_t status;
static config_live_t live;
static int battery, armed;
static void (*task)(void *);
int64_t esp_timer_get_time(void)
{
    return now_us;
}
void vTaskDelay(TickType_t t)
{
    now_us += (int64_t)t * 1000 * 10;
    if (now_us > 40000000)
        longjmp(done, 1);
}
int xTaskCreatePinnedToCore(void (*f)(void *), const char *n, int s, void *a, int p, TaskHandle_t *h, int c)
{
    task = f;
    return pdPASS;
}
void bean_flight_get_status(bean_flight_status_t *s)
{
    *s = status;
}
config_live_t config_store_live(void)
{
    return live;
}
battery_state_t bean_battery_get_state(void)
{
    return battery;
}
int bean_battery_get_voltage_mv(void)
{
    return 3400;
}
pyro_state_t bean_pyro_state(void)
{
    return armed ? PYRO_STATE_ARMED : PYRO_STATE_SAFE;
}
esp_err_t bean_led_set_color(led_select_t led, led_color_rgb_t c)
{
    return ESP_OK;
}
esp_err_t bean_beep_tone(uint32_t f, bool on)
{
    if (on)
        printf("%u ", (unsigned)f);
    return ESP_OK;
}
int main(int n, char **v)
{
    status.state      = atoi(v[1]);
    live.buzzer       = atoi(v[2]);
    battery           = atoi(v[3]);
    status.problems   = atoi(v[4]) ? BEAN_FAULT_IMU : 0;
    armed             = atoi(v[5]);
    status.max_height = 12;
    if (atoi(v[6]))
        bean_flight_beep_saved();
    bean_signals_start();
    if (!setjmp(done))
        task(NULL);
    return 0;
}
