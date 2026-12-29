// Runs the real signals task on a fake clock and prints each tone (T time frequency) and each new announcement (A time number
// start). Arguments: buzzer, battery state, faults, pyros armed, saved, then the states: state@ms ...
#include "bean_signals.c"
#include <setjmp.h>
#include <stdlib.h>
static int64_t now_us;
static jmp_buf done;
static bean_flight_status_t status;
static config_live_t live;
static int battery, armed, steps, fired;
static char **step;
static void (*task)(void *);
int64_t esp_timer_get_time(void)
{
    return now_us;
}
void vTaskDelay(TickType_t t)
{
    now_us += (int64_t)t * 1000 * 10;
    int state, at, pin;
    while (steps > 0 && sscanf(*step, "%d@%d:%d", &state, &at, &pin) == 3 && now_us >= (int64_t)at * 1000)
    {
        status.state = state;
        fired |= pin;
        step++;
        steps--;
    }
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
    static bean_sound_t last;
    bean_sound_t sound = bean_flight_sound();
    if (sound.id != last.id || sound.at_ms != last.at_ms)
        printf("A %d %d %u\n", (int)(now_us / 1000), sound.id, (unsigned)sound.at_ms);
    last = sound;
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
pyro_state_t bean_pyro_channel_state(int channel)
{
    return fired >> channel & 1 ? PYRO_STATE_FIRED : PYRO_STATE_SAFE;
}
bool bean_flight_in_flight(flight_state_t state)
{
    return state >= FLIGHT_STATE_ASCENT && state <= FLIGHT_STATE_MAIN;
}
esp_err_t bean_led_set_color(led_select_t led, led_color_rgb_t c)
{
    return ESP_OK;
}
esp_err_t bean_beep_tone(uint32_t f, bool on)
{
    if (on)
        printf("T %d %u\n", (int)(now_us / 1000), (unsigned)f);
    return ESP_OK;
}
int main(int n, char **v)
{
    live.buzzer          = atoi(v[1]);
    battery              = atoi(v[2]);
    status.problems      = atoi(v[3]) ? BEAN_FAULT_IMU : 0;
    armed                = atoi(v[4]);
    status.max_height    = 102;
    live.drogue_channels = 1;
    live.main_channels   = 4;
    if (atoi(v[5]))
        bean_flight_beep_saved();
    status.state = atoi(v[6]);
    step         = v + 7;
    steps        = n - 7;
    bean_signals_start();
    if (!setjmp(done))
        task(NULL);
    return 0;
}
