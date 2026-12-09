#pragma once
// Bench test only: replaces the sensor values by a calculated flight, while reading, logging and flight logic stay
// real. Compiled in only with "idf.py -B build_sim -DBEAN_FLIGHT_SIM=1 build". Never fly such a build.
#include <stdbool.h>
#include <stdint.h>

#ifdef BEAN_FLIGHT_SIM
void flight_sim_init(void);
bool flight_sim_power_loss(void); // the next reset counts as a power loss: RTC memory is ignored
void flight_sim_imu(uint64_t now_us, float accel_lsb, float gyro_lsb, int16_t accel[3], int16_t gyro[3]);
void flight_sim_baro(uint64_t now_us, float *pressure);
#else
static inline bool flight_sim_power_loss(void)
{
    return false;
}
static inline void flight_sim_init(void) {}
static inline void flight_sim_imu(uint64_t now_us, float accel_lsb, float gyro_lsb, int16_t accel[3], int16_t gyro[3])
{
}
static inline void flight_sim_baro(uint64_t now_us, float *pressure) {}
#endif
