#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SITL_API __attribute__((visibility("default")))

typedef struct {
  uint8_t armed;
  uint8_t ok_to_arm;
  uint8_t angle_mode;
  uint8_t baro_mode;
  uint8_t mag_mode;
  uint8_t failsafe;
  uint8_t calibrating;
  int16_t roll_decideg;
  int16_t pitch_decideg;
  int16_t heading_deg;
  uint16_t cycle_time_us;
  int16_t rc_command[4];
  int16_t axis_pid[3];
  int32_t est_alt_cm;
  float baro_alt_cm;
} sitl_status_t;

SITL_API void sitl_set_msp_tcp_port(int port);
SITL_API void sitl_set_link_rx_delay(double seconds);
SITL_API void sitl_set_link_tx_delay(double seconds);

SITL_API int sitl_init(void);

SITL_API void sitl_set_rc(const uint16_t *channels, int count);

SITL_API void sitl_set_imu(const int16_t gyro_raw[3], const int16_t acc_raw[3]);

SITL_API void sitl_set_baro(float pressure_pa, float temperature_c);

SITL_API void sitl_set_battery_v(double volts);

SITL_API void sitl_set_mag(const int16_t mag_raw[3]);

SITL_API void sitl_run_until(uint64_t t_us, uint32_t tick_us);

SITL_API void sitl_get_motors(uint16_t out[4]);

SITL_API void sitl_get_status(sitl_status_t *status);

SITL_API uint64_t sitl_time_us(void);

#ifdef __cplusplus
}
#endif
