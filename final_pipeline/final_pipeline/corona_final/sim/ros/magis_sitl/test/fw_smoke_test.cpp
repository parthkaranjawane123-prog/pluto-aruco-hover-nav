#include <cstdio>
#include "magis_sitl/sitl_api.h"

static void show(const char *what) {
  sitl_status_t s;
  uint16_t m[4];
  sitl_get_status(&s);
  sitl_get_motors(m);
  std::printf("%-28s t=%6.2fs armed=%d ok2arm=%d angle=%d cal=%d fs=%d roll=%5.1f pitch=%5.1f "
              "rc=[%d %d %d %d] pid=[%d %d %d] motors(RR,FR,RL,FL)=[%u %u %u %u] cycle=%u\n",
              what, sitl_time_us() / 1e6, s.armed, s.ok_to_arm, s.angle_mode, s.calibrating, s.failsafe,
              s.roll_decideg / 10.0, s.pitch_decideg / 10.0, s.rc_command[0], s.rc_command[1],
              s.rc_command[2], s.rc_command[3], s.axis_pid[0], s.axis_pid[1], s.axis_pid[2],
              m[0], m[1], m[2], m[3], s.cycle_time_us);
}

static void run(double seconds, uint16_t roll, uint16_t pitch, uint16_t thr, uint16_t yaw, uint16_t aux4) {
  const uint16_t aux1 = 2000, aux2 = 1000, aux3 = 1000;
  uint64_t end = sitl_time_us() + (uint64_t)(seconds * 1e6);
  while (sitl_time_us() < end) {
    uint16_t ch[8] = { roll, pitch, thr, yaw, aux1, aux2, aux3, aux4 };
    sitl_set_rc(ch, 8);
    sitl_run_until(sitl_time_us() + 50000, 50);
  }
}

int main() {
  if (sitl_init() != 0) { std::printf("sitl_init failed\n"); return 1; }
  const int16_t gyro[3] = { 0, 0, 0 }, acc[3] = { 0, 0, 4096 };
  sitl_set_imu(gyro, acc);
  show("boot");
  run(4.0, 1500, 1500, 1000, 1500, 1000); show("disarmed, 4 s (calibration)");
  run(1.5, 1500, 1500, 1000, 1500, 1500); show("AUX4=1500 (arm request)");
  run(1.0, 1500, 1500, 1300, 1500, 1500); show("throttle 1300");
  run(1.0, 1500, 1500, 1600, 1500, 1500); show("throttle 1600");
  run(0.5, 1700, 1500, 1600, 1500, 1500); show("roll stick 1700");
  run(0.5, 1500, 1700, 1600, 1500, 1500); show("pitch stick 1700");
  run(0.5, 1500, 1500, 1600, 1700, 1500); show("yaw stick 1700");
  run(1.0, 1500, 1500, 1000, 1500, 1000); show("AUX4=1000 (disarm)");
  run(1.5, 1500, 1500, 1000, 1500, 1500); show("re-arm");
  run(0.5, 1500, 1500, 1500, 1500, 1500); show("throttle 1500");
  sitl_run_until(sitl_time_us() + 400000, 50); show("RC stopped 0.4 s");
  sitl_run_until(sitl_time_us() + 1000000, 50); show("RC stopped 1.4 s (failsafe?)");
  return 0;
}
