
#include <cstring>

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "platform.h"
#include "common/axis.h"
#include "common/color.h"
#include "common/atomic.h"
#include "common/maths.h"
#include "drivers/nvic.h"
#include "drivers/sensor.h"
#include "drivers/system.h"
#include "drivers/gpio.h"
#include "drivers/light_led.h"
#include "drivers/sound_beeper.h"
#include "drivers/timer.h"
#include "drivers/serial.h"
#include "drivers/serial_softserial.h"
#include "drivers/serial_uart.h"
#include "drivers/accgyro.h"
#include "drivers/compass.h"
#include "drivers/pwm_mapping.h"
#include "drivers/pwm_rx.h"
#include "drivers/adc.h"
#include "drivers/bus_i2c.h"
#include "drivers/bus_spi.h"
#include "drivers/inverter.h"
#include "drivers/flash_m25p16.h"
#include "drivers/flash.h"
#if __has_include("drivers/sonar_hcsr04.h")
#include "drivers/sonar_hcsr04.h"
#endif
#if __has_include("drivers/ranging_vl53l0x.h")
#include "drivers/ranging_vl53l0x.h"
#endif
#if __has_include("drivers/ranging_vl53l1x.h")
#include "drivers/ranging_vl53l1x.h"
#endif
#include "drivers/ina219.h"
#include "rx/rx.h"
#include "io/serial.h"
#include "io/flashfs.h"
#include "io/gps.h"
#include "io/escservo.h"
#include "io/rc_controls.h"
#include "io/gimbal.h"
#include "io/ledstrip.h"
#include "io/display.h"
#include "io/serial_msp.h"
#if __has_include("io/oled_display.h")
#include "io/oled_display.h"
#endif
#include "sensors/sensors.h"
#if __has_include("sensors/sonar.h")
#include "sensors/sonar.h"
#endif
#include "sensors/barometer.h"
#include "sensors/compass.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"
#include "sensors/battery.h"
#include "sensors/boardalignment.h"
#include "sensors/initialisation.h"
#include "telemetry/telemetry.h"
#include "blackbox/blackbox.h"
#include "flight/pid.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/failsafe.h"
#include "flight/navigation.h"
#include "flight/altitudehold.h"
#if __has_include("flight/posEstimate.h")
#include "flight/posEstimate.h"
#endif
#if __has_include("flight/opticflow.h")
#include "flight/opticflow.h"
#endif
#include "config/runtime_config.h"
#include "config/config.h"
#include "config/config_profile.h"
#include "config/config_master.h"
#if __has_include("drivers/opticflow_paw3903.h")
#include "drivers/opticflow_paw3903.h"
#endif
#include "drivers/paw3903_opticflow.h"
#include "build_config.h"
#include "command/localisationCommand.h"
#include "PlutoPilot.h"
#include "API/API-Utils.h"
#include "API/Serial-IO.h"
#include "API/Peripherals.h"
#include "API/Localisation.h"
#include "API/RxConfig.h"
#include "drivers/barometer.h"
#include "rx/msp.h"
#include "mw.h"

#include "magis_sitl/sitl_api.h"
#include "hal.h"
#include "tcp_serial.h"

extern uint8_t motorControlEnable;
extern uint32_t previousTime;
extern uint16_t cycleTime;
extern int16_t heading;
extern int16_t axisPID[3];
bool isCalibrating();
void plutoInit(void);

namespace {

int16_t g_gyro[3] = { 0, 0, 0 };
int16_t g_acc[3]  = { 0, 0, 4096 };
bool g_booted = false;

void simGyroInit(uint16_t) {}
bool simGyroRead(int16_t *data) {
  std::memcpy(data, g_gyro, sizeof(g_gyro));
  return true;
}
void simAccInit(void) { acc_1G = 512 * 8; }
bool simAccRead(int16_t *data) {
  std::memcpy(data, g_acc, sizeof(g_acc));
  return true;
}

int16_t g_mag[3] = { 260, 0, 150 };
void simMagInit(void) {}
bool simMagRead(int16_t *data) {
  std::memcpy(data, g_mag, sizeof(g_mag));
  return true;
}

float g_baro_pa = 101325.0f, g_baro_c = 25.0f;
uint32_t g_baro_start_ms = 0, g_baro_duration_ms = 7;
uint32_t simBaroMeasureStart(mmode mode) {
  switch (mode) {
    case FAST:          g_baro_duration_ms = 3;  break;
    case ACCURATE:      g_baro_duration_ms = 24; break;
    case VERY_ACCURATE: g_baro_duration_ms = 98; break;
    case NORMAL:
    default:            g_baro_duration_ms = 7;  break;
  }
  g_baro_start_ms = millis();
  return g_baro_duration_ms;
}
bool simBaroRead(uint32_t currentTime, float *pressure, float *temperature) {
  if (!pressure || !temperature) return false;
  if ((currentTime - g_baro_start_ms) < g_baro_duration_ms) return false;
  *pressure = g_baro_pa;
  *temperature = g_baro_c;
  return true;
}

}

extern baro_t baro;
extern float BaroAlt;

extern "C" int sitl_init(void) {
  if (!hal_memory_ok()) return -1;

  hal_set_time_us(1000000);

  initEEPROM();
  ensureEEPROMContainsValidData();
  readEEPROM();

  latchActiveFeatures();
  serialInit(&masterConfig.serialConfig, feature(FEATURE_SOFTSERIAL));
  mixerInit((mixerMode_e) masterConfig.mixerMode, masterConfig.customMotorMixer);
  if (!feature(FEATURE_ONESHOT125)) motorControlEnable = true;

  initBoardAlignment(&masterConfig.boardAlignment);

  std::memset(&acc, 0, sizeof(acc));
  std::memset(&gyro, 0, sizeof(gyro));
  gyro.init  = simGyroInit;
  gyro.read  = simGyroRead;
  gyro.scale = 1.0f / 131.0f;
  acc.init   = simAccInit;
  acc.read   = simAccRead;
  sensorsSet(SENSOR_GYRO);
  sensorsSet(SENSOR_ACC);
  acc.init();
  gyro.init(masterConfig.gyro_lpf);
  gyroAlign = ALIGN_DEFAULT;
  accAlign  = ALIGN_DEFAULT;

  mag.init = simMagInit;
  mag.read = simMagRead;
  magAlign = MAG_AK09916_ALIGN;
  sensorsSet(SENSOR_MAG);

  for (int i = 0; i < 3; i++) {
    masterConfig.magZero.raw[i] = 0;
    masterConfig.magScale.raw[i] = 10;
  }
  isMagCalibrated = true;

  baro.measurment_start = simBaroMeasureStart;
  baro.read = simBaroRead;
  baro.measurment_start(NORMAL);
  sensorsSet(SENSOR_BARO);
  checkBaroDriftDuringStartup();

  delay(750);

  if (sensors(SENSOR_MAG)) compassInit();

  imuInit();
  mspInit(&masterConfig.serialConfig);
  if (!tcp_serial_ok()) return -2;
  failsafeInit(&masterConfig.rxConfig, masterConfig.flight3DConfig.deadband3d_throttle);
  rxInit(&masterConfig.rxConfig, currentProfile->modeActivationConditions);

  previousTime = micros();
  updateGains();
  gyroSetCalibrationCycles(CALIBRATING_GYRO_CYCLES);
  baroSetCalibrationCycles(CALIBRATING_BARO_CYCLES);
  baroInit();
  baroCalibrate();

  ENABLE_STATE(SMALL_ANGLE);
  DISABLE_ARMING_FLAG(PREVENT_ARMING);

  if (feature(FEATURE_INA219_VBAT | FEATURE_INA219_CBAT)) batteryInit(&masterConfig.batteryConfig);

  latchActiveFeatures();
  motorControlEnable = true;

  updatePosGains();
  resetUser();
  plutoInit();
  delay(300);

  pwmOutputConfiguration_t pwmOut = { 0, 4 };
  mixerUsePWMOutputConfiguration(&pwmOut);

  g_booted = true;
  return 0;
}

extern "C" void sitl_set_baro(float pressure_pa, float temperature_c) {
  g_baro_pa = pressure_pa;
  g_baro_c = temperature_c;
}

extern "C" void sitl_set_battery_v(double volts) {
  const double mv = volts * 1000.0 + 0.5;
  hal_set_battery_mV(static_cast<uint16_t>(mv < 0 ? 0 : (mv > 65535 ? 65535 : mv)));
}

extern "C" void sitl_set_mag(const int16_t mag_raw[3]) { std::memcpy(g_mag, mag_raw, sizeof(g_mag)); }

extern "C" void sitl_set_msp_tcp_port(int port) { tcp_serial_configure(port); }

extern "C" void sitl_set_link_rx_delay(double seconds) { tcp_serial_set_rx_delay(seconds); }

extern "C" void sitl_set_link_tx_delay(double seconds) { tcp_serial_set_tx_delay(seconds); }

extern "C" void sitl_set_rc(const uint16_t *channels, int count) {
  uint16_t frame[MAX_SUPPORTED_RC_CHANNEL_COUNT];
  if (count > MAX_SUPPORTED_RC_CHANNEL_COUNT) count = MAX_SUPPORTED_RC_CHANNEL_COUNT;
  std::memcpy(frame, channels, count * sizeof(uint16_t));
  rxMspFrameReceive(frame, count);
}

extern "C" void sitl_set_imu(const int16_t gyro_raw[3], const int16_t acc_raw[3]) {
  std::memcpy(g_gyro, gyro_raw, sizeof(g_gyro));
  std::memcpy(g_acc, acc_raw, sizeof(g_acc));
}

extern "C" void sitl_run_until(uint64_t t_us, uint32_t tick_us) {
  if (!g_booted || tick_us == 0) return;
  uint64_t now = hal_time_us();
  while (now + tick_us <= t_us) {
    now += tick_us;
    hal_set_time_us(now);
    loop();
    now = hal_time_us();
  }
}

extern "C" void sitl_get_motors(uint16_t out[4]) {
  for (int i = 0; i < 4; i++) out[i] = hal_motor(i);
}

extern "C" void sitl_get_status(sitl_status_t *s) {
  s->armed         = ARMING_FLAG(ARMED) ? 1 : 0;
  s->ok_to_arm     = ARMING_FLAG(OK_TO_ARM) ? 1 : 0;
  s->angle_mode    = FLIGHT_MODE(ANGLE_MODE) ? 1 : 0;
  s->baro_mode     = FLIGHT_MODE(BARO_MODE) ? 1 : 0;
  s->mag_mode      = FLIGHT_MODE(MAG_MODE) ? 1 : 0;
  s->failsafe      = failsafeIsActive() ? 1 : 0;
  s->calibrating   = isCalibrating() ? 1 : 0;
  s->roll_decideg  = inclination.values.rollDeciDegrees;
  s->pitch_decideg = inclination.values.pitchDeciDegrees;
  s->heading_deg   = heading;
  s->cycle_time_us = cycleTime;
  for (int i = 0; i < 4; i++) s->rc_command[i] = rcCommand[i];
  for (int i = 0; i < 3; i++) s->axis_pid[i] = axisPID[i];
  s->est_alt_cm  = altitudeHoldGetEstimatedAltitude();
  s->baro_alt_cm = BaroAlt;
}

extern "C" uint64_t sitl_time_us(void) { return hal_time_us(); }
