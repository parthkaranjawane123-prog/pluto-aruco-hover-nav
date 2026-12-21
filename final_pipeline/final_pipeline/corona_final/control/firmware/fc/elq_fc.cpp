#ifdef ELQ_ONBOARD
#include <stdbool.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#include "platform.h"

#include "common/maths.h"
#include "common/axis.h"
#include "common/utils.h"
#include "drivers/sensor.h"
#include "drivers/accgyro.h"
#include "drivers/system.h"
#include "drivers/serial.h"
#include "sensors/sensors.h"
#include "sensors/boardalignment.h"
#include "sensors/acceleration.h"
#include "sensors/barometer.h"
#include "sensors/gyro.h"
#include "sensors/battery.h"
#include "io/escservo.h"
#include "io/rc_controls.h"
#include "io/gimbal.h"
#include "io/serial.h"
#include "rx/rx.h"
#include "telemetry/telemetry.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/imu.h"
#include "flight/failsafe.h"
#include "flight/navigation.h"
#include "config/runtime_config.h"
#include "config/config.h"
#include "config/config_profile.h"
#include "config/config_master.h"
#include "mw.h"

extern "C" {
#include "elq/elq.h"
}

extern float anglerad [ ANGLE_INDEX_COUNT ];
void mwDisarm ( void );

static elq_out_t elqOut;
static bool elqStarted     = false;
static float elqLastBaro   = 0.0f;

extern "C" bool elqFcLiftFirst ( void ) {
  float m = elq_param_get ( P_mix_lift_first );
  return elqStarted && elqOut.suppress_failsafe && ( m > 1.5f || ( m > 0.5f && elqOut.lift_need ) );
}

static float elqYawShare = 1.0f;
extern "C" float elqFcYawShare ( float s, bool active ) {
  extern uint16_t cycleTime;
  if ( ! active ) { elqYawShare = 1.0f; return s; }
  float T = elq_param_get ( P_mix_yaw_rel_s );
  if ( T <= 0.0f ) { elqYawShare = s; return s; }
  float up = elqYawShare + ( float ) cycleTime * 1e-6f / T;
  elqYawShare = s < up ? s : ( up > 1.0f ? 1.0f : up );
  return elqYawShare;
}

extern "C" bool elqFcOwnsFlight ( void ) {
  return elqStarted && elqOut.suppress_failsafe;
}

void elqFcLoop ( void ) {
  if ( ! elqStarted ) {
    elq_init ( );
    memset ( &elqOut, 0, sizeof elqOut );
    elqStarted = true;
  }

  elq_in_t in;
  memset ( &in, 0, sizeof in );
  in.t_us = micros ( );

  in.roll  = anglerad [ AI_ROLL ];
  in.pitch = anglerad [ AI_PITCH ];
  in.yaw   = -anglerad [ AI_YAW ];

  {
    fp_angles_t rpy;
    t_fp_vector v;
    rpy.angles.roll  = -anglerad [ AI_ROLL ];
    rpy.angles.pitch = -anglerad [ AI_PITCH ];
    rpy.angles.yaw   = 0.0f;
    v.V.X            = ( float ) accADC [ X ];
    v.V.Y            = ( float ) accADC [ Y ];
    v.V.Z            = ( float ) accADC [ Z ];
    rotateV ( &v.V, &rpy );
    in.acc_up = ( acc_1G > 0 ) ? ( v.V.Z / ( float ) acc_1G - 1.0f ) * 9.80665f : 0.0f;
  }

  if ( sensors ( SENSOR_BARO ) && BaroAlt != elqLastBaro ) {
    elqLastBaro = BaroAlt;
    in.baro_m   = BaroAlt * 0.01f;
    in.baro_new = 1;
  }


  in.armed        = ARMING_FLAG ( ARMED ) ? 1 : 0;
  in.enable_sw    = rcData [ AUX2 ] >= 1700 ? 1 : 0;
  in.rx_ok        = rxIsReceivingSignal ( ) ? 1 : 0;
  in.battery_crit = batteryCriticalConfirmed ( ) ? 1 : 0;
  in.vbat         = 0.0f;
  in.host_rc [ 0 ] = rcData [ ROLL ];
  in.host_rc [ 1 ] = rcData [ PITCH ];
  in.host_rc [ 2 ] = rcData [ THROTTLE ];
  in.host_rc [ 3 ] = rcData [ YAW ];
  in.acc_zb_g      = ( acc_1G > 0 ) ? ( float ) accSmooth [ Z ] / ( float ) acc_1G : 0.0f;
  in.yaw_rate      = 0.0f;
  in.gyro_z_raw    = - ( float ) gyroADC [ Z ];

  {
    extern uint16_t cycleTime;
    static uint16_t elqLastUs = 0;
    in.cycle_us = cycleTime;
    in.elq_us   = elqLastUs;
    uint32_t t0 = micros ( );
    elq_update ( &in, &elqOut );
    uint32_t du = micros ( ) - t0;
    elqLastUs   = du > 65535 ? 65535 : ( uint16_t ) du;
  }

  if ( elqOut.active ) {
    rcData [ ROLL ]     = elqOut.rc [ 0 ];
    rcData [ PITCH ]    = elqOut.rc [ 1 ];
    rcData [ THROTTLE ] = elqOut.rc [ 2 ];
    rcData [ YAW ]      = elqOut.rc [ 3 ];
  }
  if ( elqOut.force_baro_off ) {
    DISABLE_FLIGHT_MODE ( BARO_MODE );
  }
  if ( elqOut.disarm && ARMING_FLAG ( ARMED ) ) {
    if ( ! rxIsReceivingSignal ( ) ) {
      ENABLE_ARMING_FLAG ( PREVENT_ARMING );
    }
    mwDisarm ( );
  }
}


extern "C" int elqFcMspIn ( uint8_t cmd, const uint8_t *p, int n ) {
  if ( ! elqStarted ) {
    elq_init ( );
    memset ( &elqOut, 0, sizeof elqOut );
    elqStarted = true;
  }
  return elq_msp_in ( cmd, p, n, micros ( ) );
}

extern "C" int elqFcMspReply ( uint8_t cmd, const uint8_t *req, int nreq, uint8_t *out, int cap ) {
  if ( ! elqStarted ) {
    elq_init ( );
    memset ( &elqOut, 0, sizeof elqOut );
    elqStarted = true;
  }
  return elq_msp_reply ( cmd, req, nreq, out, cap );
}

#endif
