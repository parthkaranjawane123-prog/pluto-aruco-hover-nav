// Do not remove the include below
#include "PlutoPilot.h"

/*
 * ws28py user code for ArUco tag hovering ( downward-facing camera + downward VL53L1X ), 2026-11-14.
 *
 * VL53L1X laser through X1Ranging ( Medium mode ):
 *   DOWN  : altitude hold ( initAlt with no XSHUT wire ) - the firmware flies the laptop's set_height ( MSP 227 ) on it
 *
 * What the laptop reads ( msp_drone.py ):
 *   "TOF <mm>"   down laser, raw slant range ( the laptop tilt-corrects it ). No valid sample -> no line ( the laptop
 *                then uses the flight controller's own height, MSP_ALTITUDE ).
 *   ( plus the standard MSP replies: 108 attitude, 109 altitude, 110 battery, 255 status, 227 set_height, 228 lasers )
 *
 * plutoLoop ( ) runs only while Developer Mode is on ( the laptop keeps AUX2 at 1500 ).
 */

/**
 * Configures Pluto's receiver mode.
 *
 * RECEIVER: Wi-Fi ( ESP ) or ELRS - exactly ONE Receiver_Mode line below may be active.
 *
 *   Rx_ESP   ACTIVE in this repository ( Robotex-Drone-Race-WiFi ). The drone's own Wi-Fi: the laptop program of this
 *            repository ( msp_drone.py ) connects to 192.168.4.1:23 and talks MSP - sticks, set_height ( 227 ),
 *            take-off / land ( 217 ), telemetry - and reads the "TOF" / "TFMM" / "LASERS" lines this file sends.
 *            ws28py_PRIMUS_X2_v1_lasers.hex in this folder is this build.
 *
 *   Rx_ELRS  an ExpressLRS receiver ( CRSF ) on USART1. USART1 is the ESP's UART, so the drone's Wi-Fi is then OFF:
 *            no MSP, no set_height, and the laser lines no longer reach a laptop. Fly it with an ELRS radio, or with
 *            the laptop program of Robotex-Drone-Race-ELRS ( laptop -> RadioMaster Pocket -> ELRS ), whose firmware
 *            also adds the CRSF telemetry the laptop needs ( rx/crsf.c, ws28py_elrs_13.patch in that repository ).
 *
 *   To switch: put "//" in front of the active Receiver_Mode line, remove it from the other one, build PRIMUS_X2_v1
 *   in the ws28py project ( Pluto IDE ) and flash the new .hex. The lasers below work with either receiver.
 *
 * AUX channel configurations for ELRS:
 * ARM mode      : Rx_AUX1, range 1300 to 2100 (2-pos switch)
 * ANGLE mode    : Rx_AUX2, range 1300 to 2100 (3-pos switch: mid+high = ANGLE, low = ACRO)
 * MAG mode      : Rx_AUX3, range 1500 to 2100
 * DEV mode      : Rx_AUX4, range 1500 to 2100
 * ALT HOLD / THROTTLE mode : Rx_AUX5, range 1500 to 2100
 *                            (2-pos switch: low = THROTTLE mode, high = ALT HOLD mode)
 */
void plutoRxConfig ( void ) {
  // Receiver mode: Uncomment one line matching your setup.
  Receiver_Mode ( Rx_ESP );    // Onboard ESP ( the laptop over Wi-Fi )
  // Receiver_Mode ( Rx_CAM );    // WiFi CAMERA
  // Receiver_Mode ( Rx_PPM );    // PPM based ( PA8 is then the PPM input: no strip on PA8 )
  // Receiver_Mode ( Rx_ELRS );      // ExpressLRS (CRSF) on USART1
}

static bool altInitAccepted = false;    // what X1Ranging.initAlt ( ) answered ( false = refused, see the API wiki )

// The setup function is called once at Pluto's hardware startup
void plutoInit ( void ) {
  // VL53L1X laser ( X1Ranging ), Medium mode. It starts once, after plutoInit ( ) returns.
  // Use X1Ranging only: if XRanging ( VL53L0X ) is called here too, both are refused and no laser starts.
  // Bottom VL53L1X has no XSHUT wire. The no-argument overload moves it off the shared start-up address.
  // Altitude hold uses it below 190 cm ( back on it below 170 cm ) and the barometer above.
  // If the laser fails to start, altitude hold uses the barometer ( X1Ranging.getStatus ( DOWN ) ).
  altInitAccepted = X1Ranging.initAlt ( );

  // plutoLoop ( ) every 50 ms ( 20 Hz ).
  // NOTE: despite its name and its header comment ( "frequency in Hz" ), the value is the loop PERIOD in
  // milliseconds: it is stored x 1000 and mw.cpp adds it to micros ( ) ( userLoopFrequency, default 100000 = 100 ms ).
  setUserLoopFrequency ( 50 );
}

// Laser telemetry for the laptop: sends "<tag> <mm>" as one line, e.g. "TOF 1234".
// Built by hand because Monitor_Println ( tag, number ) puts a tab, not a space, between tag and number.
// ( ~12 bytes per line, two lines per tick: well under the ~130 bytes per tick the app link allows )
static void sendRangeLine ( const char *tag, int16_t mm ) {
  if ( mm < 0 ) {
    return;
  }
  char line [ 16 ];    // tag ( up to 9 ) + space + 5 digits + terminator
  uint8_t n = 0;
  while ( *tag != '\0' && n < 9 ) {
    line [ n++ ] = *tag++;
  }
  line [ n++ ] = ' ';
  char digits [ 5 ];    // a non-negative int16_t has at most 5 digits
  uint8_t d  = 0;
  uint32_t v = ( uint32_t ) mm;
  do {
    digits [ d++ ] = ( char ) ( '0' + v % 10U );
    v /= 10U;
  } while ( v != 0U );
  while ( d > 0 ) {
    line [ n++ ] = digits [ --d ];
  }
  line [ n ] = '\0';
  Monitor_Println ( line );
}

// LASER HEALTH, once a second, so the monitor ( Pluto IDE or the laptop's Sensors tab ) ALWAYS shows something:
//   "LASERS DOWN=<state> ALTINIT=<YES|NO>"
//   OK        ranging, valid sample                 NORANGE   ranging, nothing in reach
//   OFF       not enabled ( refused, or both XRanging and X1Ranging used in plutoInit )
//   BOOTFAIL  did not answer at start-up: wiring, a VL53L0X fitted, or another fitted laser not enabled
//   BUSERR    stopped answering after a good start ( I2C error ): power the drone off and on
//   ALTINIT=NO: initAlt ( ) was refused - DOWN is not enabled and altitude hold uses the barometer only
// NO DIGITS in this line on purpose: the laptop reads any text line with a number and a word like "down" /
// "laser" as a laser reading - a line without a number is only shown, never taken as a distance.
static const char *laserStateName ( laser_status_e s ) {
  switch ( s ) {
    case LASER_OK:
      return "OK";
    case LASER_OUT_OF_RANGE:
      return "NORANGE";
    case LASER_BOOT_FAILED:
      return "BOOTFAIL";
    case LASER_I2C_ERROR:
      return "BUSERR";
    case LASER_NOT_ENABLED:
    default:
      return "OFF";
  }
}

static uint8_t appendText ( char *buf, uint8_t n, uint8_t size, const char *txt ) {
  while ( *txt != '\0' && n < size - 1 ) {
    buf [ n++ ] = *txt++;
  }
  buf [ n ] = '\0';
  return n;
}

static void sendLaserStatus ( void ) {
  char line [ 48 ];    // longest: "LASERS DOWN=BOOTFAIL ALTINIT=YES" = 32 + terminator
  uint8_t n = 0;
  n = appendText ( line, n, sizeof ( line ), "LASERS DOWN=" );
  n = appendText ( line, n, sizeof ( line ), laserStateName ( X1Ranging.getStatus ( DOWN ) ) );
  n = appendText ( line, n, sizeof ( line ), altInitAccepted ? " ALTINIT=YES" : " ALTINIT=NO" );
  Monitor_Println ( line );
}

static uint8_t appendSignedInt ( char *buf, uint8_t n, uint8_t size, int16_t val ) {
  uint32_t v = ( val < 0 ) ? ( uint32_t ) ( -( int32_t ) val ) : ( uint32_t ) val;
  if ( val < 0 && n < size - 1 ) {
    buf [ n++ ] = '-';
  }
  char digits [ 6 ];
  uint8_t d = 0;
  do {
    digits [ d++ ] = ( char ) ( '0' + v % 10U );
    v /= 10U;
  } while ( v != 0U && d < sizeof ( digits ) );
  while ( d > 0 && n < size - 1 ) {
    buf [ n++ ] = digits [ --d ];
  }
  buf [ n ] = '\0';
  return n;
}

static void sendAttitudeLine ( int16_t rollDeciDeg, int16_t pitchDeciDeg ) {
  char line [ 24 ];
  uint8_t n = 0;
  n = appendText ( line, n, sizeof ( line ), "ATT " );
  n = appendSignedInt ( line, n, sizeof ( line ), rollDeciDeg );
  n = appendText ( line, n, sizeof ( line ), " " );
  n = appendSignedInt ( line, n, sizeof ( line ), pitchDeciDeg );
  Monitor_Println ( line );
}

static uint8_t statusTick = 0;

// The function is called once before plutoLoop when you activate Developer Mode
void onLoopStart ( void ) {
  statusTick = 0;
  sendLaserStatus ( );
}

// The loop function is called in an endless loop ( every 50 ms, see plutoInit )
void plutoLoop ( void ) {
  // the laser health once a second ( 20 ticks )
  if ( ++statusTick >= 20 ) {
    statusTick = 0;
    sendLaserStatus ( );
  }

  // Down laser: raw slant range in mm ( the laptop tilt-corrects it ). -100 ( no valid sample ) -> no line.
  sendRangeLine ( "TOF", X1Ranging.getRange ( DOWN ) );
  // Stream IMU roll/pitch in deciDegrees on the same 20 Hz tick (zero extra Wi-Fi round-trips)
  sendAttitudeLine ( Estimate_Get ( Angle, AG_ROLL ), Estimate_Get ( Angle, AG_PITCH ) );
}

// The function is called once after plutoLoop when you deactivate Developer Mode
void onLoopFinish ( void ) {
}
