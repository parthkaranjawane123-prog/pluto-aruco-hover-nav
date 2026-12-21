#ifndef ELQ_H
#define ELQ_H

#include <stdint.h>
#include "elq_params.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ELQ_DT          0.01f
#define ELQ_DT_US       10000u
#define ELQ_HIST        40
#define ELQ_FW_ID       0x454C5131u

#define MSP_ELQ_POSE     226
#define MSP_ELQ_STATUS   227
#define MSP_ELQ_SETPAR   229
#define MSP_ELQ_GETPAR   230
#define MSP_ELQ_DIAG     231

typedef enum {
  ELQ_OFF = 0,
  ELQ_IDLE,
  ELQ_RAMP,
  ELQ_CLIMB,
  ELQ_HOLD,
  ELQ_MISSION,
  ELQ_STREAM,
  ELQ_LAND,
  ELQ_LANDED,
  ELQ_KILLED
} elq_state_e;

typedef enum {
  ELQ_CMD_NONE = 0, ELQ_CMD_TAKEOFF = 1, ELQ_CMD_LAND = 2, ELQ_CMD_HOLD = 3, ELQ_CMD_START = 4, ELQ_CMD_KILL = 5,
  ELQ_CMD_STREAM = 6
} elq_cmd_e;

#define ELQ_F_ACTIVE     0x0001
#define ELQ_F_POSE_OK    0x0002
#define ELQ_F_CLOCK_OK   0x0004
#define ELQ_F_BARO       0x0008
#define ELQ_F_TOF        0x0010
#define ELQ_F_RX_LOST    0x0020
#define ELQ_F_BLIND      0x0040
#define ELQ_F_MIS_OK     0x0080
#define ELQ_F_STARTED    0x0100
#define ELQ_F_DISARM_REQ 0x0200
#define ELQ_F_SAT_Z      0x0400
#define ELQ_F_SAT_XY     0x0800
#define ELQ_F_GATED      0x1000

#define ELQ_FAULT_FENCE   0x01
#define ELQ_FAULT_CEILING 0x02
#define ELQ_FAULT_BLIND   0x04
#define ELQ_FAULT_TILT    0x08
#define ELQ_FAULT_RAMP    0x10
#define ELQ_FAULT_BATTERY 0x20
#define ELQ_FAULT_STALE   0x40

typedef struct {
  uint32_t t_us;
  float roll, pitch;
  float yaw;
  float acc_up;
  float baro_m;
  uint8_t baro_new;
  float tof_m;
  uint8_t tof_new;
  uint8_t armed;
  uint8_t enable_sw;
  uint8_t rx_ok;
  uint8_t battery_crit;
  float vbat;
  int16_t host_rc[4];
  float acc_zb_g;
  float yaw_rate;
  float gyro_z_raw;
  uint16_t cycle_us;
  uint16_t elq_us;
} elq_in_t;

typedef struct {
  uint8_t active;
  int16_t rc[4];
  uint8_t disarm;
  uint8_t suppress_failsafe;
  uint8_t force_baro_off;
  uint8_t lift_need;
} elq_out_t;

void elq_init(void);
void elq_update(const elq_in_t *in, elq_out_t *out);

int elq_msp_in(uint8_t cmd, const uint8_t *p, int n, uint32_t t_rx_us);
int elq_msp_reply(uint8_t cmd, const uint8_t *req, int nreq, uint8_t *out, int cap);

float elq_param_get(int idx);
int elq_param_set(int idx, float v);
uint32_t elq_param_crc(void);
int elq_param_count(void);

typedef struct {
  uint8_t state, fault;
  uint16_t flags;
  float est[3], vel[3], bias[3], acc_bias_z, baro_bias;
  float ref[3], ref_v[3], ref_a[3];
  float integ[3];
  float a_model[3];
  float hover, k_z;
  float yaw_ctrl, yaw_off;
  float pose_age;
  float mis_tau;
  uint32_t poses, refused, stale, clock_off_us;
  int16_t rc[4];
  float Pxy[6], Pz[10];
} elq_debug_t;
void elq_debug(elq_debug_t *d);

#ifdef __cplusplus
}
#endif
#endif
