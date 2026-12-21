#include <string.h>
#include "elq.h"

void sim_init(void) { elq_init(); }

void sim_update(uint32_t t_us, float roll, float pitch, float yaw, float acc_up, float baro, int baro_new, float tof,
                int tof_new, int armed, int en, int rx_ok, int bcrit, float vbat, const int16_t *host_rc, int16_t *out7) {
  elq_in_t in;
  elq_out_t o;
  memset(&in, 0, sizeof in);
  memset(&o, 0, sizeof o);
  in.t_us = t_us; in.roll = roll; in.pitch = pitch; in.yaw = yaw; in.acc_up = acc_up;
  in.baro_m = baro; in.baro_new = (uint8_t)baro_new; in.tof_m = tof; in.tof_new = (uint8_t)tof_new;
  in.armed = (uint8_t)armed; in.enable_sw = (uint8_t)en; in.rx_ok = (uint8_t)rx_ok; in.battery_crit = (uint8_t)bcrit;
  in.vbat = vbat;
  for (int i = 0; i < 4; i++) in.host_rc[i] = host_rc[i];
  elq_update(&in, &o);
  out7[0] = o.active; out7[1] = o.rc[0]; out7[2] = o.rc[1]; out7[3] = o.rc[2]; out7[4] = o.rc[3];
  out7[5] = o.disarm; out7[6] = o.suppress_failsafe;
}

int sim_msp_in(int cmd, const uint8_t *p, int n, uint32_t t_rx) { return elq_msp_in((uint8_t)cmd, p, n, t_rx); }
int sim_msp_reply(int cmd, const uint8_t *req, int nreq, uint8_t *out, int cap) {
  return elq_msp_reply((uint8_t)cmd, req, nreq, out, cap);
}
int sim_param_set(int idx, float v) { return elq_param_set(idx, v); }
float sim_param_get(int idx) { return elq_param_get(idx); }
unsigned sim_param_crc(void) { return elq_param_crc(); }

void sim_debug(float *f) {
  elq_debug_t d;
  elq_debug(&d);
  int k = 0;
  f[k++] = d.state; f[k++] = d.fault; f[k++] = d.flags;
  for (int i = 0; i < 3; i++) f[k++] = d.est[i];
  for (int i = 0; i < 3; i++) f[k++] = d.vel[i];
  for (int i = 0; i < 3; i++) f[k++] = d.bias[i];
  f[k++] = d.acc_bias_z; f[k++] = d.baro_bias;
  for (int i = 0; i < 3; i++) f[k++] = d.ref[i];
  for (int i = 0; i < 3; i++) f[k++] = d.ref_v[i];
  for (int i = 0; i < 3; i++) f[k++] = d.integ[i];
  f[k++] = d.hover; f[k++] = d.k_z; f[k++] = d.yaw_ctrl; f[k++] = d.yaw_off; f[k++] = d.pose_age; f[k++] = d.mis_tau;
  f[k++] = (float)d.poses; f[k++] = (float)d.refused; f[k++] = (float)d.stale;
  for (int i = 0; i < 4; i++) f[k++] = d.rc[i];
}
