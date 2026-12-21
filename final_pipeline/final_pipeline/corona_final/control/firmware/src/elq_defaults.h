#ifndef ELQ_DEFAULTS_GEN
#define ELQ_DEFAULTS_GEN
static void elq_defaults_apply(float *p) {
  p[P_xy_K_i] = 4.898085f;
  p[P_xy_K_p] = 17.21297f;
  p[P_xy_K_v] = 14.74841f;
  p[P_xy_K_a] = 1.082194f;
  p[P_z_K_i] = 13.38519f;
  p[P_z_K_p] = 38.39496f;
  p[P_z_K_v] = 12.55538f;
  p[P_z_K_a] = 0.6373921f;
  p[P_xy_k] = 0.0096f;
  p[P_xy_tau] = 0.11f;
  p[P_xy_drag] = 0.05f;
  p[P_z_kfac] = 10.98345f;
  p[P_z_tau] = 0.05f;
  p[P_z_drag] = 0.3f;
}
#endif
