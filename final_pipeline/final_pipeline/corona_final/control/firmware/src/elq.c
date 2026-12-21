#if defined(ELQ_ONBOARD) || !defined(ELQ_FIRMWARE_TREE)
#include "elq.h"

#include <math.h>
#include <string.h>

#define G0        9.80665f
#define PI_F      3.14159265f
#define DEG       0.0174532925f


static float prm[ELQ_PARAM_COUNT];
#define PR(n) (prm[P_##n])

static const float p_def[ELQ_PARAM_COUNT] = {
#define X_DEF(n, d, lo, hi, h) d,
  ELQ_PARAM_LIST(X_DEF)
#undef X_DEF
};
static const float p_min[ELQ_PARAM_COUNT] = {
#define X_MIN(n, d, lo, hi, h) lo,
  ELQ_PARAM_LIST(X_MIN)
#undef X_MIN
};
static const float p_max[ELQ_PARAM_COUNT] = {
#define X_MAX(n, d, lo, hi, h) hi,
  ELQ_PARAM_LIST(X_MAX)
#undef X_MAX
};

#if defined(ELQ_ONBOARD) && !defined(ELQ_DEFAULTS_H)
#define ELQ_DEFAULTS_H "elq_defaults.h"
#endif
#ifdef ELQ_DEFAULTS_H
#include ELQ_DEFAULTS_H
#endif


static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static float wrap_pi(float a) {
  while (a > PI_F) a -= 2.0f * PI_F;
  while (a < -PI_F) a += 2.0f * PI_F;
  return a;
}
static int32_t tdiff(uint32_t a, uint32_t b) { return (int32_t)(a - b); }

static void sym_pack(int n, const float *P, float *s) {
  int k = 0;
  for (int i = 0; i < n; i++) for (int j = i; j < n; j++) s[k++] = P[i * n + j];
}
static void sym_unpack(int n, const float *s, float *P) {
  int k = 0;
  for (int i = 0; i < n; i++) for (int j = i; j < n; j++) { P[i * n + j] = s[k]; P[j * n + i] = s[k]; k++; }
}

static void kf_predict(int n, float *x, float *P, const float *F, const float *gvec, float u, const float *Q) {
  float xn[4], FP[16];
  for (int i = 0; i < n; i++) {
    float s = gvec[i] * u;
    for (int j = 0; j < n; j++) s += F[i * n + j] * x[j];
    xn[i] = s;
  }
  for (int i = 0; i < n; i++) x[i] = xn[i];
  for (int i = 0; i < n; i++)
    for (int j = 0; j < n; j++) {
      float s = 0;
      for (int k = 0; k < n; k++) s += F[i * n + k] * P[k * n + j];
      FP[i * n + j] = s;
    }
  for (int i = 0; i < n; i++)
    for (int j = i; j < n; j++) {
      float s = Q[i * n + j];
      for (int k = 0; k < n; k++) s += FP[i * n + k] * F[j * n + k];
      P[i * n + j] = s;
      P[j * n + i] = s;
    }
}

static float kf_update(int n, float *x, float *P, const float *h, float z, float r, float *x2, float z2, float *innov2) {
  float Ph[4], S = r, K[4];
  for (int i = 0; i < n; i++) {
    float s = 0;
    for (int j = 0; j < n; j++) s += P[i * n + j] * h[j];
    Ph[i] = s;
  }
  for (int i = 0; i < n; i++) S += h[i] * Ph[i];
  if (S <= 1e-12f) return 0.0f;
  for (int i = 0; i < n; i++) K[i] = Ph[i] / S;
  float hx = 0, hx2 = 0;
  for (int i = 0; i < n; i++) { hx += h[i] * x[i]; if (x2) hx2 += h[i] * x2[i]; }
  float inn = z - hx;
  for (int i = 0; i < n; i++) x[i] += K[i] * inn;
  if (x2) {
    float inn2 = z2 - hx2;
    for (int i = 0; i < n; i++) x2[i] += K[i] * inn2;
    if (innov2) *innov2 = inn2;
  }
  for (int i = 0; i < n; i++)
    for (int j = i; j < n; j++) {
      float v = P[i * n + j] - K[i] * Ph[j];
      P[i * n + j] = v;
      P[j * n + i] = v;
    }
  return inn;
}


typedef struct {
  uint32_t t;
  float sx[3], sy[3], sz[4];
  float Pxy[6], Pz[10];
  float af, ar;
  float yaw;
  float az;
  float qv;
  float wz;
  float sp[2], Pp[3];
  float baro, tof;
  uint8_t mf;
} hist_t;

static hist_t hist[ELQ_HIST];
static int h_head = -1, h_n = 0;

typedef struct {
  uint32_t t_cap;
  float x, y, h, yaw;
  uint8_t flags;
} meas_t;
#define ELQ_PQ 12
static meas_t pq[ELQ_PQ];
static int pq_n = 0;

typedef struct {
  uint8_t sp_valid;
  uint32_t sp_t;
  float sp_p[3], sp_v[3];
} pose_t;

static struct {
  uint8_t clk_init;
  uint32_t clk_off;
  uint32_t clk_use;
  uint8_t clk_host;
  uint32_t t_now;
  float clk_frac;
  uint32_t clk_last_rx;
  uint16_t clk_n;

  pose_t pose;
  uint32_t last_fused_cap;
  uint8_t have_pose;
  uint8_t bb_init;
  uint32_t t_last_pose;
  uint8_t gate_xy, gate_z;
  uint32_t poses, refused, stale;
  uint8_t gated_last;

  uint8_t yaw_init;
  float yaw_off;

  uint8_t host_enable;
  uint8_t cmd, cmd_seq, cmd_seq_done, cmd_new;
  uint32_t t0_host;
  uint8_t t0_valid;
  uint8_t drone_id;

  uint32_t t_tick;
  uint8_t tick_init;
  float acc_sum, roll_last, pitch_last, yaw_last;
  int acc_n;
  float baro_pending, tof_pending;
  uint8_t baro_new, tof_new;

  elq_state_e st;
  uint8_t fault;
  uint32_t t_state;
  float ref[3], ref_v[3], ref_a[3];
  float hold[3];
  float integ[3];
  float a_mod[3];
  float a_meas_f[2];
  float bz;
  float hover, k_z;
  float thr, ramp_thr;
  float u_xy[2];
  int16_t rc[4];
  uint8_t sat_xy, sat_z;
  uint8_t liftoff_cnt, lift_h_cnt;
  float nolift_t;
  float xy_lim;
  float div_t;
  float touch_t;
  float yaw_ref;
  uint8_t yaw_ref_set;
  uint8_t disarm_req;
  float cam_h, cam_yaw;
  uint32_t cam_t, cam_yaw_t;
  uint8_t cam_yaw_ok;
  float acc_lp;
  float acc_thr;
  uint8_t acc_n_above, acc_div;
  uint8_t top_done, top_on;
  float top_t, top_sum; int top_n;
  float thr_slewed;
  uint8_t slew_on;
  float yh_ref, yh_i, yh_out, yh_refnow;
  uint8_t yh_refnow_ok;
  float yh_step;
  float ramp_az;
  float az_lp, vib_var;
  uint8_t psi_init, psi_gate;
  uint16_t cyc_max, eus_max;
  float nis_xy, nis_z, qs_xy, qs_z;
  uint8_t lift_need;
  float uf_fwd, uf_rgt, uf_thr, uf_yaw;
  uint8_t uf_init;
  uint8_t yh_ref_ok;

  uint8_t mis_ok;
  float mis_tau;
  uint8_t mv_init;
  float mv_c[3][6];
  float mv_t0;

  uint8_t rx_ok, armed;
  float vbat;
  float us_fwd, us_rgt;
} S;


static void xy_mats(float *F, float *g, float *Q) {
  const float dt = ELQ_DT, d = PR(xy_drag);
  float F_[9] = { 1, dt - 0.5f * d * dt * dt, 0.5f * dt * dt,
                  0, 1 - d * dt, dt,
                  0, 0, 1 };
  float g_[3] = { 0.5f * dt * dt, dt, 0 };
  memcpy(F, F_, sizeof F_);
  memcpy(g, g_, sizeof g_);
  const float sa2 = PR(kf_xy_sig_a) * PR(kf_xy_sig_a), sb2 = PR(kf_xy_sig_b) * PR(kf_xy_sig_b) * dt;
  for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) Q[i * 3 + j] = g_[i] * g_[j] * sa2;
  Q[8] += sb2;
}

static void z_mats(float *F, float *g, float *Q) {
  const float dt = ELQ_DT;
  float F_[16] = { 1, dt, -0.5f * dt * dt, 0,
                   0, 1, -dt, 0,
                   0, 0, 1, 0,
                   0, 0, 0, 1 };
  float g_[4] = { 0.5f * dt * dt, dt, 0, 0 };
  memcpy(F, F_, sizeof F_);
  memcpy(g, g_, sizeof g_);
  const float sa2 = PR(kf_z_sig_a) * PR(kf_z_sig_a);
  for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) Q[i * 4 + j] = g_[i] * g_[j] * sa2;
  Q[10] += PR(kf_z_sig_ba) * PR(kf_z_sig_ba) * dt;
  Q[15] += PR(kf_z_sig_bb) * PR(kf_z_sig_bb) * dt;
}

static float Fxy[9], gxy[3], Qxy[9], Fz[16], gz[4], Qz[16];

static float hdg_of(const hist_t *e) { return PR(yaw_est) > 0.5f ? e->sp[0] : e->yaw + S.yaw_off; }

static void world_acc(float af, float ar, float d_hdg, float *ax, float *ay) {
  const float d = d_hdg, c = cosf(d), s = sinf(d);
  *ax = af * c - ar * s;
  *ay = af * s + ar * c;
}

static void filter_step(const hist_t *prev, hist_t *e) {
  float Pxy[9], Pz[16], ax, ay;
  sym_unpack(3, prev->Pxy, Pxy);
  sym_unpack(4, prev->Pz, Pz);
  memcpy(e->sx, prev->sx, sizeof e->sx);
  memcpy(e->sy, prev->sy, sizeof e->sy);
  memcpy(e->sz, prev->sz, sizeof e->sz);
  world_acc(e->af, e->ar, hdg_of(prev), &ax, &ay);
  {
    const float dt = ELQ_DT;
    float p0 = prev->Pp[0], p1 = prev->Pp[1], p2 = prev->Pp[2];
    e->sp[0] = wrap_pi(prev->sp[0] + (e->wz - prev->sp[1]) * dt);
    e->sp[1] = prev->sp[1];
    float n0 = p0 - 2.0f * dt * p1 + dt * dt * p2 + PR(kf_yaw_sig_g) * PR(kf_yaw_sig_g) * dt;
    float n1 = p1 - dt * p2, n2 = p2 + PR(kf_yaw_sig_bg) * PR(kf_yaw_sig_bg) * dt;
    if (e->mf & 4) {
      float r = PR(kf_yaw_sig_g) * PR(kf_yaw_sig_g) / dt, S_ = n2 + r, k0 = n1 / S_, k1 = n2 / S_, inn = e->wz - e->sp[1];
      e->sp[0] = wrap_pi(e->sp[0] + k0 * inn); e->sp[1] += k1 * inn;
      n0 -= k0 * n1; n2 -= k1 * n2; n1 -= k1 * n1;
    }
    e->Pp[0] = n0; e->Pp[1] = n1; e->Pp[2] = n2;
  }
  float Ptmp[9];
  memcpy(Ptmp, Pxy, sizeof Ptmp);
  float Qa[9];
  for (int i = 0; i < 9; i++) Qa[i] = Qxy[i] * S.qs_xy;
  kf_predict(3, e->sx, Pxy, Fxy, gxy, ax, Qa);
  kf_predict(3, e->sy, Ptmp, Fxy, gxy, ay, Qa);
  if ((e->mf & 8) && PR(kf_ramp_free) > 0.5f) {
    float Qr[16];
    for (int i = 0; i < 16; i++) Qr[i] = Qz[i] * S.qs_z + gz[i / 4] * gz[i % 4] * e->qv;
    Qr[10] += e->qv * ELQ_DT;
    kf_predict(4, e->sz, Pz, Fz, gz, e->az, Qr);
    if (e->sz[0] < 0.0f) { e->sz[0] = 0.0f; if (e->sz[1] < 0.0f) e->sz[1] = 0.0f; }
  } else {
    float Qza[16];
    for (int i = 0; i < 16; i++) Qza[i] = Qz[i] * S.qs_z;
    kf_predict(4, e->sz, Pz, Fz, gz, e->az, Qza);
  }
  if ((e->mf & 8) && PR(kf_ramp_free) <= 0.5f) { e->sz[0] = prev->sz[0]; e->sz[1] = 0.0f; }
  if (e->mf & 4) {
    e->sx[0] = prev->sx[0]; e->sy[0] = prev->sy[0]; e->sz[0] = prev->sz[0];
    e->sx[1] = e->sy[1] = e->sz[1] = 0.0f;
  }
  if (e->mf & (4 | 8 | 16)) { e->sx[2] = prev->sx[2]; e->sy[2] = prev->sy[2]; }
  if ((e->mf & 1) && PR(kf_use_baro) > 0.5f) {
    const float h[4] = { 1, 0, 0, 1 };
    float r = PR(kf_baro_sig);
    float inn = e->baro - (e->sz[0] + e->sz[3]);
    if (!S.bb_init || fabsf(inn) > 0.6f) {
      e->sz[3] = e->baro - e->sz[0];
      S.bb_init = 1;
    } else kf_update(4, e->sz, Pz, h, e->baro, r * r, 0, 0, 0);
  }
  if ((e->mf & 2) && PR(kf_use_tof) > 0.5f) {
    const float h[4] = { 1, 0, 0, 0 };
    float r = PR(kf_tof_sig);
    if (fabsf(e->tof - e->sz[0]) < 0.25f) kf_update(4, e->sz, Pz, h, e->tof, r * r, 0, 0, 0);
  }
  sym_pack(3, Pxy, e->Pxy);
  sym_pack(4, Pz, e->Pz);
}

static void filter_reset(float x, float y, float h) {
  h_n = 0;
  S.bb_init = 0;
  h_head = 0;
  hist_t *e = &hist[0];
  memset(e, 0, sizeof *e);
  e->t = S.t_tick;
  e->sx[0] = x; e->sy[0] = y; e->sz[0] = h;
  e->sz[3] = 0;
  float Pxy[9] = { 0.01f, 0, 0, 0, 0.04f, 0, 0, 0, 0.25f };
  float Pz[16] = { 0.01f, 0, 0, 0, 0, 0.04f, 0, 0, 0, 0, 0.25f, 0, 0, 0, 0, 1.0f };
  sym_pack(3, Pxy, e->Pxy);
  sym_pack(4, Pz, e->Pz);
  e->yaw = S.yaw_last;
  e->Pp[0] = 1.0f; e->Pp[2] = 0.01f;
  S.psi_init = 0; S.psi_gate = 0;
  h_n = 1;
}

static hist_t *hist_at(int k_from_head) {
  int i = h_head - k_from_head;
  while (i < 0) i += ELQ_HIST;
  return &hist[i];
}

typedef struct { uint32_t t; int16_t ix, iy, iz; uint16_t sxy, sz; int16_t h, vz, thr, az; uint8_t st, fl;
                 int16_t iyaw, psi, wz, vib, ystk; uint16_t cyc, eus;
                 int16_t x, y, vx, vy, rl, pt; uint16_t qsxy, qsz; } diag_t;
#define ELQ_DQ 32
static diag_t dq[ELQ_DQ];
static int dq_head = 0, dq_n = 0;
static uint8_t dq_lost = 0;
static int16_t s16(float v) { return (int16_t)(v > 32767.0f ? 32767 : (v < -32768.0f ? -32768 : lrintf(v))); }
static void diag_push(const hist_t *e, const meas_t *p, float rx, float ry, float rz, float sxy, float sz, uint8_t fl, float iyaw) {
  diag_t *d = &dq[dq_head];
  d->t = p->t_cap;
  d->ix = s16(rx * 1e4f); d->iy = s16(ry * 1e4f); d->iz = s16(rz * 1e4f);
  d->sxy = (uint16_t)s16(sxy * 1e4f); d->sz = (uint16_t)s16(sz * 1e4f);
  d->h = s16(e->sz[0] * 1e3f); d->vz = s16(e->sz[1] * 1e3f); d->thr = s16(S.thr); d->az = s16((e->az - e->sz[2]) * 100.0f);
  d->st = (uint8_t)S.st; d->fl = fl;
  d->iyaw = s16(iyaw / DEG * 100.0f); d->psi = s16(e->sp[0] / DEG * 100.0f); d->wz = s16(e->wz / DEG * 10.0f);
  d->vib = s16(sqrtf(fmaxf(e->qv, 0.0f)) * 1000.0f); d->ystk = s16(S.rc[3]);
  d->cyc = S.cyc_max; d->eus = S.eus_max; S.cyc_max = 0; S.eus_max = 0;
  d->x = s16(e->sx[0] * 1e3f); d->y = s16(e->sy[0] * 1e3f); d->vx = s16(e->sx[1] * 1e3f); d->vy = s16(e->sy[1] * 1e3f);
  d->rl = s16(S.rc[0]); d->pt = s16(S.rc[1]);
  d->qsxy = (uint16_t)s16(S.qs_xy * 10.0f); d->qsz = (uint16_t)s16(S.qs_z * 10.0f);
  dq_head = (dq_head + 1) % ELQ_DQ;
  if (dq_n < ELQ_DQ) dq_n++; else if (dq_lost < 255) dq_lost++;
}

static void meas_update(hist_t *e, const meas_t *p) {
  float frac = tdiff(p->t_cap, e->t) * 1e-6f;
  if (frac < 0) frac = 0;
  float iyaw = 0.0f;
  if (p->flags & 2) {
    float pred = wrap_pi(e->sp[0] + (e->wz - e->sp[1]) * frac);
    iyaw = wrap_pi(p->yaw - pred);
    if (!S.psi_init || fabsf(iyaw) > 0.6f) {
      if (!S.psi_init || ++S.psi_gate >= (uint8_t)PR(kf_gate_n)) {
        e->sp[0] = p->yaw; e->Pp[0] = PR(kf_cam_sig_yaw) * PR(kf_cam_sig_yaw); e->Pp[1] = 0.0f;
        if (!S.psi_init) { e->Pp[2] = 0.01f; }
        S.psi_init = 1; S.psi_gate = 0; iyaw = 0.0f;
      }
    } else {
      float r = PR(kf_cam_sig_yaw) * PR(kf_cam_sig_yaw), S_ = e->Pp[0] + r, k0 = e->Pp[0] / S_, k1 = e->Pp[1] / S_;
      e->sp[0] = wrap_pi(e->sp[0] + k0 * iyaw); e->sp[1] += k1 * iyaw;
      float p0 = e->Pp[0], p1 = e->Pp[1];
      e->Pp[0] = p0 - k0 * p0; e->Pp[1] = p1 - k0 * p1; e->Pp[2] -= k1 * p1;
      S.psi_gate = 0;
    }
  }
  if (p->flags & 2) {
    float m = wrap_pi(p->yaw - e->yaw);
    if (!S.yaw_init) { S.yaw_off = m; S.yaw_init = 1; }
    else S.yaw_off = wrap_pi(S.yaw_off + PR(yaw_k) * wrap_pi(m - S.yaw_off));
  }
  float Pxy[9], Pz[16];
  sym_unpack(3, e->Pxy, Pxy);
  sym_unpack(4, e->Pz, Pz);
  float rx = p->x - (e->sx[0] + e->sx[1] * frac), ry = p->y - (e->sy[0] + e->sy[1] * frac);
  float rz = p->h - (e->sz[0] + e->sz[1] * frac);
  uint8_t ok_xy = sqrtf(rx * rx + ry * ry) < PR(kf_gate), ok_z = fabsf(rz) < PR(kf_gate);
  S.gated_last = !(ok_xy && ok_z);
  {
    float cxa = PR(kf_cam_sig_xy), cza = PR(kf_cam_sig_z);
    float Sxy = fmaxf(Pxy[0], 0.0f) + cxa * cxa, Sz_ = fmaxf(Pz[0], 0.0f) + cza * cza;
    if (ok_xy == 1) S.nis_xy += 0.05f * (0.5f * (rx * rx + ry * ry) / Sxy - S.nis_xy);
    if (ok_z == 1) S.nis_z += 0.05f * (rz * rz / Sz_ - S.nis_z);
    if (PR(kf_adapt) > 0.5f) {
      S.qs_xy = clampf(S.qs_xy * expf(PR(kf_adapt_rate) * clampf(S.nis_xy - 1.0f, -1.0f, 5.0f)), 1.0f, 1000.0f);
      S.qs_z = clampf(S.qs_z * expf(PR(kf_adapt_rate) * clampf(S.nis_z - 1.0f, -1.0f, 5.0f)), 1.0f, 1000.0f);
    } else { S.qs_xy = 1.0f; S.qs_z = 1.0f; }
  }
  {
    float cx = PR(kf_cam_sig_xy), cz = PR(kf_cam_sig_z);
    diag_push(e, p, rx, ry, rz, sqrtf(fmaxf(Pxy[0], 0.0f) + cx * cx), sqrtf(fmaxf(Pz[0], 0.0f) + cz * cz),
              (uint8_t)((ok_xy ? 0 : 1) | (ok_z ? 0 : 2) | ((p->flags & 2) ? 4 : 0)), iyaw);
  }
  if (!ok_xy) { if (++S.gate_xy >= (uint8_t)PR(kf_gate_n)) ok_xy = 2; }
  else S.gate_xy = 0;
  if (!ok_z) { if (++S.gate_z >= (uint8_t)PR(kf_gate_n)) ok_z = 2; }
  else S.gate_z = 0;
  if (ok_xy == 2) {
    e->sx[0] = p->x; e->sy[0] = p->y;
    e->sx[1] = e->sy[1] = 0.0f;
    e->sx[2] = e->sy[2] = 0.0f;
    float P0[9] = { 0.01f, 0, 0, 0, 0.04f, 0, 0, 0, 0.25f };
    memcpy(Pxy, P0, sizeof P0);
    S.gate_xy = 0;
  } else if (ok_xy) {
    const float h3[3] = { 1, 0, 0 };
    float r = PR(kf_cam_sig_xy), inn2, bx = e->sx[2], by = e->sy[2];
    kf_update(3, e->sx, Pxy, h3, p->x - e->sx[1] * frac, r * r, e->sy, p->y - e->sy[1] * frac, &inn2);
    if (e->mf & (4 | 8 | 16)) { e->sx[2] = bx; e->sy[2] = by; }
    if (e->mf & 4) { e->sx[1] = e->sy[1] = 0.0f; }
  }
  if (ok_z == 2) {
    e->sz[0] = p->h;
    e->sz[1] = 0.0f;
    Pz[0] += 0.01f; Pz[5] += 0.04f;
    S.gate_z = 0;
  } else if (ok_z) {
    const float h4[4] = { 1, 0, 0, 0 };
    float r = PR(kf_cam_sig_z);
    kf_update(4, e->sz, Pz, h4, p->h - e->sz[1] * frac, r * r, 0, 0, 0);
  }
  if (!ok_xy && !ok_z) S.refused++;
  else S.t_last_pose = p->t_cap;
  sym_pack(3, Pxy, e->Pxy);
  sym_pack(4, Pz, e->Pz);
  S.poses++;
}

static void fuse_pending(void) {
  int start = 0, kk[ELQ_PQ], kmax = -1;
  if (!pq_n) return;
  uint8_t ground = S.st == ELQ_OFF || S.st == ELQ_IDLE || S.st == ELQ_LANDED || S.st == ELQ_KILLED;
  if (S.have_pose && ground && tdiff(S.t_tick, S.t_last_pose) > 500000) S.have_pose = 0;
  if (h_n == 0 || !S.have_pose) {
    const meas_t *p = &pq[0];
    filter_reset(p->x, p->y, p->h);
    S.have_pose = 1;
    S.last_fused_cap = p->t_cap;
    S.t_last_pose = p->t_cap;
    if (p->flags & 2) { S.yaw_off = wrap_pi(p->yaw - S.yaw_last); S.yaw_init = 1; }
    S.poses++;
    start = 1;
  }
  for (int i = 0; i < pq_n; i++) kk[i] = -1;
  for (int i = start; i < pq_n; i++) {
    const meas_t *p = &pq[i];
    if (tdiff(p->t_cap, S.last_fused_cap) <= 0) { S.stale++; continue; }
    float age = tdiff(hist_at(0)->t, p->t_cap) * 1e-6f;
    if (age > PR(kf_max_age) || age < -0.05f) { S.stale++; continue; }
    int k = 0;
    while (k < h_n - 1 && tdiff(hist_at(k)->t, p->t_cap) > 0) k++;
    kk[i] = k;
    S.last_fused_cap = p->t_cap;
    if (k > kmax) kmax = k;
  }
  for (int j = kmax; j >= 0; j--) {
    if (j < kmax) filter_step(hist_at(j + 1), hist_at(j));
    for (int i = start; i < pq_n; i++) if (kk[i] == j) meas_update(hist_at(j), &pq[i]);
  }
  pq_n = 0;
}


static float smooth_in(float t, float T, int d) {
  if (T <= 0 || t >= T) return d == 0 ? 1.0f : 0.0f;
  if (t <= 0) return 0.0f;
  float k = PI_F / T;
  if (d == 0) return 0.5f - 0.5f * cosf(k * t);
  if (d == 1) return 0.5f * k * sinf(k * t);
  return 0.5f * k * k * cosf(k * t);
}

static float mis_lap_time(void) {
  if (PR(m_r) < 0.01f || PR(m_speed) <= 0.0f || PR(m_dur) <= 0.0f) return 0.0f;
  return PR(m_dur) * 2.0f * PI_F * PR(m_r) / PR(m_speed);
}
static float mis_t_end(void) {
  if ((int)PR(m_type) == 1) {
    float Tc = mis_lap_time();
    return Tc + fminf(PR(m_ramp_v), Tc);
  }
  return PR(m_dur);
}

static void mis_eval(float tau, float *p, float *v, float *a) {
  const float Tend = mis_t_end();
  if (tau < 0) tau = 0;
  if (tau > Tend) tau = Tend;
  const int type = (int)PR(m_type);
  const float W = 2.0f * PI_F * PR(m_f), A = PR(m_az), Trw = fminf(PR(m_ramp_w), 0.5f * Tend);
  float g0 = smooth_in(tau, Trw, 0) * smooth_in(Tend - tau, Trw, 0);
  float g1 = smooth_in(tau, Trw, 1) * smooth_in(Tend - tau, Trw, 0) - smooth_in(tau, Trw, 0) * smooth_in(Tend - tau, Trw, 1);
  float g2 = smooth_in(tau, Trw, 2) * smooth_in(Tend - tau, Trw, 0) - 2.0f * smooth_in(tau, Trw, 1) * smooth_in(Tend - tau, Trw, 1)
             + smooth_in(tau, Trw, 0) * smooth_in(Tend - tau, Trw, 2);
  if (Tend <= 0) { g0 = 0; g1 = 0; g2 = 0; }
  const float ph = W * tau + PR(m_wphase), sn = sinf(ph), cs = cosf(ph);
  const float w0 = g0 * sn, w1 = g1 * sn + g0 * W * cs, w2 = g2 * sn + 2.0f * g1 * W * cs - g0 * W * W * sn;
  p[2] = PR(m_h) + A * w0;
  v[2] = A * w1;
  a[2] = A * w2;
  if (type == 1) {
    const float r = PR(m_r), w = PR(m_speed) / fmaxf(r, 0.01f);
    const float Tr = fminf(PR(m_ramp_v), mis_lap_time());
    float s, sd, Sint;
    if (Tr <= 0) { s = 1; sd = 0; Sint = tau; }
    else if (tau < Tr) {
      float k = PI_F / Tr;
      s = 0.5f - 0.5f * cosf(k * tau); sd = 0.5f * k * sinf(k * tau);
      Sint = 0.5f * tau - 0.5f * sinf(k * tau) / k;
    } else if (tau > Tend - Tr) {
      float u = Tend - tau, k = PI_F / Tr;
      s = 0.5f - 0.5f * cosf(k * u); sd = -0.5f * k * sinf(k * u);
      Sint = (Tend - Tr) - (0.5f * u - 0.5f * sinf(k * u) / k);
    } else { s = 1; sd = 0; Sint = 0.5f * Tr + (tau - Tr); }
    const float dir = PR(m_dir) >= 0 ? 1.0f : -1.0f;
    const float th = PR(m_slot) + dir * w * Sint, thd = dir * w * s, thdd = dir * w * sd;
    const float c = cosf(th), sn2 = sinf(th);
    p[0] = PR(m_cx) + r * c;           p[1] = PR(m_cy) + r * sn2;
    v[0] = -r * thd * sn2;             v[1] = r * thd * c;
    a[0] = -r * thdd * sn2 - r * thd * thd * c;
    a[1] = r * thdd * c - r * thd * thd * sn2;
  } else {
    const float cp = cosf(PR(m_psi)), sp = sinf(PR(m_psi)), L = PR(m_alat);
    p[0] = PR(m_cx) + PR(m_slot) * cp - L * w0 * sp;
    p[1] = PR(m_cy) + PR(m_slot) * sp + L * w0 * cp;
    v[0] = -L * w1 * sp; v[1] = L * w1 * cp;
    a[0] = -L * w2 * sp; a[1] = L * w2 * cp;
  }
}

static uint8_t mis_check(void) {
  float p[3], v[3], a[3];
  if (PR(m_id) > 0.5f && S.drone_id && (uint8_t)PR(m_id) != S.drone_id) return 0;
  if (PR(m_h) + PR(m_az) > PR(h_max) - 0.1f) return 0;
  if (PR(m_h) - PR(m_az) < 0.2f) return 0;
  for (int i = 0; i <= 20; i++) {
    mis_eval(mis_t_end() * i / 20.0f, p, v, a);
    if (fabsf(p[0]) > PR(fence_xy) - 0.1f || fabsf(p[1]) > PR(fence_xy) - 0.1f) return 0;
  }
  if ((int)PR(m_type) == 1 && (PR(m_r) < 0.05f || PR(m_speed) <= 0)) return 0;
  return 1;
}

static void quintic(float p0, float v0, float a0, float p1, float v1, float a1, float T, float *c) {
  float T2 = T * T, T3 = T2 * T, T4 = T3 * T, T5 = T4 * T;
  c[0] = p0; c[1] = v0; c[2] = 0.5f * a0;
  float r0 = p1 - (p0 + v0 * T + 0.5f * a0 * T2), r1 = v1 - (v0 + a0 * T), r2 = a1 - a0;
  c[3] = (10.0f * r0 - 4.0f * r1 * T + 0.5f * r2 * T2) / T3;
  c[4] = (-15.0f * r0 + 7.0f * r1 * T - r2 * T2) / T4;
  c[5] = (6.0f * r0 - 3.0f * r1 * T + 0.5f * r2 * T2) / T5;
}
static void qeval(const float *c, float t, float *p, float *v, float *a) {
  *p = c[0] + t * (c[1] + t * (c[2] + t * (c[3] + t * (c[4] + t * c[5]))));
  *v = c[1] + t * (2 * c[2] + t * (3 * c[3] + t * (4 * c[4] + t * 5 * c[5])));
  *a = 2 * c[2] + t * (6 * c[3] + t * (12 * c[4] + t * 20 * c[5]));
}


static void go(elq_state_e st) {
  if (S.st == st) return;
  S.st = st;
  S.t_state = S.t_tick;
  S.touch_t = 0;
  if (st == ELQ_LAND) {
    S.hold[0] = S.ref[0]; S.hold[1] = S.ref[1];
    S.ref_v[0] = S.ref_v[1] = 0; S.ref_a[0] = S.ref_a[1] = 0;
  }
  if (st == ELQ_HOLD) {
    for (int i = 0; i < 3; i++) { S.hold[i] = S.ref[i]; }
  }
  if (st == ELQ_MISSION) S.mv_init = 0;
}

static float lpf_a(float hz) { if (hz <= 0.0f) return 1.0f; float w = 2.0f * 3.14159265f * hz * ELQ_DT; return w / (1.0f + w); }

static float st_time(void) { return tdiff(S.t_tick, S.t_state) * 1e-6f; }

static void profile(int ax, float target, float vmax, float amax) {
  const float dt = ELQ_DT;
  float d = target - S.ref[ax];
  float vdes = (d > 0 ? 1.0f : -1.0f) * fminf(vmax, sqrtf(2.0f * amax * fabsf(d)));
  if (fabsf(d) < 1e-4f) vdes = 0;
  float dv = clampf(vdes - S.ref_v[ax], -amax * dt, amax * dt);
  S.ref_v[ax] += dv;
  S.ref_a[ax] = dv / dt;
  S.ref[ax] += S.ref_v[ax] * dt;
}

static void set_ref_point(const float *p) {
  for (int i = 0; i < 3; i++) { S.ref[i] = p[i]; S.ref_v[i] = 0; S.ref_a[i] = 0; }
}

static void control_reset(float hover) {
  for (int i = 0; i < 3; i++) { S.integ[i] = 0; S.a_mod[i] = 0; }
  S.a_meas_f[0] = S.a_meas_f[1] = 0;
  S.bz = 0;
  S.hover = hover;
  S.k_z = PR(z_kfac) / fmaxf(200.0f, S.hover - 1000.0f);
  S.u_xy[0] = S.u_xy[1] = 0;
  S.uf_init = 0;
}

static void lqr(const hist_t *e, uint8_t xy_on, uint8_t z_on, uint8_t integrate_xy, uint8_t integrate_z, float *roll_rc,
                float *pitch_rc, float *thr_rc) {
  const float dt = ELQ_DT;
  const float h = e->sz[0];
  float ax_m, ay_m;
  world_acc(e->af, e->ar, hdg_of(e), &ax_m, &ay_m);
  const float al = 1.0f - expf(-2.0f * PI_F * PR(xy_a_lpf_hz) * dt);
  S.a_meas_f[0] += al * (ax_m - S.a_meas_f[0]);
  S.a_meas_f[1] += al * (ay_m - S.a_meas_f[1]);
  float u[2] = { 0, 0 };
  const float *sxy[2] = { e->sx, e->sy };
  const float Kxy[4] = { PR(xy_K_i), PR(xy_K_p), PR(xy_K_v), PR(xy_K_a) };
  for (int k = 0; k < 2 && xy_on; k++) {
    const float *s = sxy[k];
    float a = PR(xy_a_src) > 0.5f ? S.a_meas_f[k] : S.a_mod[k];
    float a_t = S.ref_a[k] + PR(xy_drag) * S.ref_v[k] - s[2];
    float ep = s[0] - S.ref[k], ev = s[1] - S.ref_v[k], ea = a - a_t;
    float acmd = a_t - (Kxy[0] * S.integ[k] + Kxy[1] * ep + Kxy[2] * ev + Kxy[3] * ea);
    u[k] = acmd / PR(xy_k);
    if (integrate_xy && h > PR(xy_int_above) && !S.sat_xy)
      S.integ[k] = clampf(S.integ[k] + ep * dt, -PR(xy_i_lim), PR(xy_i_lim));
  }
  const float d = hdg_of(e), c = cosf(d), sn = sinf(d), L = S.xy_lim > 0 ? fminf(S.xy_lim, PR(xy_u_lim)) : PR(xy_u_lim);
  float fwd = u[0] * c + u[1] * sn + PR(trim_pitch), rgt = -u[0] * sn + u[1] * c + PR(trim_roll);
  S.sat_xy = (fabsf(fwd) > L || fabsf(rgt) > L);
  fwd = clampf(fwd, -L, L);
  rgt = clampf(rgt, -L, L);
  if (!(S.uf_init & 1)) { S.uf_fwd = fwd; S.uf_rgt = rgt; S.uf_init |= 1; }
  { float a = lpf_a(PR(u_lpf_hz)); S.uf_fwd += a * (fwd - S.uf_fwd); S.uf_rgt += a * (rgt - S.uf_rgt); }
  fwd = S.uf_fwd; rgt = S.uf_rgt;
  if (PR(u_slew) > 0.0f) {
    if (!(S.uf_init & 8)) { S.us_fwd = fwd; S.us_rgt = rgt; S.uf_init |= 8; }
    float st = PR(u_slew) * ELQ_DT;
    S.us_fwd = clampf(fwd, S.us_fwd - st, S.us_fwd + st); S.us_rgt = clampf(rgt, S.us_rgt - st, S.us_rgt + st);
    fwd = S.us_fwd; rgt = S.us_rgt;
  } else S.uf_init &= (uint8_t)~8;
  S.u_xy[0] = (fwd - PR(trim_pitch)) * c - (rgt - PR(trim_roll)) * sn;
  S.u_xy[1] = (fwd - PR(trim_pitch)) * sn + (rgt - PR(trim_roll)) * c;
  for (int k = 0; k < 2; k++) S.a_mod[k] += dt / PR(xy_tau) * (PR(xy_k) * S.u_xy[k] - S.a_mod[k]);
  *pitch_rc = 1500.0f + fwd;
  *roll_rc = 1500.0f + rgt;

  if (!z_on) return;
  const float Kz[4] = { PR(z_K_i), PR(z_K_p), PR(z_K_v), PR(z_K_a) };
  if (h > 0.08f && PR(z_lb) > 0) {
    float a_true = e->az - e->sz[2];
    float bm = a_true - (S.a_mod[2] - PR(z_drag) * e->sz[1]);
    S.bz = clampf(S.bz + PR(z_lb) * dt * (bm - S.bz), -PR(z_b_lim), PR(z_b_lim));
  }
  float a_t = S.ref_a[2] + PR(z_drag) * S.ref_v[2] - S.bz;
  float ep = h - S.ref[2], ev = e->sz[1] - S.ref_v[2], ea = S.a_mod[2] - a_t;
  float acmd = a_t - (Kz[0] * S.integ[2] + Kz[1] * ep + Kz[2] * ev + Kz[3] * ea);
  float thr = S.hover + acmd / S.k_z;
  S.sat_z = (thr < PR(z_thr_min) || thr > PR(z_thr_max));
  thr = clampf(thr, PR(z_thr_min), PR(z_thr_max));
  if (S.slew_on) {
    float stp = PR(to_slew) * ELQ_DT, ts = clampf(thr, S.thr_slewed - stp, S.thr_slewed + stp);
    if (ts != thr) S.sat_z = 1;
    thr = ts;
  }
  S.thr_slewed = thr;
  if (!(S.uf_init & 2)) { S.uf_thr = thr; S.uf_init |= 2; }
  S.uf_thr += lpf_a(PR(thr_lpf_hz)) * (thr - S.uf_thr);
  thr = S.uf_thr;
  if (integrate_z && h > PR(z_int_above)) {
    float ni = clampf(S.integ[2] + ep * dt, -PR(z_i_lim), PR(z_i_lim));
    uint8_t hi = thr >= PR(z_thr_max), lo = thr <= PR(z_thr_min);
    if (!S.sat_z || (hi && ni > S.integ[2]) || (lo && ni < S.integ[2])) S.integ[2] = ni;
  }
  S.a_mod[2] += dt / PR(z_tau) * (S.k_z * (thr - S.hover) - S.a_mod[2]);
  *thr_rc = thr;
}

static uint8_t gains_ok(void) { return PR(xy_K_p) > 0 && PR(xy_K_v) > 0 && PR(z_K_p) > 0 && PR(z_K_v) > 0; }

static void control_tick(const elq_in_t *in, elq_out_t *out) {
  const hist_t *e = hist_at(0);
  const float h = e->sz[0];
  const float pose_age = S.have_pose ? tdiff(S.t_tick, S.t_last_pose) * 1e-6f : 99.0f;
  uint8_t enabled = in->armed && in->enable_sw && S.host_enable && gains_ok();
  float roll = 1500, pitch = 1500, thr = 1000, yaw = 1500;
  uint8_t xy_on = 0, z_on = 0, ixy = 0, iz = 0;

  S.disarm_req = 0;
  if (!in->armed) {
    go(ELQ_OFF);
    S.fault = 0;
  } else if (!enabled) {
    if (S.st != ELQ_OFF) go(ELQ_OFF);
  } else if (S.st == ELQ_OFF) {
    if (S.have_pose && pose_age < 0.3f) {
      if (h > 0.15f && in->host_rc[2] > 1300) {
        control_reset((float)in->host_rc[2]);
        float p[3] = { e->sx[0], e->sy[0], h };
        set_ref_point(p);
        go(ELQ_HOLD);
      } else {
        control_reset(PR(hover_nom));
        go(ELQ_IDLE);
      }
    }
  }

  if (S.cmd_new) {
    S.cmd_new = 0;
    uint8_t c = S.cmd;
    if (c == ELQ_CMD_KILL && S.st != ELQ_OFF) go(ELQ_KILLED);
    else if (c == ELQ_CMD_TAKEOFF && S.st == ELQ_IDLE && S.have_pose && pose_age < 0.3f && fabsf(e->sx[1]) < 0.15f &&
             fabsf(e->sy[1]) < 0.15f && fabsf(e->sz[1]) < 0.15f && S.gate_xy == 0 && S.gate_z == 0) {
      control_reset(PR(hover_nom));
      hist_at(0)->sx[2] = hist_at(0)->sy[2] = 0.0f;
      S.ramp_az = 0.0f;
      S.acc_thr = S.acc_lp > 0.0f ? S.acc_lp * PR(to_liftoff_acc_g) : 0.0f;
      S.acc_n_above = 0;
      S.top_done = S.top_on = 0; S.slew_on = 0;
      S.yh_ref_ok = 0; S.yh_i = 0.0f; S.yh_out = 0.0f; S.yh_refnow_ok = 0;
      if (PR(yaw_est) > 0.5f && S.psi_init) { S.yh_ref = hist_at(0)->sp[0]; S.yh_ref_ok = 1; }
      else if (S.cam_yaw_ok && tdiff(S.t_now, S.cam_yaw_t) < (int32_t)(PR(yh_fresh_s) * 1e6f)) { S.yh_ref = S.cam_yaw; S.yh_ref_ok = 1; }
      float p[3] = { e->sx[0], e->sy[0], h };
      set_ref_point(p);
      S.hold[0] = e->sx[0]; S.hold[1] = e->sy[0];
      S.ramp_thr = PR(to_thr_start);
      S.liftoff_cnt = S.lift_h_cnt = 0;
      S.nolift_t = 0;
      S.div_t = 0;
      go(ELQ_RAMP);
    } else if (c == ELQ_CMD_LAND && (S.st >= ELQ_RAMP && S.st <= ELQ_STREAM)) go(ELQ_LAND);
    else if (c == ELQ_CMD_HOLD && (S.st == ELQ_MISSION || S.st == ELQ_STREAM || S.st == ELQ_HOLD)) go(ELQ_HOLD);
    else if (c == ELQ_CMD_START && (S.st == ELQ_HOLD || S.st == ELQ_MISSION) && S.t0_valid && S.mis_ok) {
      float tau = (float)tdiff(S.t_tick - S.clk_use, S.t0_host) * 1e-6f;
      if (tau < -1.0f) { S.st = ELQ_HOLD; go(ELQ_MISSION); }
    } else if (c == ELQ_CMD_STREAM && (S.st == ELQ_HOLD || S.st == ELQ_MISSION)) go(ELQ_STREAM);
  }

  if (S.st >= ELQ_RAMP && S.st <= ELQ_STREAM) {
    if (pose_age > PR(blind_land_s)) { S.fault |= ELQ_FAULT_BLIND; go(ELQ_LAND); }
    if (h > PR(h_max)) { S.fault |= ELQ_FAULT_CEILING; go(ELQ_LAND); }
    if (fabsf(e->sx[0]) > PR(fence_xy) || fabsf(e->sy[0]) > PR(fence_xy)) { S.fault |= ELQ_FAULT_FENCE; go(ELQ_LAND); }
    if (in->battery_crit) { S.fault |= ELQ_FAULT_BATTERY; go(ELQ_LAND); }
  }
  if (S.st >= ELQ_IDLE && S.st <= ELQ_LAND && (fabsf(in->roll) > PR(tilt_kill_deg) * DEG || fabsf(in->pitch) > PR(tilt_kill_deg) * DEG)) {
    S.fault |= ELQ_FAULT_TILT;
    go(ELQ_KILLED);
  }

  if (S.st >= ELQ_CLIMB && S.st <= ELQ_STREAM) {
    S.nolift_t = (S.thr >= PR(z_thr_max) - 1.0f && h < 0.15f) ? S.nolift_t + ELQ_DT : 0.0f;
    if (S.nolift_t > 2.0f) { S.fault |= ELQ_FAULT_RAMP; go(ELQ_LANDED); }
  }
  if (S.st >= ELQ_CLIMB && S.st <= ELQ_STREAM && !(pose_age > 0.5f)) {
    float dx = e->sx[0] - S.ref[0], dy = e->sy[0] - S.ref[1];
    S.div_t = (dx * dx + dy * dy > 0.09f && S.sat_xy) ? S.div_t + ELQ_DT : 0.0f;
    if (S.div_t > 0.5f) { S.fault |= ELQ_FAULT_FENCE; go(h < 0.3f ? ELQ_KILLED : ELQ_LAND); }
  }
  if (S.st >= ELQ_CLIMB && S.st <= ELQ_STREAM && h > S.ref[2] + PR(to_ceiling_over)) { S.fault |= ELQ_FAULT_CEILING; go(ELQ_LAND); }
  const uint8_t blind = pose_age > 0.5f;
  switch (S.st) {
    case ELQ_OFF:
      break;
    case ELQ_IDLE:
      thr = 1000;
      if (++S.acc_div >= 2) {
        S.acc_div = 0;
        S.acc_lp = S.acc_lp <= 0.0f ? in->acc_zb_g : S.acc_lp + 0.15f * (in->acc_zb_g - S.acc_lp);
      }
      break;
    case ELQ_RAMP: {
      S.ramp_thr += PR(to_ramp) * ELQ_DT;
      thr = S.ramp_thr;
      if (++S.acc_div >= 2) {
        S.acc_div = 0;
        S.acc_n_above = (S.acc_thr > 0.0f && in->acc_zb_g > S.acc_thr) ? S.acc_n_above + 1 : 0;
      }
      uint8_t lift_imu = S.acc_n_above >= 3 && PR(kf_ramp_free) <= 0.5f;
      uint8_t lift_cam = tdiff(S.t_now, S.cam_t) < 300000 && S.cam_h > PR(to_liftoff_h);
      if (PR(kf_ramp_free) > 0.5f) {
        float Pz[16];
        sym_unpack(4, e->Pz, Pz);
        lift_cam = lift_cam && h > 0.0f;
        if (h > PR(to_liftoff_h) && h > 3.0f * sqrtf(fmaxf(Pz[0], 0.0f)) && e->sz[1] > 0.0f) lift_cam = 1;
      }
      S.ramp_az += 0.1f * ((e->az - e->sz[2]) - S.ramp_az);
      if (lift_imu || lift_cam) {
        if (PR(to_bumpless) > 0.5f) {
          float kz = PR(z_kfac) / fmaxf(200.0f, S.ramp_thr - 1000.0f);
          control_reset(S.ramp_thr - clampf(S.ramp_az, -3.0f, 3.0f) / kz);
          S.ref[2] = fmaxf(h, 0.0f);
          S.ref_v[2] = clampf(e->sz[1], 0.0f, PR(to_climb_fast_v));
        } else {
          control_reset(S.ramp_thr - (lift_imu ? PR(to_imu_hover_off) : 0.0f));
          S.ref[2] = fmaxf(h, 0.0f);
          S.ref_v[2] = 0;
        }
        S.thr_slewed = S.ramp_thr;
        S.slew_on = 1;
        go(ELQ_CLIMB);
      } else if (S.ramp_thr > PR(to_hover_max)) {
        S.fault |= ELQ_FAULT_RAMP;
        go(ELQ_LANDED);
      }
      {
        float rl, pt, tz;
        S.xy_lim = PR(to_xy_lim);
        lqr(e, 1, 0, 0, 0, &rl, &pt, &tz);
        S.xy_lim = 0.0f;
        roll = rl; pitch = pt;
      }
      thr = S.ramp_thr;
      break;
    }
    case ELQ_CLIMB:
      if (h < 0.15f) S.xy_lim = PR(to_xy_lim);
      profile(0, S.hold[0], 0.3f, 0.3f);
      profile(1, S.hold[1], 0.3f, 0.3f);
      profile(2, PR(to_h), h < PR(to_fast_until) ? PR(to_climb_fast_v) : PR(to_climb_v), PR(to_climb_a));
      if (PR(to_ref_lead) > 0.0f && S.ref[2] > h + PR(to_ref_lead)) {
        S.ref[2] = h + PR(to_ref_lead);
        S.ref_v[2] = fminf(S.ref_v[2], fmaxf(e->sz[1], 0.0f));
        S.ref_a[2] = 0.0f;
      }
      xy_on = z_on = 1; ixy = h >= 0.15f; iz = 1;
      if (fabsf(S.ref[2] - PR(to_h)) < 0.005f && fabsf(S.ref_v[2]) < 0.01f) {
        go(ELQ_HOLD);
        S.top_on = 1; S.top_t = 0; S.top_sum = 0; S.top_n = 0;
      } else if (st_time() > PR(to_max_s)) { S.fault |= ELQ_FAULT_RAMP; go(ELQ_LAND); }
      break;
    case ELQ_HOLD:
      set_ref_point(S.hold);
      xy_on = z_on = 1; ixy = iz = !blind;
      break;
    case ELQ_MISSION: {
      float tau = (float)tdiff(S.t_tick - S.clk_use, S.t0_host) * 1e-6f;
      S.mis_tau = tau;
      float p[3], v[3], a[3];
      if (blind && PR(blind_mode) > 0.5f) {
        go(ELQ_HOLD);
        set_ref_point(S.hold);
      } else if (tau < 0) {
        if (!S.mv_init) {
          mis_eval(0, p, v, a);
          float T = -tau;
          for (int i = 0; i < 3; i++) quintic(S.ref[i], 0, 0, p[i], v[i], a[i], T, S.mv_c[i]);
          S.mv_t0 = tau;
          S.mv_init = 1;
        }
        float t = tau - S.mv_t0;
        for (int i = 0; i < 3; i++) qeval(S.mv_c[i], t, &S.ref[i], &S.ref_v[i], &S.ref_a[i]);
      } else {
        mis_eval(tau, p, v, a);
        if (tau > mis_t_end()) { v[0] = v[1] = v[2] = 0; a[0] = a[1] = a[2] = 0; }
        for (int i = 0; i < 3; i++) { S.ref[i] = p[i]; S.ref_v[i] = v[i]; S.ref_a[i] = a[i]; }
      }
      xy_on = z_on = 1; ixy = iz = !blind;
      break;
    }
    case ELQ_STREAM: {
      float age = tdiff(S.t_tick, S.pose.sp_t) * 1e-6f;
      if (S.pose.sp_valid && age < PR(stream_timeout)) {
        for (int i = 0; i < 3; i++) {
          S.ref[i] = S.pose.sp_p[i] + S.pose.sp_v[i] * age;
          S.ref_v[i] = S.pose.sp_v[i];
          S.ref_a[i] = 0;
        }
        S.hold[0] = S.ref[0]; S.hold[1] = S.ref[1]; S.hold[2] = S.ref[2];
      } else set_ref_point(S.hold);
      xy_on = z_on = 1; ixy = iz = !blind;
      break;
    }
    case ELQ_LAND: {
      if (blind) {
        S.hold[0] = e->sx[0]; S.hold[1] = e->sy[0];
        S.xy_lim = 40.0f;
      }
      S.ref[0] = S.hold[0]; S.ref[1] = S.hold[1];
      S.ref_v[0] = S.ref_v[1] = S.ref_a[0] = S.ref_a[1] = 0;
      profile(2, -0.3f, PR(land_v), 0.5f);
      xy_on = z_on = 1; ixy = 0; iz = 0;
      uint8_t low = h < PR(land_touch_h);
      uint8_t stuck = (S.thr <= PR(z_thr_min) + 1.0f) && fabsf(e->sz[1]) < 0.05f && S.ref[2] < h - 0.1f;
      S.touch_t = (low || stuck) ? S.touch_t + ELQ_DT : 0;
      if (S.touch_t > (low ? 0.3f : 0.6f)) go(ELQ_LANDED);
      break;
    }
    case ELQ_LANDED:
      thr = 1000;
      if (!in->rx_ok && st_time() > 0.5f) S.disarm_req = 1;
      break;
    case ELQ_KILLED:
      thr = 1000;
      S.disarm_req = 1;
      break;
  }

  if (xy_on || z_on) {
    float rl = 1500, pt = 1500, tz = S.thr;
    lqr(e, xy_on, z_on, ixy, iz, &rl, &pt, &tz);
    S.xy_lim = 0.0f;
    roll = rl; pitch = pt;
    if (z_on) thr = tz;
  }
  if (!z_on) S.thr_slewed = thr;
  S.lift_need = z_on && (thr >= PR(z_thr_max) - 1.0f || (PR(yh_h_drop) > 0.0f && h < S.ref[2] - PR(yh_h_drop)));
  if (S.top_on && !S.top_done && (S.st == ELQ_HOLD || S.st == ELQ_MISSION)) {
    S.top_t += ELQ_DT;
    if (S.top_t > 0.5f * PR(to_hold_s)) { S.top_sum += thr; S.top_n++; }
    if (S.top_t >= PR(to_hold_s)) {
      if (S.top_n > 10) {
        float nh = S.top_sum / S.top_n, dl = nh - S.hover;
        S.bz = clampf(S.bz + dl * S.k_z, -PR(z_b_lim), PR(z_b_lim));
        S.hover = nh;
      }
      S.top_done = 1;
    }
  }
  S.thr = thr;

  if (PR(yh_on) > 0.5f && S.st >= ELQ_RAMP && S.st <= ELQ_LAND && S.yh_ref_ok) {
    uint8_t est = PR(yaw_est) > 0.5f && S.psi_init;
    float yref = S.yh_ref;
    if (S.st == ELQ_MISSION && PR(m_yaw_mode) > 0.5f) {
      float tau = (float)tdiff(S.t_tick - S.clk_use, S.t0_host) * 1e-6f;
      if (tau > 0.0f) {
        float ph = sinf(2.0f * 3.14159265f * tau / PR(m_yaw_period));
        float want = PR(m_yaw_amp) * (PR(m_yaw_mode) < 1.5f ? ph : (ph >= 0.0f ? 1.0f : -1.0f));
        if (PR(m_yaw_mode) > 1.5f) {
          float maxd = PR(yh_k) * PR(yh_max) * 0.5f * DEG * ELQ_DT;
          S.yh_step = S.yh_step + clampf(want - S.yh_step, -maxd, maxd);
          want = S.yh_step;
        }
        yref = wrap_pi(yref + want);
      }
    }
    float yrate = (S.yh_refnow_ok ? wrap_pi(yref - S.yh_refnow) / ELQ_DT : 0.0f) / DEG;
    S.yh_refnow = yref; S.yh_refnow_ok = 1;
    if (est || (S.cam_yaw_ok && tdiff(S.t_now, S.cam_yaw_t) < (int32_t)(PR(yh_fresh_s) * 1e6f))) {
      float ed = wrap_pi(yref - (est ? hist_at(0)->sp[0] : S.cam_yaw)) / DEG;
      float kp_ = PR(yh_bw) > 0.0f ? PR(yh_bw) / PR(yh_k) : PR(yh_kp);
      float slip = PR(yh_slip) * fminf(PR(yh_max) / fmaxf(kp_, 1e-3f), 170.0f);
      if (PR(yh_slip) > 0.0f && fabsf(ed) > slip) {
        float sl = (fabsf(ed) - slip) * (ed > 0.0f ? 1.0f : -1.0f);
        S.yh_ref = wrap_pi(S.yh_ref - sl * DEG);
        yref = wrap_pi(yref - sl * DEG);
        S.yh_refnow = yref;
        ed = ed - sl;
      }
      float db = PR(yh_db);
      ed = fabsf(ed) < db ? 0.0f : ed - copysignf(db, ed);
      float kp = PR(yh_bw) > 0.0f ? PR(yh_bw) / PR(yh_k) : PR(yh_kp);
      float ki = PR(yh_bw) > 0.0f ? PR(yh_bw) * PR(yh_bw) / (4.0f * PR(yh_k)) : PR(yh_ki);
      float ff = PR(yh_ff) > 0.5f ? clampf(yrate, -90.0f, 90.0f) / PR(yh_k) : 0.0f;
      S.yh_i = clampf(S.yh_i + ki * ed * ELQ_DT, -PR(yh_i_max), PR(yh_i_max));
      S.yh_out = clampf(PR(yh_sign) * (kp * ed + S.yh_i + ff), -PR(yh_max), PR(yh_max));
    } else S.yh_out = 0.0f;
    {
      float k = 1.0f;
      if (PR(yh_thr_band) > 0.0f) k = clampf((PR(z_thr_max) - S.thr) / PR(yh_thr_band), 0.0f, 1.0f);
      if (PR(yh_h_drop) > 0.0f && hist_at(0)->sz[0] < S.ref[2] - PR(yh_h_drop)) k = 0.0f;
      if (k < 1.0f) S.yh_i *= 0.98f + 0.02f * k;
      S.yh_out *= k;
    }
    if (!(S.uf_init & 4)) { S.uf_yaw = S.yh_out; S.uf_init |= 4; }
    S.uf_yaw += lpf_a(PR(yh_lpf_hz)) * (S.yh_out - S.uf_yaw);
    yaw = 1500.0f + S.uf_yaw;
  } else { S.yh_out = 0.0f; S.uf_init &= (uint8_t)~4; }


  out->active = S.st != ELQ_OFF;
  out->lift_need = S.lift_need;
  out->rc[0] = (int16_t)lrintf(clampf(roll, 1000, 2000));
  out->rc[1] = (int16_t)lrintf(clampf(pitch, 1000, 2000));
  out->rc[2] = (int16_t)lrintf(clampf(thr, 1000, 2000));
  out->rc[3] = (int16_t)lrintf(clampf(yaw, 1000, 2000));
  out->disarm = S.disarm_req;
  out->suppress_failsafe = (S.st >= ELQ_RAMP && S.st <= ELQ_LAND);
  out->force_baro_off = out->active;
  for (int i = 0; i < 4; i++) S.rc[i] = out->rc[i];
}


void elq_init(void) {
  memset(&S, 0, sizeof S);
  S.qs_xy = S.qs_z = 1.0f; S.nis_xy = S.nis_z = 1.0f;
  memset(hist, 0, sizeof hist);
  h_head = -1;
  h_n = 0;
  memset(pq, 0, sizeof pq);
  pq_n = 0;
  for (int i = 0; i < ELQ_PARAM_COUNT; i++) prm[i] = p_def[i];
#ifdef ELQ_DEFAULTS_H
  elq_defaults_apply(prm);
#endif
  S.st = ELQ_OFF;
  S.hover = PR(hover_nom);
  S.k_z = PR(z_kfac) / (S.hover - 1000.0f);
  xy_mats(Fxy, gxy, Qxy);
  z_mats(Fz, gz, Qz);
  S.mis_ok = mis_check();
}

void elq_update(const elq_in_t *in, elq_out_t *out) {
  S.rx_ok = in->rx_ok;
  if (in->cycle_us > S.cyc_max) S.cyc_max = in->cycle_us;
  if (in->elq_us > S.eus_max) S.eus_max = in->elq_us;
  S.t_now = in->t_us;
  S.armed = in->armed;
  S.vbat = in->vbat;
  S.acc_sum += in->acc_up;
  S.acc_n++;
  S.roll_last = in->roll;
  S.pitch_last = in->pitch;
  S.yaw_last = in->yaw;
  if (in->baro_new) { S.baro_pending = in->baro_m; S.baro_new = 1; }
  if (in->tof_new) {
    float c = cosf(in->roll) * cosf(in->pitch);
    if (c > 0.85f) { S.tof_pending = in->tof_m * c; S.tof_new = 1; }
  }

  if (!S.tick_init) { S.t_tick = in->t_us; S.tick_init = 1; }
  uint8_t ticked = 0;
  if (tdiff(in->t_us, S.t_tick) >= (int32_t)ELQ_DT_US) {
    int n = tdiff(in->t_us, S.t_tick) / (int32_t)ELQ_DT_US;
    if (n > 5) { S.t_tick = in->t_us - 5 * ELQ_DT_US; n = 5; }
    float az = S.acc_n ? S.acc_sum / S.acc_n : 0.0f;
    S.az_lp += 0.05f * (az - S.az_lp);
    S.vib_var += 0.05f * ((az - S.az_lp) * (az - S.az_lp) - S.vib_var);
    float pc = clampf(in->pitch, -0.8f, 0.8f), rc = clampf(in->roll, -0.8f, 0.8f);
    float fz = G0 + (h_n > 0 ? clampf(az - hist[h_head].sz[2], -3.0f, 3.0f) : 0.0f);
    float af = fz * tanf(pc), ar = fz * tanf(rc);
    for (int k = 0; k < n; k++) {
      S.t_tick += ELQ_DT_US;
      if (h_n > 0) {
        int nh = (h_head + 1) % ELQ_HIST;
        hist_t *e = &hist[nh];
        const hist_t *prev = &hist[h_head];
        e->t = S.t_tick;
        e->af = af; e->ar = ar; e->az = az; e->yaw = in->yaw; e->qv = S.vib_var;
        e->wz = in->gyro_z_raw / PR(kf_gyro_lsb) * DEG;
        e->mf = 0;
        if (k == 0 && S.baro_new) { e->baro = S.baro_pending; e->mf |= 1; }
        if (k == 0 && S.tof_new) { e->tof = S.tof_pending; e->mf |= 2; }
        if (S.st == ELQ_OFF || S.st == ELQ_IDLE || S.st == ELQ_LANDED || S.st == ELQ_KILLED) e->mf |= 4;
        else if (S.st == ELQ_RAMP) e->mf |= 8;
        else if (S.st == ELQ_CLIMB && hist[h_head].sz[0] < 0.15f) e->mf |= 16;
        filter_step(prev, e);
        h_head = nh;
        if (h_n < ELQ_HIST) h_n++;
      }
      if (k == 0) {
        S.baro_new = S.tof_new = 0;
        fuse_pending();
      }
      if (h_n > 0) control_tick(in, out);
    }
    S.acc_sum = 0;
    S.acc_n = 0;
    ticked = 1;
  }
  if (!ticked) {
    out->active = S.st != ELQ_OFF && h_n > 0;
    for (int i = 0; i < 4; i++) out->rc[i] = S.rc[i];
    out->disarm = S.disarm_req;
    out->suppress_failsafe = (S.st >= ELQ_RAMP && S.st <= ELQ_LAND);
    out->force_baro_off = out->active;
  }
  if (h_n == 0) { out->active = 0; out->suppress_failsafe = 0; out->force_baro_off = 0; out->disarm = 0; }
  if (!out->active) for (int i = 0; i < 4; i++) out->rc[i] = in->host_rc[i];
}


static int16_t rd16(const uint8_t *p) { return (int16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static float rdf(const uint8_t *p) { uint32_t u = rd32(p); float f; memcpy(&f, &u, 4); return f; }
static void wr16(uint8_t *p, int v) { v = v < -32768 ? -32768 : (v > 32767 ? 32767 : v); p[0] = v & 0xff; p[1] = (v >> 8) & 0xff; }
static void wr32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
static void wrf(uint8_t *p, float f) { uint32_t u; memcpy(&u, &f, 4); wr32(p, u); }

int elq_msp_in(uint8_t cmd, const uint8_t *p, int n, uint32_t t_rx) {
  if (cmd == MSP_ELQ_POSE) {
    if (n < 26) return -1;
    uint32_t t_cap = rd32(p + 10), t_send = rd32(p + 14);
    uint32_t o = t_rx - t_send;
    if (!S.clk_init) { S.clk_off = o; S.clk_init = 1; S.clk_last_rx = t_rx; S.clk_frac = 0; }
    else {
      float leak = (float)(uint32_t)(t_rx - S.clk_last_rx) * 100e-6f + S.clk_frac;
      uint32_t li = (uint32_t)leak;
      S.clk_frac = leak - (float)li;
      S.clk_off += li;
      S.clk_last_rx = t_rx;
      if (tdiff(o, S.clk_off) < 0) { S.clk_off = o; S.clk_frac = 0; }
    }
    if (S.clk_n < 0xffff) S.clk_n++;
    S.clk_use = S.clk_off;
    S.clk_host = 0;
    if ((p[0] & 8) && n >= 30) {
      uint32_t ho = rd32(p + 26);
      int32_t d = tdiff(S.clk_off, ho);
      if (d > -5000 && d < 400000) { S.clk_use = ho; S.clk_host = 1; }
    }
    pose_t *q = &S.pose;
    if (p[0] & 1) {
      if (pq_n == ELQ_PQ) { memmove(pq, pq + 1, sizeof(meas_t) * (ELQ_PQ - 1)); pq_n--; S.stale++; }
      meas_t *m = &pq[pq_n++];
      m->flags = p[0];
      m->x = rd16(p + 2) * 1e-3f;
      m->y = rd16(p + 4) * 1e-3f;
      m->h = rd16(p + 6) * 1e-3f;
      m->yaw = rd16(p + 8) * 0.01f * DEG;
      m->t_cap = t_cap + S.clk_use;
      S.cam_h = m->h; S.cam_t = t_rx;
      if (p[0] & 2) { S.cam_yaw = m->yaw; S.cam_yaw_t = t_rx; S.cam_yaw_ok = 1; }
    }
    S.host_enable = p[20] != 0;
    S.drone_id = p[21];
    if (p[19] != S.cmd_seq_done) {
      S.cmd = p[18];
      S.cmd_seq_done = p[19];
      S.cmd_new = 1;
      if (S.cmd == ELQ_CMD_START) { S.t0_host = rd32(p + 22); S.t0_valid = 1; }
    }
    if ((p[0] & 4) && n >= 42) {
      for (int i = 0; i < 3; i++) { q->sp_p[i] = rd16(p + 30 + 2 * i) * 1e-3f; q->sp_v[i] = rd16(p + 36 + 2 * i) * 1e-3f; }
      q->sp_t = t_send + S.clk_use;
      q->sp_valid = 1;
    }
    return 0;
  }
  if (cmd == MSP_ELQ_SETPAR) {
    if (n < 1) return -1;
    int cnt = p[0];
    if (n < 1 + 5 * cnt) return -1;
    for (int i = 0; i < cnt; i++) {
      int idx = p[1 + 5 * i];
      float v = rdf(p + 2 + 5 * i);
      if (idx >= ELQ_PARAM_COUNT || !(v >= p_min[idx] && v <= p_max[idx])) return -1;
      uint8_t mission = idx >= P_m_type && idx <= P_m_id;
      uint8_t ground = S.st == ELQ_OFF || S.st == ELQ_IDLE || S.st == ELQ_LANDED || S.st == ELQ_KILLED;
      uint8_t hover = S.st == ELQ_HOLD;
      if (!(ground || (mission && hover))) return -1;
    }
    for (int i = 0; i < cnt; i++) prm[p[1 + 5 * i]] = rdf(p + 2 + 5 * i);
    xy_mats(Fxy, gxy, Qxy);
    z_mats(Fz, gz, Qz);
    if (S.st == ELQ_OFF || S.st == ELQ_IDLE || S.st == ELQ_LANDED) S.k_z = PR(z_kfac) / fmaxf(200.0f, S.hover - 1000.0f);
    S.mis_ok = mis_check();
    return 0;
  }
  return -1;
}

int elq_msp_reply(uint8_t cmd, const uint8_t *req, int nreq, uint8_t *o, int cap) {
  if (cmd == MSP_ELQ_STATUS) {
    if (cap < 64) return -1;
    const hist_t *e = h_n ? hist_at(0) : 0;
    uint16_t fl = 0;
    float pose_age = S.have_pose ? tdiff(S.t_tick, S.t_last_pose) * 1e-6f : 65.0f;
    if (S.st != ELQ_OFF) fl |= ELQ_F_ACTIVE;
    if (pose_age < 0.3f) fl |= ELQ_F_POSE_OK;
    if (S.clk_n > 20) fl |= ELQ_F_CLOCK_OK;
    if (PR(kf_use_baro) > 0.5f) fl |= ELQ_F_BARO;
    if (PR(kf_use_tof) > 0.5f) fl |= ELQ_F_TOF;
    if (!S.rx_ok) fl |= ELQ_F_RX_LOST;
    if (pose_age > 0.5f) fl |= ELQ_F_BLIND;
    if (S.mis_ok) fl |= ELQ_F_MIS_OK;
    if (S.t0_valid) fl |= ELQ_F_STARTED;
    if (S.disarm_req) fl |= ELQ_F_DISARM_REQ;
    if (S.sat_z) fl |= ELQ_F_SAT_Z;
    if (S.sat_xy) fl |= ELQ_F_SAT_XY;
    if (S.gated_last) fl |= ELQ_F_GATED;
    memset(o, 0, 64);
    o[0] = 1; o[1] = S.st; o[2] = fl & 0xff; o[3] = fl >> 8; o[4] = S.fault; o[5] = S.cmd_seq_done;
    wr32(o + 6, S.t_now);
    if (e) {
      wr16(o + 10, (int)lrintf(e->sx[0] * 1000)); wr16(o + 12, (int)lrintf(e->sy[0] * 1000)); wr16(o + 14, (int)lrintf(e->sz[0] * 1000));
      wr16(o + 16, (int)lrintf(e->sx[1] * 1000)); wr16(o + 18, (int)lrintf(e->sy[1] * 1000)); wr16(o + 20, (int)lrintf(e->sz[1] * 1000));
      wr16(o + 28, (int)lrintf(e->sx[2] * 1000)); wr16(o + 30, (int)lrintf(e->sy[2] * 1000)); wr16(o + 32, (int)lrintf(S.bz * 1000));
    }
    wr16(o + 22, (int)lrintf(S.ref[0] * 1000)); wr16(o + 24, (int)lrintf(S.ref[1] * 1000)); wr16(o + 26, (int)lrintf(S.ref[2] * 1000));
    wr16(o + 34, (int)lrintf(S.hover));
    wr16(o + 36, S.rc[0]); wr16(o + 38, S.rc[1]); wr16(o + 40, S.rc[2]);
    float pa = pose_age * 1000.0f;
    wr16(o + 42, (int)(pa > 65535 ? 65535 : pa));
    wr16(o + 44, (int)lrintf(clampf(S.mis_tau, -320, 320) * 100));
    wr16(o + 46, (int)(S.poses & 0xffff)); wr16(o + 48, (int)(S.refused & 0xffff));
    wr32(o + 50, S.clk_use);
    wr32(o + 54, elq_param_crc());
    wr32(o + 58, S.t0_valid ? S.t0_host : 0);
    wr16(o + 62, (int)clampf(tdiff(S.clk_off, S.clk_use) / 100.0f, -32768, 32767));
    return 64;
  }
  if (cmd == MSP_ELQ_DIAG) {
    int n = dq_n < 3 ? dq_n : 3;
    if (cap < 2 + 54 * n) n = (cap - 2) / 54;
    o[0] = (uint8_t)n; o[1] = dq_lost; dq_lost = 0;
    for (int k = 0; k < n; k++) {
      const diag_t *d = &dq[(dq_head - dq_n + ELQ_DQ) % ELQ_DQ];
      uint8_t *q = o + 2 + 54 * k;
      wr32(q, d->t); wr16(q + 4, d->ix); wr16(q + 6, d->iy); wr16(q + 8, d->iz);
      wr16(q + 10, d->sxy); wr16(q + 12, d->sz); wr16(q + 14, d->h); wr16(q + 16, d->vz); wr16(q + 18, d->thr);
      wr16(q + 20, d->az); q[22] = d->st; q[23] = d->fl;
      wr16(q + 24, d->iyaw); wr16(q + 26, d->psi); wr16(q + 28, d->wz); wr16(q + 30, d->vib); wr16(q + 32, d->ystk);
      wr16(q + 34, d->cyc); wr16(q + 36, d->eus);
      wr16(q + 38, d->x); wr16(q + 40, d->y); wr16(q + 42, d->vx); wr16(q + 44, d->vy); wr16(q + 46, d->rl); wr16(q + 48, d->pt);
      wr16(q + 50, d->qsxy); wr16(q + 52, d->qsz);
      dq_n--;
    }
    return 2 + 54 * n;
  }
  if (cmd == MSP_ELQ_GETPAR) {
    int first = nreq >= 1 ? req[0] : 0;
    if (first >= ELQ_PARAM_COUNT) first = 0;
    int cnt = ELQ_PARAM_COUNT - first;
    int maxn = (cap - 6) / 4;
    if (cnt > maxn) cnt = maxn;
    if (cnt > 14) cnt = 14;
    o[0] = first; o[1] = cnt;
    wr32(o + 2, elq_param_crc());
    for (int i = 0; i < cnt; i++) wrf(o + 6 + 4 * i, prm[first + i]);
    return 6 + 4 * cnt;
  }
  return -1;
}


float elq_param_get(int idx) { return (idx >= 0 && idx < ELQ_PARAM_COUNT) ? prm[idx] : 0.0f; }
int elq_param_count(void) { return ELQ_PARAM_COUNT; }
int elq_param_set(int idx, float v) {
  uint8_t buf[6];
  buf[0] = 1; buf[1] = (uint8_t)idx;
  wrf(buf + 2, v);
  return elq_msp_in(MSP_ELQ_SETPAR, buf, 6, 0);
}
uint32_t elq_param_crc(void) {
  uint32_t crc = 0xffffffffu;
  const uint8_t *b = (const uint8_t *)prm;
  for (unsigned i = 0; i < sizeof prm; i++) {
    crc ^= b[i];
    for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
  }
  return ~crc;
}

void elq_debug(elq_debug_t *d) {
  memset(d, 0, sizeof *d);
  d->state = S.st; d->fault = S.fault;
  const hist_t *e = h_n ? hist_at(0) : 0;
  if (e) {
    d->est[0] = e->sx[0]; d->est[1] = e->sy[0]; d->est[2] = e->sz[0];
    d->vel[0] = e->sx[1]; d->vel[1] = e->sy[1]; d->vel[2] = e->sz[1];
    d->bias[0] = e->sx[2]; d->bias[1] = e->sy[2]; d->bias[2] = S.bz;
    d->acc_bias_z = e->sz[2]; d->baro_bias = e->sz[3];
    memcpy(d->Pxy, e->Pxy, sizeof d->Pxy);
    memcpy(d->Pz, e->Pz, sizeof d->Pz);
    d->yaw_ctrl = e->yaw + S.yaw_off;
  }
  for (int i = 0; i < 3; i++) {
    d->ref[i] = S.ref[i]; d->ref_v[i] = S.ref_v[i]; d->ref_a[i] = S.ref_a[i];
    d->integ[i] = S.integ[i]; d->a_model[i] = S.a_mod[i];
  }
  d->hover = S.hover; d->k_z = S.k_z;
  d->yaw_off = S.yaw_off;
  d->pose_age = S.have_pose ? tdiff(S.t_tick, S.t_last_pose) * 1e-6f : 99.0f;
  d->mis_tau = S.mis_tau;
  d->poses = S.poses; d->refused = S.refused; d->stale = S.stale; d->clock_off_us = S.clk_off;
  for (int i = 0; i < 4; i++) d->rc[i] = S.rc[i];
  d->flags = (S.st != ELQ_OFF ? ELQ_F_ACTIVE : 0) | (S.mis_ok ? ELQ_F_MIS_OK : 0);
}

#ifdef ELQ_TEST
void elq_test_mis_eval(float tau, float *p, float *v, float *a) { mis_eval(tau, p, v, a); }
float elq_test_mis_t_end(void) { return mis_t_end(); }
#endif

#endif
