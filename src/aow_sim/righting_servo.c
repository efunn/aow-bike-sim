/* righting_servo.CurrentBasedPositionServo.pre_step, compiled.
 *
 * ONE step of the crank servo: the command delay, the position PID clipped at
 * Goal Current, GraphLaw's torque inside what full duty can give, LinkageLoad,
 * and GearboxFriction.update. The Python is the reference and says why; this
 * is a transcription of it, operation for operation, so the two agree to the
 * last bit (tests/test_righting_native.py; -ffp-contract=off, or the compiler
 * fuses multiply-adds and they do not). Change one, change the other.
 *
 * The one difference: the linkage's rotation ratios are worked out every step,
 * where the Python keeps them per 1/2000 rad of crank.
 *
 * Built on first use by native.py against the installed mujoco's own headers
 * (mjModel and mjData change between versions). */
#include <math.h>
#include <mujoco/mujoco.h>

#define NC_MAX 128
#define AMPS_PER_COUNT 1.0e-3

typedef struct {                 /* a side of the linkage */
  int coupler, site, wing;       /* body, site, body ids */
  int adr_c, adr_w;              /* sensordata: the coupler's, the wing's load */
  double k, kw, pre_c, pre_r, pre_w;
} Side;

typedef struct {                 /* mirrored by righting_servo._Native: same order */
  int aid, qadr, dadr, nc, k, below, has_link, crank, adr_crank, pad;
  double kp, kd, rpm;
  double i0, i_max, t_max, t_guess;
  double cl[4], ct[4];
  double r0, rc, n_top, slope_stall, slope_top, t_stall, t_top;
  double f_base, f_base_q2, s0, sc, fr0, frc, w_stick;
  double mu, rj, rp;
  double t_last;
  double out[5];                 /* torque, current, duty, friction load, linkage load */
  Side side[2];
  double cmd[NC_MAX];
} Crank;

int crank_size(void) { return (int)sizeof(Crank); }

static double law_current(const Crank *c, double t) {
  if (!(t > 0.0)) t = 0.0;
  return c->cl[0] + t * (c->cl[1] + t * (c->cl[2] + t * c->cl[3]));
}

static double law_torque(Crank *c, double a) {
  if (a <= c->i0) return 0.0;
  if (a >= c->i_max) return c->t_max;
  const double a0 = c->cl[0], a1 = c->cl[1], a2 = c->cl[2], a3 = c->cl[3];
  double lo = 0.0, hi = c->t_max;
  double t = (0.0 < c->t_guess && c->t_guess < hi) ? c->t_guess : 0.5 * hi;
  for (int i = 0; i < 60; i++) {
    double f = a0 + t * (a1 + t * (a2 + t * a3)) - a;
    if (f > 0.0) hi = t; else lo = t;
    double d = a1 + t * (2.0 * a2 + t * 3.0 * a3);
    double tn = d > 0.0 ? t - f / d : -1.0;
    if (!(lo < tn && tn < hi)) tn = 0.5 * (lo + hi);
    if ((-1e-13 < tn - t && tn - t < 1e-13) || hi - lo < 1e-13) { t = tn; break; }
    t = tn;
  }
  c->t_guess = t;
  return t;
}

static double law_full(const Crank *c, double n, double s) {
  if (s <= 0.0) return 0.0;
  double x = n / s;
  if (x <= 0.0) return s * (c->t_stall + c->slope_stall * x);
  if (x >= c->n_top) return s * (c->t_top + c->slope_top * (x - c->n_top));
  return s * ((1.0 + c->rc) * (c->ct[0] + x * (c->ct[1] + x * (c->ct[2] + x * c->ct[3])))
              + c->r0);
}

static double inplane(const double *f) { return sqrt(f[1] * f[1] + f[2] * f[2]); }

static double linkage_load(const Crank *c, const mjData *d) {
  const double *xm = d->xmat + 9 * c->crank, *o = d->xpos + 3 * c->crank;
  const double *sd = d->sensordata;
  double L = c->rj * inplane(sd + c->adr_crank), pre = 0.0;
  for (int i = 0; i < 2; i++) {
    const Side *s = &c->side[i];
    const double *src[3] = {d->xpos + 3 * s->coupler, d->site_xpos + 3 * s->site,
                            d->xpos + 3 * s->wing};
    double p[3][2];
    for (int j = 0; j < 3; j++) {
      double dx = src[j][0] - o[0], dy = src[j][1] - o[1], dz = src[j][2] - o[2];
      p[j][0] = dx * xm[1] + dy * xm[4] + dz * xm[7];
      p[j][1] = dx * xm[2] + dy * xm[5] + dz * xm[8];
    }
    const double *a = p[0], *b = p[1], *pw = p[2];
    double bp0 = b[0] - pw[0], bp1 = b[1] - pw[1];
    double ba0 = b[0] - a[0], ba1 = b[1] - a[1];
    double m11 = -bp1, m12 = ba1, m21 = bp0, m22 = -ba0, r1 = -a[1], r2 = a[0];
    double det = m11 * m22 - m12 * m21, cp = 0.0, rp = 0.0, ww = 0.0;
    if (!(fabs(det) < 1e-9)) {
      double w4 = (r1 * m22 - m12 * r2) / det;
      double w3 = (m11 * r2 - r1 * m21) / det;
      cp = fabs(w3 - 1.0); rp = fabs(w3 - w4); ww = fabs(w4);
    }
    L += c->rp * (inplane(sd + s->adr_c) * (cp + rp) * s->k
                  + inplane(sd + s->adr_w) * ww * s->kw);
    pre += s->pre_c * cp + s->pre_r * rp + s->pre_w * ww;
  }
  return c->mu * L + pre;
}

/* 0, or 1 when the clock went back: the caller resets and calls again. */
int crank_step(Crank *c, mjModel *m, mjData *d, double goal, double goal_counts,
               double supply, double strength) {
  if (d->time < c->t_last) return 1;
  c->t_last = d->time;
  int k1 = (c->k + 1) % c->nc;
  c->cmd[c->k] = c->aid >= 0 ? d->ctrl[c->aid] : goal;
  goal = c->cmd[k1];
  c->k = k1;

  const double q = d->qpos[c->qadr], w = d->qvel[c->dadr];
  const double i_goal = goal_counts * AMPS_PER_COUNT;
  double i = c->kp * (goal - q) - c->kd * w;
  if (i > i_goal) i = i_goal;
  if (i < -i_goal) i = -i_goal;

  /* torque_for */
  double tau = 0.0, u = 0.0;
  int sat = 0;
  double td = law_torque(c, fabs(i));
  if (td > 0.0) {
    const double sg = i > 0.0 ? 1.0 : -1.0, n = sg * w * c->rpm;
    const double hi = strength * law_full(c, n, supply);
    const double lo = -strength * law_full(c, -n, supply);
    td *= strength;
    if (td > hi) { tau = sg * hi; u = sg; sat = 1; }
    else if (td < lo) { tau = sg * lo; u = -sg; sat = 1; }
    else {
      tau = sg * td;
      u = sg * ((td / strength / c->t_stall + n / c->n_top) / supply);
    }
  }
  double cur = i;
  if (sat) cur = tau != 0.0 ? copysign(law_current(c, fabs(tau) / strength), tau) : 0.0;

  const double extra = c->has_link ? linkage_load(c, d) : 0.0;

  /* GearboxFriction.update */
  const double a = tau >= 0.0 ? tau : -tau;
  double f0, fc, F, load;
  int helping;
  if (-c->w_stick < w && w < c->w_stick) {
    f0 = c->s0; fc = c->sc;
    const int r = d->ne + c->below;
    helping = r >= d->nefc || d->efc_force[r] * tau >= 0.0;
  } else {
    f0 = c->fr0; fc = c->frc;
    helping = w * tau < 0.0;
  }
  if (helping) { F = (f0 + fc * a) / (1.0 - fc); load = a + F; }
  else { F = (f0 + fc * a) / (1.0 + fc); load = a - F; }
  double b = c->f_base;
  if (c->f_base_q2 != 0.0) b += c->f_base_q2 * q * q;
  b += extra;
  m->dof_frictionloss[c->dadr] = b + F;
  d->qfrc_applied[c->dadr] = tau;

  c->out[0] = tau; c->out[1] = cur; c->out[2] = u; c->out[3] = load; c->out[4] = extra;
  return 0;
}
