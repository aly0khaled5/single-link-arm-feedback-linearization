/* controller.c - computed-torque tracking law and PD comparison */
#include <math.h>
#include <string.h>
#include "controller.h"

#define DEG (M_PI / 180.0)

static const char *names[MODE_COUNT] = { "fl", "flnoff", "fli", "pd" };

const char *mode_name(int m) { return (m >= 0 && m < MODE_COUNT) ? names[m] : "open-loop"; }

int mode_parse(const char *s)
{
    for (int i = 0; i < MODE_COUNT; i++)
        if (strcmp(s, names[i]) == 0) return i;
    return -1;
}

void ctrl_reset(ctrl_state_t *s) { s->integ = 0.0; s->sat = 0; }

double ctrl_update(ctrl_state_t *s, const config_t *c, ctrl_mode_t mode,
                   double thd, double wd, double ad, double th, double w, double dt)
{
    double e = thd - th, ed = wd - w, u;
    /* about one encoder count: below this the error is mostly quantization */
    double db = c->i_deadband_deg > 0 ? c->i_deadband_deg * DEG
                                      : 1.5 * 2 * M_PI / c->counts_per_rev;

    if (mode == MODE_PD) {
        u = c->pd_kp * e + c->pd_kd * ed;
    } else {
        double kp = c->wn * c->wn, kd = 2 * c->zeta * c->wn, ki = c->ki_factor * c->wn * c->wn;
        double v = kd * ed + kp * e;
        if (mode != MODE_FL_NOFF) v += ad;                          /* feed-forward */
        if (mode == MODE_FLI) {
            /* anti-windup: integrate only for moderate errors and an unsaturated
               output. Below the deadband (about one encoder count) the error is
               mostly quantization; integrating it would slowly wind the output up
               until the gearbox breaks loose and the arm hunts around the target. */
            double ae = fabs(e);
            if (ae < c->i_enable_deg * DEG && ae > db && !s->sat) s->integ += e * dt;
            v += ki * s->integ;
        }
        /* eq. (5) / (7). With damping_ff the viscous term uses omega_d: the motor's
           back-EMF damping b/J is large, and the measured omega is ~20 ms late,
           which would leave several degrees of error. The error dynamics become
           e'' + (kd + b/J) e' + kp e = 0 - still linear, with extra damping.   */
        double wb = c->damping_ff ? wd : w;
        u = (c->J * v + c->b * wb + c->mgl * sin(th)) / c->K;
    }

    /* Coulomb friction compensation (model-based modes only: PD stays plain).
       While the reference moves it acts in the direction of the desired motion.
       When the reference is (nearly) still and the arm is stuck more than about
       one count away, it acts in the direction of the error instead, so the
       gearbox breaks loose at once rather than after a slow integral wind-up.
       Within one count it is zero, so the arm settles instead of hunting.    */
    if (mode != MODE_PD && c->u_deadzone > 0) {
        double dir = tanh(wd / (5 * DEG));
        if (fabs(wd) < 2 * DEG && fabs(e) > db)
            dir = (e > 0 ? 1.0 : -1.0) * (1.0 - fabs(wd) / (2 * DEG)) + dir * fabs(wd) / (2 * DEG);
        u += c->u_deadzone * dir;
    }

    s->sat = fabs(u) > c->u_max;
    if (u > c->u_max) u = c->u_max;
    if (u < -c->u_max) u = -c->u_max;
    return u;
}
