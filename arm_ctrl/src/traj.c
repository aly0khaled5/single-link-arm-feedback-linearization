/* traj.c - quintic, waypoint, sinusoidal and step references */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "traj.h"

#define DEG (M_PI / 180.0)

void traj_quintic_seq(traj_t *tr, double start, const double *pts_deg, int npts, double Tseg)
{
    memset(tr, 0, sizeof *tr);
    if (npts > TRAJ_MAXPTS - 1) npts = TRAJ_MAXPTS - 1;
    tr->type = TRAJ_QUINTIC;
    tr->p[0] = start;
    for (int i = 0; i < npts; i++) {
        tr->p[i + 1] = pts_deg[i] * DEG;
        tr->T[i] = Tseg;
    }
    tr->n = npts + 1;
    tr->total = npts * Tseg;
}

void traj_sine(traj_t *tr, double start, double A_deg, double f_hz, int cycles)
{
    memset(tr, 0, sizeof *tr);
    tr->type = TRAJ_SINE;
    tr->th0 = start;
    tr->A = A_deg * DEG;
    tr->f = f_hz;
    tr->total = cycles / f_hz;
}

void traj_step(traj_t *tr, double volts, double dur)
{
    memset(tr, 0, sizeof *tr);
    tr->type = TRAJ_STEP;
    tr->u_step = volts;
    tr->total = dur;
}

void traj_eval(const traj_t *tr, double t, double *th, double *w, double *a)
{
    *w = *a = 0.0;
    switch (tr->type) {
    case TRAJ_QUINTIC: {
        if (t < 0) t = 0;
        for (int i = 0; i < tr->n - 1; i++) {
            if (t < tr->T[i]) {
                double T = tr->T[i], d = tr->p[i + 1] - tr->p[i], s = t / T;
                double s2 = s * s, s3 = s2 * s;
                *th = tr->p[i] + d * (10 * s3 - 15 * s3 * s + 6 * s3 * s2);   /* eq. (3) */
                *w = d * (30 * s2 - 60 * s3 + 30 * s3 * s) / T;
                *a = d * (60 * s - 180 * s2 + 120 * s3) / (T * T);
                return;
            }
            t -= tr->T[i];
        }
        *th = tr->p[tr->n - 1];
        return;
    }
    case TRAJ_SINE: {
        if (t > tr->total) t = tr->total;
        double wf = 2 * M_PI * tr->f;
        *th = tr->th0 + tr->A * (1 - cos(wf * t));
        if (t < tr->total) {
            *w = tr->A * wf * sin(wf * t);
            *a = tr->A * wf * wf * cos(wf * t);
        }
        return;
    }
    default:
        *th = 0.0;
    }
}

double traj_end(const traj_t *tr, double current_ref)
{
    switch (tr->type) {
    case TRAJ_QUINTIC: return tr->p[tr->n - 1];
    case TRAJ_SINE:    return tr->th0;
    default:           return current_ref;
    }
}

int traj_check(const traj_t *tr, const config_t *c, char *msg, size_t n)
{
    if (tr->type == TRAJ_STEP) {
        if (fabs(tr->u_step) > c->u_max) {
            snprintf(msg, n, "step %.2f V exceeds u_max = %.2f V", tr->u_step, c->u_max);
            return 0;
        }
        snprintf(msg, n, "open-loop step %.2f V for %.2f s", tr->u_step, tr->total);
        return 1;
    }
    double amax = 0, wmax = 0, thmax = 0;
    for (double t = 0; t <= tr->total + 1e-9; t += 1e-3) {
        double th, w, a;
        traj_eval(tr, t, &th, &w, &a);
        if (fabs(a) > amax) amax = fabs(a);
        if (fabs(w) > wmax) wmax = fabs(w);
        if (fabs(th) > thmax) thmax = fabs(th);
    }
    if (thmax > c->theta_max_deg * DEG) {
        snprintf(msg, n, "reaches %.1f deg, beyond theta_max = %.1f deg", thmax / DEG, c->theta_max_deg);
        return 0;
    }
    double need = c->J * amax + c->b * wmax + c->mgl;
    double lim = c->plan_margin * c->K * c->u_max;
    snprintf(msg, n, "needs %.3f N m of %.3f N m available (|w|max %.0f deg/s, |a|max %.0f deg/s^2)",
             need, lim, wmax / DEG, amax / DEG);
    return need <= lim;
}
