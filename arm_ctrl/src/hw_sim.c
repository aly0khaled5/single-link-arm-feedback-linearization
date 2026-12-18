/*
 * hw_sim.c - simulated arm for testing without hardware.
 * Plant: J th'' + b th' + mgl sin th + Fc tanh(w/0.05) = K u + tau_d,
 * integrated with RK4 at 1 kHz; the output is quantized like the encoder.
 * sim_model_err scales J and mgl of the plant (robustness check in simulation).
 */
#include <math.h>
#include <stdio.h>
#include "hw.h"

static double J, b, K, mgl, Fc, cpr, ulim;
static double th, w, u_now, tau_d;
static long zero_counts;

int sim_init(const config_t *c)
{
    J = c->J * c->sim_model_err;
    mgl = c->mgl * c->sim_model_err;
    b = c->b; K = c->K; Fc = c->sim_coulomb; cpr = c->counts_per_rev;
    ulim = c->u_max;
    th = w = u_now = tau_d = 0.0;
    zero_counts = 0;
    printf("simulation: J=%.3g b=%.3g K=%.3g mgl=%.3g (model error x%.2f), %g counts/rev\n",
           J, b, K, mgl, c->sim_model_err, cpr);
    return 0;
}

static double accel(double x, double v)
{
    double tau = K * u_now - b * v - mgl * sin(x) - Fc * tanh(v / 0.05) + tau_d;
    return tau / J;
}

void sim_tick(double dt)
{
    int n = (int)ceil(dt / 0.001);
    double h = dt / n;
    for (int i = 0; i < n; i++) {
        double k1x = w,                 k1v = accel(th, w);
        double k2x = w + 0.5 * h * k1v, k2v = accel(th + 0.5 * h * k1x, w + 0.5 * h * k1v);
        double k3x = w + 0.5 * h * k2v, k3v = accel(th + 0.5 * h * k2x, w + 0.5 * h * k2v);
        double k4x = w + h * k3v,       k4v = accel(th + h * k3x, w + h * k3v);
        th += h / 6 * (k1x + 2 * k2x + 2 * k3x + k4x);
        w  += h / 6 * (k1v + 2 * k2v + 2 * k3v + k4v);
    }
}

long sim_count(void) { return lround(th / (2 * M_PI) * cpr) - zero_counts; }
void sim_zero(void)  { zero_counts = lround(th / (2 * M_PI) * cpr); }

void sim_apply(double u)
{
    if (u > ulim) u = ulim;
    if (u < -ulim) u = -ulim;
    u_now = u;
}

void sim_set_disturbance(double tau) { tau_d = tau; }
