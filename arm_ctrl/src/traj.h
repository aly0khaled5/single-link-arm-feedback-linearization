/*
 * traj.h - reference trajectories (report Section III-A).
 * Every trajectory returns (theta_d, omega_d, alpha_d) for any time t, so the
 * controller never differentiates the reference numerically.
 */
#ifndef TRAJ_H
#define TRAJ_H

#include <stddef.h>
#include "config.h"

#define TRAJ_MAXPTS 17

typedef enum { TRAJ_NONE = 0, TRAJ_QUINTIC, TRAJ_SINE, TRAJ_STEP } traj_type_t;

typedef struct {
    traj_type_t type;
    int    n;                  /* quintic: number of points incl. the start  */
    double p[TRAJ_MAXPTS];     /* quintic: points [rad]                      */
    double T[TRAJ_MAXPTS];     /* quintic: T[i] = time from p[i] to p[i+1]   */
    double th0, A, f;          /* sine: th0 + A (1 - cos 2 pi f t)           */
    double u_step;             /* step: open-loop voltage                    */
    double total;              /* duration [s]                               */
} traj_t;

/* quintic rest-to-rest segments start -> pts[0] -> pts[1] ... (degrees), Tseg each */
void traj_quintic_seq(traj_t *tr, double start_rad, const double *pts_deg, int npts, double Tseg);
/* th = start + A (1 - cos 2 pi f t) for a whole number of cycles (ends at rest) */
void traj_sine(traj_t *tr, double start_rad, double A_deg, double f_hz, int cycles);
/* open-loop voltage step (experiment E1) */
void traj_step(traj_t *tr, double volts, double dur);

void   traj_eval(const traj_t *tr, double t, double *th, double *w, double *a);
double traj_end(const traj_t *tr, double current_ref);

/* feasibility check, report eq. (4): J|a|max + b|w|max + mgl <= margin K u_max.
   Returns 1 if accepted; otherwise 0 and a reason in msg. */
int traj_check(const traj_t *tr, const config_t *c, char *msg, size_t n);

#endif
