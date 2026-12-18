/*
 * control.h - the real-time control thread: samples the encoder, estimates
 * the velocity, samples the trajectory, computes the control law, runs the
 * state machine and the fault checks, and drives the motor, every period.
 * Other threads talk to it only through control_post() / control_get_status().
 */
#ifndef CONTROL_H
#define CONTROL_H

#include "config.h"
#include "controller.h"
#include "fsm.h"
#include "traj.h"

typedef enum { CMD_START, CMD_STOP, CMD_RESET, CMD_ZERO, CMD_TRAJ, CMD_MODE, CMD_FAULT } cmd_type_t;

typedef struct {
    cmd_type_t  type;
    traj_t      traj;   /* CMD_TRAJ */
    ctrl_mode_t mode;   /* CMD_MODE */
} command_t;

typedef struct {
    double  t, th, w, thd, u, ref_end;   /* s, rad, rad/s, rad, V, rad */
    long    count;
    state_t state;
    int     mode, homed, pending;
    long    overruns;
    double  max_late_ms;
    long    cmd_done;                     /* last command id processed */
} status_t;

int  control_start(const config_t *cfg);
void control_stop(void);
long control_post(const command_t *c);   /* command id (>0), -1 if the queue is full */
void control_get_status(status_t *s);

#endif
