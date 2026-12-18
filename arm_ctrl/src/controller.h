/*
 * controller.h - control laws (report Section III-B to III-D)
 *   FL      : computed torque with acceleration feed-forward, eq. (5)
 *   FL_NOFF : the same without the alpha_d term
 *   FLI     : FL with the integral term, eq. (7)
 *   PD      : linear PD for comparison
 */
#ifndef CONTROLLER_H
#define CONTROLLER_H

#include "config.h"

typedef enum { MODE_FL = 0, MODE_FL_NOFF, MODE_FLI, MODE_PD, MODE_COUNT } ctrl_mode_t;

typedef struct {
    double integ;   /* integral of e                              */
    int    sat;     /* last command was saturated (anti-windup)   */
} ctrl_state_t;

void        ctrl_reset(ctrl_state_t *s);
double      ctrl_update(ctrl_state_t *s, const config_t *c, ctrl_mode_t mode,
                        double thd, double wd, double ad, double th, double w, double dt);
const char *mode_name(int mode);
int         mode_parse(const char *s);   /* -1 if unknown */

#endif
