/*
 * config.h - all tunable parameters of the arm controller.
 * Values are loaded from arm.conf (key = value) so the model and gains can be
 * updated after system identification without recompiling.
 */
#ifndef CONFIG_H
#define CONFIG_H

#include <stdio.h>

typedef struct {
    /* plant model used by the controller: J th'' + b th' + mgl sin th = K u */
    double J;              /* inertia about the shaft            [kg m^2]   */
    double b;              /* viscous friction (incl. back-EMF)  [N m s/rad]*/
    double K;              /* torque gain                        [N m / V]  */
    double mgl;            /* gravity term                       [N m]      */
    int    damping_ff;     /* 1: friction term uses b*omega_d (desired),
                              0: b*omega (measured, as in report eq. 5)     */

    /* computed-torque gains: kp = wn^2, kd = 2 zeta wn, ki = ki_factor wn^2 */
    double wn, zeta, ki_factor;
    double i_enable_deg;   /* integrate only when |e| is below this          */
    double i_deadband_deg; /* ...and above this (<= 0: 1.5 encoder counts)   */

    /* PD comparison controller:  u = pd_kp e + pd_kd (wd - w)  [V/rad, V s/rad] */
    double pd_kp, pd_kd;

    /* actuator (L298N) */
    double v_supply;       /* motor supply voltage                           */
    double v_drop;         /* voltage lost in the L298N                      */
    double u_max;          /* command limit (<= v_supply - v_drop)           */
    double u_deadzone;     /* static-friction compensation added to |u|      */
    double plan_margin;    /* feasibility check uses plan_margin*K*u_max     */
    int    pwm_freq_hz;
    int    motor_invert;   /* 1 swaps the motor direction                    */

    /* encoder */
    double counts_per_rev; /* quadrature counts per arm revolution           */
    int    enc_invert;     /* 1 flips the angle sign                         */
    char   enc_device[128];/* "auto" or /dev/input/eventN                    */

    /* velocity estimate: windowed difference + first-order low-pass */
    int    vel_window;     /* samples                                         */
    double vel_tau;        /* s                                               */

    /* loop timing */
    int    control_hz;
    double overrun_fault_ms;

    /* state machine limits */
    double theta_max_deg;  /* over-angle fault                               */
    double err_fault_deg;  /* tracking-error fault                           */
    double hold_tol_deg;   /* Tracking -> Holding tolerance                  */
    double hold_time;      /* ... held for this long                         */
    double settle_max;     /* Holding anyway this long after the trajectory  */
    double stall_u;        /* stall (over-current substitute): |u| above ... */
    double stall_w_deg;    /* ... while |w| below this ...                   */
    double stall_time;     /* ... for this long                              */
    double home_still_deg; /* homing: arm counts as still below this deg/s   */
    double home_time;      /* ... for this long                              */

    /* pins (BCM numbering) and PWM device */
    int pin_in1, pin_in2;
    int pwm_chip;          /* -1 = first /sys/class/pwm/pwmchipN found       */
    int pwm_channel;

    /* simulation only */
    double sim_model_err;  /* plant J and mgl = model * this factor          */
    double sim_coulomb;    /* Coulomb friction in the simulated plant [N m]  */
} config_t;

void config_defaults(config_t *c);
int  config_load(config_t *c, const char *path);   /* 0 ok, -1 cannot open */
void config_print(const config_t *c, FILE *f);

#endif
