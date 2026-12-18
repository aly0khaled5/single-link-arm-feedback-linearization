/*
 * hw.h - hardware layer. Two back-ends behind the same calls:
 *   hw_pi.c  : Raspberry Pi 4 (kernel quadrature decoder, hardware PWM, GPIO)
 *   hw_sim.c : simulated arm (nonlinear model, RK4) for testing without hardware
 */
#ifndef HW_H
#define HW_H

#include "config.h"

int  hw_init(const config_t *cfg, int sim);
long hw_count(void);            /* encoder counts since the last hw_zero()       */
void hw_zero(void);             /* current position becomes 0                    */
void hw_apply(double u);        /* signed motor voltage                          */
void hw_off(void);              /* driver off (PWM 0, both inputs low)           */
void hw_emergency_off(void);    /* same, async-signal-safe (crash handler)       */
void hw_tick(double dt);        /* sim: advance the plant by dt; hardware: no-op */
int  hw_encoder_fault(void);    /* 1 if encoder events were lost                 */
void hw_set_disturbance(double tau); /* sim only: constant disturbance torque     */
void hw_close(void);

/* back-end entry points (used by hw.c only) */
int  pi_init(const config_t *cfg);
long pi_count(void);
void pi_zero(void);
void pi_apply(double u);
void pi_off(void);
void pi_emergency_off(void);
int  pi_encoder_fault(void);
void pi_close(void);

int  sim_init(const config_t *cfg);
long sim_count(void);
void sim_zero(void);
void sim_apply(double u);
void sim_tick(double dt);
void sim_set_disturbance(double tau);

#endif
