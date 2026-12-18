/* hw.c - dispatch to the Raspberry Pi or the simulation back-end */
#include "hw.h"

static int use_sim;

int hw_init(const config_t *cfg, int sim)
{
    use_sim = sim;
    return sim ? sim_init(cfg) : pi_init(cfg);
}

long hw_count(void)           { return use_sim ? sim_count() : pi_count(); }
void hw_zero(void)            { if (use_sim) sim_zero(); else pi_zero(); }
void hw_apply(double u)       { if (use_sim) sim_apply(u); else pi_apply(u); }
void hw_off(void)             { if (use_sim) sim_apply(0.0); else pi_off(); }
void hw_emergency_off(void)   { if (!use_sim) pi_emergency_off(); }
void hw_tick(double dt)       { if (use_sim) sim_tick(dt); }
int  hw_encoder_fault(void)   { return use_sim ? 0 : pi_encoder_fault(); }
void hw_set_disturbance(double tau) { if (use_sim) sim_set_disturbance(tau); }
void hw_close(void)           { if (!use_sim) pi_close(); }
