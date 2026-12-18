/* config.c - defaults and a small "key = value" parser for arm.conf */
#include <ctype.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"

typedef enum { T_DBL, T_INT, T_STR } ctype_t;
typedef struct { const char *name; ctype_t type; size_t off; } cfg_key_t;

#define CK_D(n) { #n, T_DBL, offsetof(config_t, n) }
#define CK_I(n) { #n, T_INT, offsetof(config_t, n) }
#define CK_S(n) { #n, T_STR, offsetof(config_t, n) }

static const cfg_key_t keys[] = {
    CK_D(J), CK_D(b), CK_D(K), CK_D(mgl), CK_I(damping_ff),
    CK_D(wn), CK_D(zeta), CK_D(ki_factor), CK_D(i_enable_deg), CK_D(i_deadband_deg),
    CK_D(pd_kp), CK_D(pd_kd),
    CK_D(v_supply), CK_D(v_drop), CK_D(u_max), CK_D(u_deadzone), CK_D(plan_margin),
    CK_I(pwm_freq_hz), CK_I(motor_invert),
    CK_D(counts_per_rev), CK_I(enc_invert), CK_S(enc_device),
    CK_I(vel_window), CK_D(vel_tau),
    CK_I(control_hz), CK_D(overrun_fault_ms),
    CK_D(theta_max_deg), CK_D(err_fault_deg), CK_D(hold_tol_deg), CK_D(hold_time), CK_D(settle_max),
    CK_D(stall_u), CK_D(stall_w_deg), CK_D(stall_time),
    CK_D(home_still_deg), CK_D(home_time),
    CK_I(pin_in1), CK_I(pin_in2), CK_I(pwm_chip), CK_I(pwm_channel),
    CK_D(sim_model_err), CK_D(sim_coulomb),
};
#define NKEYS (sizeof keys / sizeof keys[0])

void config_defaults(config_t *c)
{
    memset(c, 0, sizeof *c);
    /* first estimates for the pendulum-style arm on a GA25-370 (130 rpm):
       replace with identified values (tools/identify.py)                  */
    c->J = 7e-4;   c->b = 0.026;  c->K = 0.03;  c->mgl = 0.045;  c->damping_ff = 1;
    c->wn = 16.0;  c->zeta = 0.8; c->ki_factor = 4.0; c->i_enable_deg = 10.0;
    c->i_deadband_deg = 0;
    c->pd_kp = 20.0; c->pd_kd = 1.2;
    c->v_supply = 12.0; c->v_drop = 2.0; c->u_max = 10.0;
    c->u_deadzone = 0.0; c->plan_margin = 0.8;
    c->pwm_freq_hz = 5000; c->motor_invert = 0;
    c->counts_per_rev = 2068.0;     /* 11 pulses x 4 edges x 47 - CALIBRATE */
    c->enc_invert = 0;
    strcpy(c->enc_device, "auto");
    c->vel_window = 2; c->vel_tau = 0.005;
    c->control_hz = 200; c->overrun_fault_ms = 20.0;
    c->theta_max_deg = 130.0; c->err_fault_deg = 15.0;
    c->hold_tol_deg = 1.0; c->hold_time = 0.3; c->settle_max = 1.0;
    c->stall_u = 6.0; c->stall_w_deg = 2.0; c->stall_time = 0.7;
    c->home_still_deg = 1.0; c->home_time = 0.5;
    c->pin_in1 = 23; c->pin_in2 = 24; c->pwm_chip = -1; c->pwm_channel = 0;
    c->sim_model_err = 1.0; c->sim_coulomb = 0.0;
}

static char *trim(char *s)
{
    while (isspace((unsigned char)*s)) s++;
    char *e = s + strlen(s);
    while (e > s && isspace((unsigned char)e[-1])) *--e = 0;
    return s;
}

int config_load(config_t *c, const char *path)
{
    FILE *f = fopen(path, "r");
    if (!f) return -1;
    char line[256];
    int ln = 0;
    while (fgets(line, sizeof line, f)) {
        ln++;
        char *hash = strchr(line, '#');
        if (hash) *hash = 0;
        char *eq = strchr(line, '=');
        if (!eq) {
            if (*trim(line)) fprintf(stderr, "%s:%d: expected 'key = value'\n", path, ln);
            continue;
        }
        *eq = 0;
        char *k = trim(line), *v = trim(eq + 1);
        size_t i;
        for (i = 0; i < NKEYS; i++)
            if (strcmp(keys[i].name, k) == 0) break;
        if (i == NKEYS) { fprintf(stderr, "%s:%d: unknown key '%s'\n", path, ln, k); continue; }
        char *p = (char *)c + keys[i].off;
        switch (keys[i].type) {
        case T_DBL: *(double *)p = strtod(v, NULL); break;
        case T_INT: *(int *)p = (int)strtol(v, NULL, 0); break;
        case T_STR: snprintf(p, sizeof c->enc_device, "%s", v); break;
        }
    }
    fclose(f);
    return 0;
}

void config_print(const config_t *c, FILE *f)
{
    for (size_t i = 0; i < NKEYS; i++) {
        const char *p = (const char *)c + keys[i].off;
        switch (keys[i].type) {
        case T_DBL: fprintf(f, "  %-16s = %g\n", keys[i].name, *(const double *)p); break;
        case T_INT: fprintf(f, "  %-16s = %d\n", keys[i].name, *(const int *)p); break;
        case T_STR: fprintf(f, "  %-16s = %s\n", keys[i].name, p); break;
        }
    }
}
