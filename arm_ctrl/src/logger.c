/* logger.c - ring buffer + CSV writer thread */
#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "controller.h"
#include "fsm.h"
#include "logger.h"
#include "rt.h"

#define RAD2DEG (180.0 / M_PI)
#define LOG_N 16384u            /* power of two, ~80 s at 200 Hz */

static logrec_t ring[LOG_N];
static unsigned head, tail;     /* head: producer, tail: consumer */
static unsigned long dropped;
static int run;
static FILE *fp;
static pthread_t th;

/* tracking metrics of the current Tracking period */
static double m_t0, m_se, m_emax, m_umax;
static long m_n;
static int m_mode, prev_state = -1;

void logger_push(const logrec_t *r)
{
    unsigned h = __atomic_load_n(&head, __ATOMIC_RELAXED);
    unsigned t = __atomic_load_n(&tail, __ATOMIC_ACQUIRE);
    if (h - t >= LOG_N) { dropped++; return; }
    ring[h % LOG_N] = *r;
    __atomic_store_n(&head, h + 1, __ATOMIC_RELEASE);
}

static void handle(const logrec_t *r)
{
    double e = r->thd - r->th;
    fprintf(fp, "%.4f,%s,%s,%.3f,%.3f,%.2f,%.2f,%.1f,%.3f,%.3f,%ld\n",
            r->t, state_name(r->state), mode_name(r->mode),
            r->thd * RAD2DEG, r->th * RAD2DEG, r->wd * RAD2DEG, r->w * RAD2DEG,
            r->ad * RAD2DEG, r->u, e * RAD2DEG, r->count);

    if (r->event != EV_NONE || r->state != prev_state) {
        if (prev_state == ST_TRACKING && r->state != ST_TRACKING && m_n > 0 && m_mode >= 0)
            printf("[%7.2f s] tracking result (%s): RMS error %.2f deg, max |error| %.2f deg, "
                   "peak |u| %.2f V over %.2f s\n", r->t, mode_name(m_mode),
                   sqrt(m_se / m_n) * RAD2DEG, m_emax * RAD2DEG, m_umax, r->t - m_t0);
        if (r->event != EV_NONE)
            printf("[%7.2f s] %s -> state %s\n", r->t, event_name(r->event), state_name(r->state));
        if (r->state == ST_TRACKING && prev_state != ST_TRACKING) {
            m_t0 = r->t; m_se = m_emax = m_umax = 0; m_n = 0; m_mode = r->mode;
        }
        fflush(stdout);
    }
    if (r->state == ST_TRACKING) {
        m_se += e * e; m_n++;
        if (fabs(e) > m_emax) m_emax = fabs(e);
        if (fabs(r->u) > m_umax) m_umax = fabs(r->u);
        m_mode = r->mode;
    }
    prev_state = r->state;
}

static void drain(void)
{
    unsigned h = __atomic_load_n(&head, __ATOMIC_ACQUIRE);
    unsigned t = __atomic_load_n(&tail, __ATOMIC_RELAXED);
    while (t != h) {
        handle(&ring[t % LOG_N]);
        t++;
        __atomic_store_n(&tail, t, __ATOMIC_RELEASE);
    }
}

static void *loop(void *arg)
{
    (void)arg;
    while (__atomic_load_n(&run, __ATOMIC_RELAXED)) {
        drain();
        fflush(fp);
        usleep(20000);
    }
    drain();
    return NULL;
}

int logger_start(const char *dir, char *path_out, size_t n)
{
    if (mkdir(dir, 0755) < 0 && errno != EEXIST) { perror(dir); return -1; }
    char stamp[32];
    time_t now = time(NULL);
    strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", localtime(&now));
    snprintf(path_out, n, "%s/run_%s.csv", dir, stamp);
    fp = fopen(path_out, "w");
    if (!fp) { perror(path_out); return -1; }
    fprintf(fp, "t_s,state,mode,theta_d_deg,theta_deg,omega_d_deg_s,omega_deg_s,"
                "alpha_d_deg_s2,u_V,e_deg,count\n");
    run = 1;
    return rt_thread(&th, 0, "logger", loop, NULL);
}

void logger_stop(void)
{
    if (!fp) return;
    __atomic_store_n(&run, 0, __ATOMIC_RELAXED);
    pthread_join(th, NULL);
    fclose(fp);
    fp = NULL;
    if (dropped) printf("warning: %lu log records dropped\n", dropped);
}
