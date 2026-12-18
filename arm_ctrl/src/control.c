/* control.c - real-time control thread and state machine (report Tables I, II) */
#include <math.h>
#include <pthread.h>
#include <string.h>
#include <time.h>
#include "control.h"
#include "hw.h"
#include "logger.h"
#include "rt.h"

#define DEG (M_PI / 180.0)
#define QN 32
#define HN 64

static config_t C;
static pthread_t thread;
static pthread_mutex_t mtx = PTHREAD_MUTEX_INITIALIZER;
static command_t queue[QN];
static int qn, quit;
static long posted;            /* id of the last command queued */
static status_t st;

long control_post(const command_t *c)
{
    long r = -1;
    pthread_mutex_lock(&mtx);
    if (qn < QN) { queue[qn++] = *c; r = ++posted; }
    pthread_mutex_unlock(&mtx);
    return r;
}

void control_get_status(status_t *s)
{
    pthread_mutex_lock(&mtx);
    *s = st;
    pthread_mutex_unlock(&mtx);
}

static double ts_sec(const struct timespec *t) { return t->tv_sec + t->tv_nsec * 1e-9; }

static void *loop(void *arg)
{
    (void)arg;
    const double Ts = 1.0 / C.control_hz;
    const long period_ns = (long)(1e9 / C.control_hz);
    const double cnt2rad = 2 * M_PI / C.counts_per_rev;
    const int N = C.vel_window < 1 ? 1 : (C.vel_window >= HN ? HN - 1 : C.vel_window);

    double hist[HN] = {0}, w = 0.0;     /* angle history for the velocity estimate */
    int hi = 0;
    state_t state = ST_IDLE;
    ctrl_mode_t mode = MODE_FLI;        /* integral version recommended (Sec. VIII-D) */
    ctrl_state_t cs;
    ctrl_reset(&cs);
    traj_t cur, pend;
    memset(&cur, 0, sizeof cur);
    memset(&pend, 0, sizeof pend);
    int have_pend = 0, homed = 0;
    double tr_t0 = 0, ref = 0, hold_tmr = 0, still_tmr = 0, stall_tmr = 0;
    long overruns = 0;
    double max_late = 0;
    command_t local[QN];

    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    const double t0 = ts_sec(&next);

    while (!__atomic_load_n(&quit, __ATOMIC_RELAXED)) {
        /* ---- wait for the next period (absolute time, no drift) ---- */
        next.tv_nsec += period_ns;
        while (next.tv_nsec >= 1000000000L) { next.tv_nsec -= 1000000000L; next.tv_sec++; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        double now = mono_now(), late = now - ts_sec(&next);
        if (late > max_late) max_late = late;
        int timing_bad = late > C.overrun_fault_ms * 1e-3;
        if (timing_bad) { overruns++; clock_gettime(CLOCK_MONOTONIC, &next); }
        double t = now - t0;

        /* ---- measure ---- */
        hw_tick(Ts);
        long count = hw_count();
        double th = count * cnt2rad;
        double old = hist[(hi - N + HN) % HN];
        hist[hi] = th; hi = (hi + 1) % HN;
        w += Ts / (C.vel_tau + Ts) * ((th - old) / (N * Ts) - w);

        int event = EV_NONE;
#define ZERO_ENCODER() do { hw_zero(); count = 0; th = 0; w = 0; \
                            memset(hist, 0, sizeof hist); ref = 0; } while (0)

        /* ---- commands from the user-interface thread ---- */
        pthread_mutex_lock(&mtx);
        int nloc = qn;
        long done = posted;
        memcpy(local, queue, nloc * sizeof local[0]);
        qn = 0;
        pthread_mutex_unlock(&mtx);
        for (int i = 0; i < nloc; i++) {
            const command_t *c = &local[i];
            switch (c->type) {
            case CMD_STOP:
                have_pend = 0;
                if (state != ST_IDLE) { state = ST_IDLE; event = EV_STOP; }
                break;
            case CMD_RESET:
                if (state == ST_FAULT) { state = ST_IDLE; event = EV_RESET; }
                break;
            case CMD_START:
                if (state == ST_IDLE) {
                    /* zero only at the first start of a run: the gearbox holds the
                       arm where it stops, so later starts keep the existing zero
                       (use 'zero' in Idle to re-zero by hand) */
                    state = ST_HOMING; event = EV_START;
                    still_tmr = 0;
                    ref = homed ? th : 0;
                }
                break;
            case CMD_ZERO:
                if (state == ST_IDLE) ZERO_ENCODER();
                break;
            case CMD_TRAJ:
                pend = c->traj; have_pend = 1;
                break;
            case CMD_MODE:
                mode = c->mode; ctrl_reset(&cs);
                break;
            case CMD_FAULT:
                if (state == ST_TRACKING || state == ST_HOLDING) { state = ST_FAULT; event = EV_F_INJECT; }
                break;
            }
        }

        /* ---- state machine and control law ---- */
        double thd = ref, wd = 0, ad = 0, u = 0;
        int logmode = mode;

#define START_PENDING(ev) do {                                              \
            cur = pend; have_pend = 0;                                      \
            if (cur.type == TRAJ_QUINTIC) cur.p[0] = ref;                   \
            if (cur.type == TRAJ_SINE) cur.th0 = ref;                       \
            tr_t0 = t; hold_tmr = 0; stall_tmr = 0;                         \
            ref = traj_end(&cur, ref);                                      \
            state = ST_TRACKING; event = (ev);                              \
        } while (0)

        switch (state) {
        case ST_HOMING:   /* motor off; zero the encoder once the arm hangs still */
            if (!homed) {
                still_tmr = fabs(w) < C.home_still_deg * DEG ? still_tmr + Ts : 0;
                if (still_tmr >= C.home_time) {
                    ZERO_ENCODER(); thd = 0;
                    homed = 1; event = EV_HOMED;
                }
            } else if (have_pend) {
                ref = th;               /* start the move from where the arm is now */
                ctrl_reset(&cs);
                START_PENDING(EV_TRAJ);
            }
            break;

        case ST_HOLDING:
            if (have_pend) { ctrl_reset(&cs); START_PENDING(EV_NEWTRAJ); break; }
            u = ctrl_update(&cs, &C, mode, ref, 0, 0, th, w, Ts);
            break;

        default:
            break;
        }

        if (state == ST_TRACKING) {
            double tt = t - tr_t0;
            if (cur.type == TRAJ_STEP) {                 /* open-loop test E1 */
                logmode = -1; thd = th;
                if (tt < cur.total) u = cur.u_step;
                else { state = ST_IDLE; event = EV_STEPDONE; }
            } else {
                traj_eval(&cur, tt, &thd, &wd, &ad);
                u = ctrl_update(&cs, &C, mode, thd, wd, ad, th, w, Ts);
                if (tt >= cur.total) {
                    hold_tmr = fabs(thd - th) < C.hold_tol_deg * DEG ? hold_tmr + Ts : 0;
                    if (hold_tmr >= C.hold_time) { state = ST_HOLDING; event = EV_DONE; }
                    else if (tt >= cur.total + C.settle_max) { state = ST_HOLDING; event = EV_DONE_LATE; }
                }
            }
        }

        /* ---- fault checks (Tracking / Holding -> Fault) ---- */
        if (state == ST_TRACKING || state == ST_HOLDING) {
            int f = EV_NONE;
            if (fabs(th) > C.theta_max_deg * DEG) f = EV_F_ANGLE;
            else if (logmode >= 0 && fabs(thd - th) > C.err_fault_deg * DEG) f = EV_F_ERROR;
            else if (hw_encoder_fault()) f = EV_F_ENCODER;
            else if (timing_bad) f = EV_F_TIMING;
            else {
                stall_tmr = (fabs(u) > C.stall_u && fabs(w) < C.stall_w_deg * DEG) ? stall_tmr + Ts : 0;
                if (stall_tmr >= C.stall_time) f = EV_F_STALL;
            }
            if (f != EV_NONE) { state = ST_FAULT; event = f; have_pend = 0; }
        }

        /* ---- actuate: the driver is only enabled in Tracking and Holding ---- */
        if (state == ST_TRACKING || state == ST_HOLDING) hw_apply(u);
        else { u = 0; hw_off(); }

        /* ---- log and publish status ---- */
        logrec_t r = { t, thd, th, wd, w, ad, u, count, state, logmode, event };
        logger_push(&r);

        pthread_mutex_lock(&mtx);
        st.t = t; st.th = th; st.w = w; st.thd = thd; st.u = u; st.count = count;
        st.state = state; st.mode = mode; st.homed = homed; st.pending = have_pend;
        st.ref_end = have_pend ? traj_end(&pend, ref) : ref;
        st.overruns = overruns; st.max_late_ms = max_late * 1e3;
        st.cmd_done = done;
        pthread_mutex_unlock(&mtx);
    }
    hw_off();
    return NULL;
}

int control_start(const config_t *cfg)
{
    C = *cfg;
    quit = 0;
    return rt_thread(&thread, 80, "control", loop, NULL);
}

void control_stop(void)
{
    __atomic_store_n(&quit, 1, __ATOMIC_RELAXED);
    pthread_join(thread, NULL);
}
