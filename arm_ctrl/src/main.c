/*
 * main.c - single-link arm trajectory tracking on a Raspberry Pi 4.
 *
 * Threads (POSIX):
 *   encoder  (SCHED_FIFO 85, hardware only) - sums kernel quadrature events
 *   control  (SCHED_FIFO 80)                - control law + state machine
 *   logger   (normal)                       - CSV file, messages, metrics
 *   main     (normal)                       - user interface / script runner
 *
 * Usage:  sudo ./armctl [-c arm.conf] [-l logs]      (hardware)
 *              ./armctl --sim                        (simulation, no hardware)
 *              ./armctl --sim < scripts/demo.txt     (run a command script)
 */
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#include "config.h"
#include "control.h"
#include "hw.h"
#include "logger.h"
#include "rt.h"

#define DEG (M_PI / 180.0)

static volatile sig_atomic_t g_quit;
static config_t cfg;

static void on_signal(int s) { (void)s; g_quit = 1; }
static void on_crash(int s) { hw_emergency_off(); signal(s, SIG_DFL); raise(s); }

static void help(void)
{
    puts("commands (angles in degrees, 0 = hanging straight down):\n"
         "  start                 Idle -> Homing: let the arm hang still, encoder is zeroed\n"
         "  quintic <deg> <T>     quintic move from the current reference to <deg> in T s\n"
         "  wp <T> <deg> [deg..]  waypoint sequence, T s per segment\n"
         "  demo                  0 -> 90 -> 0 deg, 1 s per segment (hardware sheet example)\n"
         "  sine <A> <f> <n>      theta = A(1 - cos 2 pi f t) for n cycles\n"
         "  step <V> <T>          open-loop voltage step for T s (experiment E1)\n"
         "  mode fl|flnoff|fli|pd controller: FL, FL without feed-forward, FL+integral, PD\n"
         "  stop                  any -> Idle (motor off)\n"
         "  reset                 Fault -> Idle\n"
         "  fault                 inject a fault (experiment E7)\n"
         "  zero                  zero the encoder (Idle only)\n"
         "  status                print the current state\n"
         "  config                print the parameters in use\n"
         "  disturb <Nm>          simulation only: constant disturbance torque\n"
         "  sleep <s>             pause (for scripts)\n"
         "  wait <state> [s]      wait until Idle/Homing/Tracking/Holding/Fault (timeout s)\n"
         "  quit                  motor off and exit");
}

static void print_status(void)
{
    status_t s;
    control_get_status(&s);
    printf("t=%.2f s  state=%s  mode=%s  homed=%d  pending=%d\n"
           "theta=%.2f deg  omega=%.1f deg/s  theta_d=%.2f deg  u=%.2f V  count=%ld\n"
           "deadline overruns=%ld  worst lateness=%.2f ms\n",
           s.t, state_name(s.state), mode_name(s.mode), s.homed, s.pending,
           s.th / DEG, s.w / DEG, s.thd / DEG, s.u, s.count, s.overruns, s.max_late_ms);
}

static void sleep_s(double s)
{
    double end = mono_now() + s;
    while (!g_quit && mono_now() < end) usleep(10000);
}

/* queue a command and wait until the control thread has processed it, so a
   following 'wait <state>' sees the effect of the command */
static void post_sync(const command_t *c)
{
    long id = control_post(c);
    if (id < 0) { puts("command queue full"); return; }
    double end = mono_now() + 1.0;
    status_t s;
    do {
        usleep(2000);
        control_get_status(&s);
    } while (s.cmd_done < id && mono_now() < end);
}

static void post_simple(cmd_type_t t)
{
    command_t c;
    memset(&c, 0, sizeof c);
    c.type = t;
    post_sync(&c);
}

static void post_traj(const traj_t *tr)
{
    char msg[200];
    if (!traj_check(tr, &cfg, msg, sizeof msg)) {
        printf("rejected by the feasibility check (eq. 4): %s\n", msg);
        return;
    }
    command_t c;
    memset(&c, 0, sizeof c);
    c.type = CMD_TRAJ;
    c.traj = *tr;
    post_sync(&c);
    status_t s;
    control_get_status(&s);
    printf("accepted: %s\n", msg);
    if (s.state == ST_IDLE) puts("(queued - type 'start' to home the arm and run it)");
}

/* the trajectory starts at the current reference; after homing that is 0 */
static double start_ref(void)
{
    status_t s;
    control_get_status(&s);
    return (s.state == ST_TRACKING || s.state == ST_HOLDING) ? s.ref_end : 0.0;
}

static int handle(int argc, char **argv)
{
    const char *c = argv[0];
    traj_t tr;
    if (!strcmp(c, "help") || !strcmp(c, "?")) help();
    else if (!strcmp(c, "quit") || !strcmp(c, "exit")) return 1;
    else if (!strcmp(c, "start")) post_simple(CMD_START);
    else if (!strcmp(c, "stop")) post_simple(CMD_STOP);
    else if (!strcmp(c, "reset")) post_simple(CMD_RESET);
    else if (!strcmp(c, "zero")) post_simple(CMD_ZERO);
    else if (!strcmp(c, "fault")) post_simple(CMD_FAULT);
    else if (!strcmp(c, "status")) print_status();
    else if (!strcmp(c, "config")) config_print(&cfg, stdout);
    else if (!strcmp(c, "mode") && argc == 2) {
        int m = mode_parse(argv[1]);
        if (m < 0) { puts("modes: fl flnoff fli pd"); return 0; }
        command_t cmd;
        memset(&cmd, 0, sizeof cmd);
        cmd.type = CMD_MODE; cmd.mode = (ctrl_mode_t)m;
        post_sync(&cmd);
        printf("controller: %s\n", mode_name(m));
    } else if (!strcmp(c, "quintic") && argc == 3) {
        double p = atof(argv[1]);
        traj_quintic_seq(&tr, start_ref(), &p, 1, atof(argv[2]));
        post_traj(&tr);
    } else if (!strcmp(c, "wp") && argc >= 3) {
        double p[TRAJ_MAXPTS];
        int n = 0;
        for (int i = 2; i < argc && n < TRAJ_MAXPTS - 1; i++) p[n++] = atof(argv[i]);
        traj_quintic_seq(&tr, start_ref(), p, n, atof(argv[1]));
        post_traj(&tr);
    } else if (!strcmp(c, "demo")) {
        double p[2] = { 90, 0 };
        traj_quintic_seq(&tr, start_ref(), p, 2, 1.0);
        post_traj(&tr);
    } else if (!strcmp(c, "sine") && argc == 4) {
        traj_sine(&tr, start_ref(), atof(argv[1]), atof(argv[2]), atoi(argv[3]));
        post_traj(&tr);
    } else if (!strcmp(c, "step") && argc == 3) {
        traj_step(&tr, atof(argv[1]), atof(argv[2]));
        post_traj(&tr);
    } else if (!strcmp(c, "disturb") && argc == 2) {
        hw_set_disturbance(atof(argv[1]));
        printf("disturbance %.3f N m (simulation only)\n", atof(argv[1]));
    } else if (!strcmp(c, "sleep") && argc == 2) {
        sleep_s(atof(argv[1]));
    } else if (!strcmp(c, "wait") && argc >= 2) {
        int want = state_parse(argv[1]);
        if (want < 0) { puts("states: Idle Homing Tracking Holding Fault"); return 0; }
        double tmo = argc >= 3 ? atof(argv[2]) : 30.0, end = mono_now() + tmo;
        status_t s;
        for (;;) {
            control_get_status(&s);
            if ((int)s.state == want || g_quit) break;
            if (mono_now() > end) { printf("wait: timeout, state is %s\n", state_name(s.state)); break; }
            usleep(10000);
        }
    } else {
        printf("unknown command or wrong arguments: %s (type 'help')\n", c);
    }
    return 0;
}

int main(int argc, char **argv)
{
    int sim = 0;
    const char *conf = "arm.conf", *logdir = "logs";
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--sim")) sim = 1;
        else if (!strcmp(argv[i], "-c") && i + 1 < argc) conf = argv[++i];
        else if (!strcmp(argv[i], "-l") && i + 1 < argc) logdir = argv[++i];
        else { fprintf(stderr, "usage: %s [--sim] [-c arm.conf] [-l logdir]\n", argv[0]); return 2; }
    }

    config_defaults(&cfg);
    if (config_load(&cfg, conf) < 0) fprintf(stderr, "note: %s not found, using defaults\n", conf);

    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_signal;           /* no SA_RESTART: Ctrl-C interrupts fgets */
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    signal(SIGSEGV, on_crash);
    signal(SIGBUS, on_crash);
    signal(SIGABRT, on_crash);
    signal(SIGFPE, on_crash);

    /* lock memory to avoid page faults in the RT threads - only as root, where
       there is no lock limit; as a normal user it would make thread creation fail */
    if (geteuid() == 0 && mlockall(MCL_CURRENT | MCL_FUTURE) != 0) perror("mlockall");

    if (hw_init(&cfg, sim) < 0) { hw_close(); return 1; }
    char logpath[256];
    if (logger_start(logdir, logpath, sizeof logpath) < 0) { hw_close(); return 1; }
    if (control_start(&cfg) != 0) { perror("control thread"); logger_stop(); hw_close(); return 1; }

    printf("single-link arm controller (%s), %d Hz, logging to %s\n",
           sim ? "SIMULATION" : "hardware", cfg.control_hz, logpath);
    int interactive = isatty(0);
    if (interactive) puts("type 'help' for commands");

    char line[512];
    while (!g_quit) {
        if (interactive) { printf("arm> "); fflush(stdout); }
        if (!fgets(line, sizeof line, stdin)) break;
        char *hash = strchr(line, '#');
        if (hash) *hash = 0;
        char *av[24];
        int ac = 0;
        for (char *tok = strtok(line, " \t\r\n"); tok && ac < 24; tok = strtok(NULL, " \t\r\n"))
            av[ac++] = tok;
        if (ac == 0) continue;
        if (!interactive) {
            printf("> ");
            for (int i = 0; i < ac; i++) printf("%s ", av[i]);
            printf("\n");
        }
        if (handle(ac, av)) break;
        fflush(stdout);
    }

    control_stop();          /* control thread turns the motor off on exit */
    hw_close();
    logger_stop();
    printf("motor off. log saved: %s\n", logpath);
    return 0;
}
