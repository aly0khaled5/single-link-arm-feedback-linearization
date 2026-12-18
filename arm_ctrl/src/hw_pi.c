/*
 * hw_pi.c - Raspberry Pi 4 back-end (replaces the ESP32).
 *
 *  Encoder : the kernel "rotary-encoder" driver decodes A/B in interrupt
 *            context (dtoverlay=rotary-encoder,...,relative_axis=1,
 *            steps-per-period=4). Every quadrature edge arrives as a +/-1
 *            REL_X event on /dev/input/eventN; a SCHED_FIFO thread adds them up.
 *            Edges are counted by the kernel, so user-space scheduling delays
 *            cannot lose counts.
 *  PWM     : hardware PWM0 on GPIO18 (dtoverlay=pwm,pin=18,func=2), driven
 *            through /sys/class/pwm -> L298N ENA.
 *  IN1/IN2 : GPIO23 / GPIO24 written directly through /dev/gpiomem.
 */
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include "hw.h"
#include "rt.h"

/* ---------- GPIO (BCM2711 registers through /dev/gpiomem) ---------- */
#define GPSET0 7   /* word offsets */
#define GPCLR0 10

static volatile uint32_t *gpio;
static int pin1, pin2, inv_motor, inv_enc;

static void gpio_output(int pin)
{
    int reg = pin / 10, shift = (pin % 10) * 3;
    uint32_t v = gpio[reg];
    v &= ~(7u << shift);
    v |= 1u << shift;
    gpio[reg] = v;
}

static inline void gpio_write(int pin, int level)
{
    if (level) gpio[GPSET0] = 1u << pin;
    else       gpio[GPCLR0] = 1u << pin;
}

/* ---------- hardware PWM through sysfs ---------- */
static int duty_fd = -1;
static long period_ns, last_duty_ns = -1;
static int last_dir = 99;
static double v_eff, u_lim;
static char pwm_path[128];

static int write_file(const char *path, const char *s)
{
    int fd = open(path, O_WRONLY);
    if (fd < 0) return -1;
    ssize_t n = write(fd, s, strlen(s));
    close(fd);
    return n < 0 ? -1 : 0;
}

static int first_pwmchip(void)
{
    DIR *d = opendir("/sys/class/pwm");
    if (!d) return -1;
    int best = -1;
    struct dirent *e;
    while ((e = readdir(d))) {
        int n;
        if (sscanf(e->d_name, "pwmchip%d", &n) == 1 && (best < 0 || n < best)) best = n;
    }
    closedir(d);
    return best;
}

static int pwm_init(int chip, int ch, int freq)
{
    char p[192], b[32];
    if (chip < 0) chip = first_pwmchip();
    if (chip < 0) {
        fprintf(stderr, "no /sys/class/pwm/pwmchipN: add 'dtoverlay=pwm,pin=18,func=2' "
                        "to /boot/firmware/config.txt and reboot\n");
        return -1;
    }
    snprintf(pwm_path, sizeof pwm_path, "/sys/class/pwm/pwmchip%d/pwm%d", chip, ch);
    snprintf(p, sizeof p, "%s/duty_cycle", pwm_path);
    if (access(p, F_OK) != 0) {
        snprintf(p, sizeof p, "/sys/class/pwm/pwmchip%d/export", chip);
        snprintf(b, sizeof b, "%d", ch);
        if (write_file(p, b) < 0 && errno != EBUSY) { perror("pwm export"); return -1; }
        snprintf(p, sizeof p, "%s/duty_cycle", pwm_path);
        for (int i = 0; i < 100 && access(p, W_OK) != 0; i++) usleep(10000);
    }
    period_ns = 1000000000L / (freq > 0 ? freq : 5000);
    snprintf(p, sizeof p, "%s/duty_cycle", pwm_path);
    write_file(p, "0");                          /* duty must be <= period */
    snprintf(p, sizeof p, "%s/period", pwm_path);
    snprintf(b, sizeof b, "%ld", period_ns);
    if (write_file(p, b) < 0) { perror("pwm period"); return -1; }
    snprintf(p, sizeof p, "%s/duty_cycle", pwm_path);
    duty_fd = open(p, O_WRONLY);
    if (duty_fd < 0) { perror("pwm duty_cycle"); return -1; }
    snprintf(p, sizeof p, "%s/enable", pwm_path);
    if (write_file(p, "1") < 0) { perror("pwm enable"); return -1; }
    return 0;
}

static void pwm_set_ns(long ns)
{
    if (ns == last_duty_ns) return;
    char b[32];
    int n = snprintf(b, sizeof b, "%ld", ns);
    if (pwrite(duty_fd, b, n, 0) == n) last_duty_ns = ns;
}

/* ---------- encoder through the kernel input device ---------- */
static int enc_fd = -1;
static long enc_raw, enc_zero;
static int enc_lost, enc_run;
static pthread_t enc_thread;

static int find_encoder(const char *want, char *out, size_t n)
{
    if (want[0] && strcmp(want, "auto") != 0) { snprintf(out, n, "%s", want); return 0; }
    for (int i = 0; i < 32; i++) {
        char p[64], name[256] = {0};
        snprintf(p, sizeof p, "/dev/input/event%d", i);
        int fd = open(p, O_RDONLY);
        if (fd < 0) continue;
        ioctl(fd, EVIOCGNAME(sizeof name - 1), name);
        close(fd);
        for (char *c = name; *c; c++) if (*c >= 'A' && *c <= 'Z') *c += 32;
        if (strstr(name, "rotary")) { snprintf(out, n, "%s", p); return 0; }
    }
    return -1;
}

static void *enc_loop(void *arg)
{
    (void)arg;
    struct input_event ev[64];
    struct pollfd pfd = { .fd = enc_fd, .events = POLLIN };
    while (__atomic_load_n(&enc_run, __ATOMIC_RELAXED)) {
        if (poll(&pfd, 1, 100) <= 0) continue;
        ssize_t n = read(enc_fd, ev, sizeof ev);
        if (n < 0) { if (errno == EINTR || errno == EAGAIN) continue; break; }
        for (size_t i = 0; i < (size_t)n / sizeof ev[0]; i++) {
            if (ev[i].type == EV_REL && ev[i].code == REL_X)
                __atomic_add_fetch(&enc_raw, ev[i].value, __ATOMIC_RELAXED);
            else if (ev[i].type == EV_SYN && ev[i].code == SYN_DROPPED)
                __atomic_store_n(&enc_lost, 1, __ATOMIC_RELAXED);
        }
    }
    return NULL;
}

/* ---------- back-end API ---------- */
int pi_init(const config_t *cfg)
{
    pin1 = cfg->pin_in1; pin2 = cfg->pin_in2;
    inv_motor = cfg->motor_invert; inv_enc = cfg->enc_invert;
    v_eff = cfg->v_supply - cfg->v_drop;
    u_lim = cfg->u_max < v_eff ? cfg->u_max : v_eff;

    int fd = open("/dev/gpiomem", O_RDWR | O_SYNC);
    if (fd < 0) { perror("/dev/gpiomem"); return -1; }
    gpio = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (gpio == MAP_FAILED) { perror("mmap gpio"); gpio = NULL; return -1; }
    gpio_write(pin1, 0); gpio_write(pin2, 0);
    gpio_output(pin1); gpio_output(pin2);

    if (pwm_init(cfg->pwm_chip, cfg->pwm_channel, cfg->pwm_freq_hz) < 0) return -1;

    char dev[160];
    if (find_encoder(cfg->enc_device, dev, sizeof dev) < 0) {
        fprintf(stderr, "no rotary encoder input device found: add 'dtoverlay=rotary-encoder,"
                        "pin_a=17,pin_b=27,relative_axis=1,steps-per-period=4' to "
                        "/boot/firmware/config.txt and reboot\n");
        return -1;
    }
    enc_fd = open(dev, O_RDONLY | O_NONBLOCK);
    if (enc_fd < 0) { perror(dev); return -1; }
    ioctl(enc_fd, EVIOCGRAB, 1);   /* keep the desktop from using it as a mouse */
    enc_run = 1;
    if (rt_thread(&enc_thread, 85, "encoder", enc_loop, NULL) != 0) { perror("encoder thread"); return -1; }
    printf("hardware: encoder %s, PWM %s (%d Hz), IN1 GPIO%d, IN2 GPIO%d\n",
           dev, pwm_path, cfg->pwm_freq_hz, pin1, pin2);
    return 0;
}

long pi_count(void)
{
    long c = __atomic_load_n(&enc_raw, __ATOMIC_RELAXED) - enc_zero;
    return inv_enc ? -c : c;
}

void pi_zero(void) { enc_zero = __atomic_load_n(&enc_raw, __ATOMIC_RELAXED); }

static void set_dir(int dir)   /* +1, -1, 0 = coast */
{
    if (dir == last_dir) return;
    last_dir = dir;
    int d = inv_motor ? -dir : dir;
    gpio_write(pin1, 0); gpio_write(pin2, 0);       /* never both high */
    if (d > 0) gpio_write(pin1, 1);
    else if (d < 0) gpio_write(pin2, 1);
}

void pi_apply(double u)
{
    if (u > u_lim) u = u_lim;
    if (u < -u_lim) u = -u_lim;
    double duty = fabs(u) / v_eff;
    long ns = (long)(duty * period_ns);
    if (ns <= 0) { pwm_set_ns(0); set_dir(0); return; }
    set_dir(u > 0 ? 1 : -1);
    pwm_set_ns(ns);
}

void pi_off(void)
{
    if (duty_fd >= 0) pwm_set_ns(0);
    if (gpio) set_dir(0);
}

void pi_emergency_off(void)   /* only async-signal-safe calls */
{
    if (duty_fd >= 0) { ssize_t r = pwrite(duty_fd, "0", 1, 0); (void)r; }
    if (gpio) { gpio[GPCLR0] = (1u << pin1) | (1u << pin2); }
}

int pi_encoder_fault(void) { return __atomic_load_n(&enc_lost, __ATOMIC_RELAXED); }

void pi_close(void)
{
    pi_off();
    __atomic_store_n(&enc_run, 0, __ATOMIC_RELAXED);
    if (enc_fd >= 0) { pthread_join(enc_thread, NULL); close(enc_fd); enc_fd = -1; }
    if (duty_fd >= 0) {
        char p[192];
        snprintf(p, sizeof p, "%s/enable", pwm_path);
        write_file(p, "0");
        close(duty_fd); duty_fd = -1;
    }
}
