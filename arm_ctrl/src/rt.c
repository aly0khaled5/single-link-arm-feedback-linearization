/* rt.c - thread creation with SCHED_FIFO when permitted */
#include <sched.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "rt.h"

/* small fixed stacks: with mlockall() every stack is locked into RAM, and a
   normal user may only lock a few MB (RLIMIT_MEMLOCK) */
#define STACK_BYTES (256 * 1024)

int rt_thread(pthread_t *t, int prio, const char *name, void *(*fn)(void *), void *arg)
{
    pthread_attr_t a;
    pthread_attr_init(&a);
    pthread_attr_setstacksize(&a, STACK_BYTES);
    if (prio > 0) {
        struct sched_param sp;
        memset(&sp, 0, sizeof sp);
        sp.sched_priority = prio;
        pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED);
        pthread_attr_setschedpolicy(&a, SCHED_FIFO);
        pthread_attr_setschedparam(&a, &sp);
        if (pthread_create(t, &a, fn, arg) == 0) { pthread_attr_destroy(&a); return 0; }
        fprintf(stderr, "note: no real-time priority for the %s thread (run with sudo); "
                        "using a normal thread\n", name);
        pthread_attr_setinheritsched(&a, PTHREAD_INHERIT_SCHED);
    }
    int r = pthread_create(t, &a, fn, arg);
    pthread_attr_destroy(&a);
    return r;
}

double mono_now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}
