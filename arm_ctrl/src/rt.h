/* rt.h - small real-time helpers */
#ifndef RT_H
#define RT_H

#include <pthread.h>

/* create a thread; prio > 0 asks for SCHED_FIFO with that priority and falls
   back to a normal thread (with a warning) when not allowed (not root)       */
int rt_thread(pthread_t *t, int prio, const char *name, void *(*fn)(void *), void *arg);

double mono_now(void);   /* CLOCK_MONOTONIC in seconds */

#endif
