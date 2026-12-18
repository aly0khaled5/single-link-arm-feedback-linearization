/*
 * logger.h - CSV logging thread. The control thread pushes one record per
 * period into a lock-free ring buffer (no file I/O or printing in the
 * real-time thread); the logger thread writes the CSV, prints state changes
 * and the tracking metrics (RMS and max error) at the end of each trajectory.
 */
#ifndef LOGGER_H
#define LOGGER_H

#include <stddef.h>

typedef struct {
    double t, thd, th, wd, w, ad, u;   /* s, rad, rad, rad/s, rad/s, rad/s^2, V */
    long   count;
    int    state, mode, event;          /* mode -1 = open-loop step */
} logrec_t;

int  logger_start(const char *dir, char *path_out, size_t n);
void logger_push(const logrec_t *r);   /* real-time safe */
void logger_stop(void);

#endif
