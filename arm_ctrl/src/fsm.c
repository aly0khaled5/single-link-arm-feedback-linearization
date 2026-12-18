/* fsm.c - state and event names */
#include <strings.h>
#include "fsm.h"

static const char *snames[ST_COUNT] = { "Idle", "Homing", "Tracking", "Holding", "Fault" };

static const char *enames[EV_COUNT] = {
    "", "start command", "homing complete, encoder zeroed", "trajectory started",
    "trajectory finished and error within tolerance",
    "trajectory finished, settle time up (residual error above tolerance)", "new trajectory",
    "open-loop step finished", "stop command", "reset command",
    "FAULT: angle limit exceeded", "FAULT: tracking error above limit",
    "FAULT: stall / over-current (high command, no motion)",
    "FAULT: encoder events lost", "FAULT: control loop missed its deadline",
    "FAULT: injected by the user",
};

const char *state_name(int s) { return (s >= 0 && s < ST_COUNT) ? snames[s] : "?"; }
const char *event_name(int e) { return (e >= 0 && e < EV_COUNT) ? enames[e] : "?"; }

int state_parse(const char *s)
{
    for (int i = 0; i < ST_COUNT; i++)
        if (strcasecmp(s, snames[i]) == 0) return i;
    return -1;
}
