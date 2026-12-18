/*
 * fsm.h - the five discrete states (report Table I) and the events that move
 * between them (Table II). With the ESP32 removed, "no UART update for 50 ms"
 * is replaced by a control-loop deadline fault and an encoder-event-loss fault;
 * the over-current fault is detected as a stall (high command, no motion).
 */
#ifndef FSM_H
#define FSM_H

typedef enum { ST_IDLE = 0, ST_HOMING, ST_TRACKING, ST_HOLDING, ST_FAULT, ST_COUNT } state_t;

typedef enum {
    EV_NONE = 0,
    EV_START,      /* Idle -> Homing                         */
    EV_HOMED,      /* encoder zeroed (stays in Homing)       */
    EV_TRAJ,       /* Homing -> Tracking                     */
    EV_DONE,       /* Tracking -> Holding                    */
    EV_DONE_LATE,  /* Tracking -> Holding, error above tol   */
    EV_NEWTRAJ,    /* Holding -> Tracking                    */
    EV_STEPDONE,   /* open-loop step finished -> Idle        */
    EV_STOP,       /* any -> Idle                            */
    EV_RESET,      /* Fault -> Idle                          */
    EV_F_ANGLE,    /* faults: Tracking/Holding -> Fault      */
    EV_F_ERROR,
    EV_F_STALL,
    EV_F_ENCODER,
    EV_F_TIMING,
    EV_F_INJECT,
    EV_COUNT
} event_t;

const char *state_name(int s);
const char *event_name(int e);
int         state_parse(const char *s);   /* -1 if unknown */

#endif
