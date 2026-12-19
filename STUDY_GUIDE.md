# Study guide: how the arm controller works and how to run it

This guide is for the evaluation. Read it in order. Section 1 gives the whole picture in two minutes, Section 2 is the flowchart, Section 3 explains every file, Section 4 walks through one 5 ms control period, and Section 6 tells you how to run everything yourself. Section 7 lists likely questions with short answers.

---

## 1. The whole system in two minutes

- **Goal:** make a motor-driven arm follow a smooth reference angle θd(t) (quintic moves, waypoints, sine waves) as closely as possible.
- **Where it runs:** one program called `armctl`, written in C, running on the Raspberry Pi 4. There is no microcontroller.
- **What it does 200 times a second (every 5 ms):**
  1. read the encoder → arm angle θ;
  2. estimate the angular velocity ω from the last angles;
  3. ask the trajectory for θd, ωd, αd at this moment;
  4. compute the motor voltage u with the feedback-linearization law;
  5. check for faults and update the state machine;
  6. send u to the L298N as a PWM duty cycle plus a direction;
  7. hand one log line to the logger.
- **Four threads** (programs running in parallel inside `armctl`):

  | Thread | File | Job |
  |---|---|---|
  | main | `main.c` | reads your commands (keyboard or a script file) |
  | control | `control.c` | the 200 Hz loop above |
  | encoder | `hw_pi.c` | adds up encoder pulses from the Linux kernel (hardware only) |
  | logger | `logger.c` | writes the CSV file and prints the results |

- **Two back-ends, same code:** `./armctl` drives the real arm through `hw_pi.c`. `./armctl --sim` replaces the arm with a mathematical model in `hw_sim.c`. Everything else (controller, state machine, trajectories, logging) is exactly the same code. This is why the simulation results in the report are trustworthy: they come from the same C controller.

**The control law** (in `controller.c`):

```
e  = θd − θ                 ė = ωd − ω
v  = αd + kd·ė + kp·e + ki·∫e            kp = ωn²,  kd = 2ζωn,  ki = 4ωn²
u  = ( J·v + b·ωd + mgl·sin θ ) / K   +   u_dz·dir
```

- The bracket cancels the arm's own dynamics (inertia J, friction b, gravity mgl·sin θ), so what is left is a simple linear system: ë + (kd + b/J)ė + kp·e = 0. That is what "feedback linearization" (also "computed torque") means.
- `u_dz·dir` (1.96 V) pushes through the gearbox's static friction in the direction the arm should move.
- With ωn = 16 rad/s and ζ = 0.8 the error dies out like a critically damped system (double pole at −16 rad/s).

---

## 2. Flowchart: which file talks to which

GitHub draws these diagrams automatically. In VS Code install the "Markdown Preview Mermaid Support" extension to see them.

### 2.1 Files and the data they pass

```mermaid
flowchart TB
    user(["You: keyboard or scripts/*.txt"])
    conf[("arm.conf")]

    subgraph armctl["armctl program (C, on the Pi)"]
        main["main.c<br/>reads commands, starts everything"]
        config["config.c / config.h<br/>parameters struct config_t"]
        traj["traj.c<br/>builds and evaluates trajectories,<br/>feasibility check"]
        control["control.c<br/>200 Hz loop + state machine"]
        ctrl["controller.c<br/>control law: u = f(θd, ωd, αd, θ, ω)"]
        fsm["fsm.c / fsm.h<br/>state and event names"]
        hw["hw.c<br/>picks real or simulated hardware"]
        pi["hw_pi.c<br/>GPIO, PWM, encoder thread"]
        sim["hw_sim.c<br/>RK4 model of the arm"]
        logger["logger.c<br/>ring buffer → CSV + messages"]
        rt["rt.c<br/>threads + clock"]
    end

    kernel["Linux kernel:<br/>rotary-encoder driver, PWM, /dev/gpiomem"]
    l298n["L298N → motor → arm"]
    enc["Encoder A/B"]
    csv[("logs/run_*.csv")]
    tools["tools/*.py, report/make_figures.py<br/>(laptop, offline)"]

    user -->|"text lines"| main
    conf -->|"key = value"| config
    config -->|"config_t"| main
    main -->|"degrees, times"| traj
    traj -->|"traj_t + accepted/rejected"| main
    main -->|"command_t via control_post()"| control
    control -->|"status_t via control_get_status()"| main
    control -->|"traj_eval(t)"| traj
    traj -->|"θd, ωd, αd"| control
    control -->|"θd ωd αd θ ω"| ctrl
    ctrl -->|"u (volts)"| control
    fsm -. "state/event names" .- control
    control -->|"hw_apply(u), hw_off()"| hw
    hw -->|"hw_count() = counts"| control
    hw --> pi
    hw --> sim
    pi -->|"PWM duty + IN1/IN2"| kernel
    kernel -->|"+1/−1 edge events"| pi
    kernel --> l298n
    enc --> kernel
    control -->|"logrec_t via logger_push()"| logger
    logger -->|"one row per 5 ms"| csv
    csv --> tools
    rt -. "rt_thread(), mono_now()" .- control
```

### 2.2 What happens in one 5 ms period (control.c)

```mermaid
flowchart TB
    A["sleep until the next 5 ms tick<br/>(clock_nanosleep, absolute time)"] --> B["hw_count() → angle θ<br/>velocity ω from last angles + low-pass"]
    B --> C["take new commands from main.c<br/>(start, stop, traj, mode, fault, reset)"]
    C --> D{"state?"}
    D -->|Idle / Fault| OFF["u = 0, motor off"]
    D -->|Homing| H["arm still for 0.5 s?<br/>→ zero encoder; trajectory waiting? → Tracking"]
    D -->|Tracking| T["traj_eval → θd ωd αd<br/>ctrl_update → u<br/>finished and |e| < 1° for 0.3 s → Holding"]
    D -->|Holding| HO["hold the end angle with ctrl_update<br/>new trajectory → Tracking"]
    T --> F["fault checks: angle > 130°, error > 15°,<br/>stall, encoder lost, deadline missed"]
    HO --> F
    F -->|fault| FA["state = Fault, motor off"]
    F -->|ok| APPLY["hw_apply(u) → PWM + direction"]
    OFF --> LOG
    H --> LOG
    FA --> LOG
    APPLY --> LOG["logger_push(record), update status"]
    LOG --> A
```

### 2.3 State machine

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Homing: T1 start
    Homing --> Tracking: T2 homed and a trajectory is queued
    Tracking --> Holding: T3 done and |e| below 1 deg for 0.3 s (or 1 s settle time up)
    Holding --> Tracking: T4 new trajectory
    Tracking --> Fault: T5 any fault
    Holding --> Fault: T5 any fault
    Fault --> Idle: T6 reset
    Homing --> Idle: T7 stop
    Tracking --> Idle: T7 stop
    Holding --> Idle: T7 stop
```

---

## 3. Every file, one by one

### Program files (`arm_ctrl/src/`)

#### `main.c`: the front door (about 250 lines)
- **Job:** starts the program, then reads your commands one line at a time.
- **Start-up order in `main()`:**
  1. read the options `--sim`, `-c file`, `-l logdir`;
  2. `config_defaults()` then `config_load("arm.conf")`;
  3. install Ctrl-C and crash handlers (a crash calls `hw_emergency_off()` so the motor never keeps running);
  4. `mlockall()` if run as root (keeps memory in RAM so the loop never waits for the disk);
  5. `hw_init()` → `logger_start()` → `control_start()`;
  6. loop: read a line, split it into words, call `handle()`.
- **`handle()`** turns a command into an action. Examples:
  - `quintic 90 1` → `traj_quintic_seq()` builds the trajectory → `traj_check()` tests feasibility → `post_sync()` sends it to the control thread.
  - `start`, `stop`, `reset`, `fault`, `mode fli` → a `command_t` sent with `control_post()`.
  - `wait Holding 10` → keeps reading the status until the state is Holding (used in scripts).
  - `status` → prints θ, ω, u, the state and the timing statistics.
- **Sends:** `command_t` to `control.c`. **Receives:** `status_t` from `control.c`.
- **Important:** `main.c` never touches the motor. Only the control thread does.

#### `config.h` / `config.c`: all the numbers
- `config.h` defines `config_t`, one struct with every parameter: model (J, b, K, mgl), gains (ωn, ζ, ki_factor), voltage limits, encoder counts per revolution, fault limits, pin numbers.
- `config.c`:
  - `config_defaults()` fills safe defaults;
  - `config_load()` reads `arm.conf` lines like `wn = 16.0` and writes them into the struct (it uses a table of names and `offsetof`, so adding a parameter is one line);
  - `config_print()` is the `config` command.
- **Why it matters:** you can retune the controller or paste new identified parameters by editing `arm.conf`. No recompiling.

#### `control.h` / `control.c`: the heart (the 200 Hz loop)
- `control_start()` creates the control thread with real-time priority 80 (`rt_thread()` in `rt.c`).
- **The two ways other threads talk to it,** both protected by a mutex (a lock so two threads never edit the same data at once):
  - `control_post(cmd)`: puts a command into a queue of 32;
  - `control_get_status(&s)`: copies out the latest status.
- **The loop `loop()`** does Section 4 below every 5 ms. Key details:
  - **Timing:** `clock_nanosleep(..., TIMER_ABSTIME, ...)` wakes at absolute times t0 + k·5 ms, so the timing never drifts. If it wakes more than 20 ms late, that is a deadline fault.
  - **Velocity:** `ω = low-pass( (θ_now − θ_2 samples ago) / (2·Ts) )` with a 5 ms time constant. The encoder gives only angle, so velocity must be estimated.
  - **State machine:** a `switch (state)` with the five states. The `START_PENDING` macro starts a queued trajectory from the current reference.
  - **Faults:** checked only in Tracking and Holding.
  - **Actuation:** the motor is powered only in Tracking and Holding; otherwise `hw_off()`.
- **Calls:** `hw_tick`, `hw_count`, `hw_zero`, `hw_apply`, `hw_off`, `hw_encoder_fault` (hardware); `traj_eval`, `traj_end` (trajectory); `ctrl_update`, `ctrl_reset` (control law); `logger_push` (log).

#### `controller.h` / `controller.c`: the control law
- One main function: `ctrl_update(state, config, mode, θd, ωd, αd, θ, ω, dt)` → returns u in volts.
- **Four modes** (the `mode` command), used for the comparison experiments:

  | Mode | Meaning |
  |---|---|
  | `fl` | feedback linearization with acceleration feed-forward αd |
  | `flnoff` | the same without αd (shows why feed-forward matters) |
  | `fli` | `fl` plus integral action (the default, used for all main results) |
  | `pd` | plain PD, u = kp·e + kd·ė, no model (the baseline) |

- **Anti-windup:** the integral only grows when |e| < 10°, |e| is bigger than about one encoder count, and the output is not saturated. Without the deadband the integral would slowly charge up, the gearbox would suddenly break loose, and the arm would hunt around the target (this was the "holding hunting" bug we fixed).
- **Friction compensation:** adds ±1.96 V (Coulomb friction / K) in the direction of motion, or in the direction of the error when the reference is standing still.
- **Saturation:** clips u to ±10 V.
- `damping_ff = 1` means the friction term uses ωd (desired) instead of the measured ω, because the measured velocity is noisy and about 10–20 ms late.

#### `traj.h` / `traj.c`: the reference trajectories
- `traj_t` describes one trajectory: type (quintic, sine, step), its points and durations.
- **Builders** (called by `main.c`):
  - `traj_quintic_seq()`: rest-to-rest quintic polynomial moves, s = t/T, θ = θ0 + Δ(10s³ − 15s⁴ + 6s⁵). Several points make a waypoint sequence.
  - `traj_sine()`: θ = θ0 + A(1 − cos 2πft) for whole cycles, so it starts and ends at rest.
  - `traj_step()`: an open-loop voltage step, used only for system identification.
- **`traj_eval(t)`** (called by `control.c` every period): returns θd, ωd, αd from the exact formulas, so the reference is never differentiated numerically (no noise).
- **`traj_check()`** (the feasibility check, report eq. 4): samples the trajectory every 1 ms, finds the largest |α| and |ω| and tests `J·αmax + b·ωmax + mgl ≤ 0.8·K·u_max` (0.816 N·m). It also rejects any trajectory beyond 130°. A rejected trajectory never reaches the motor.

#### `fsm.h` / `fsm.c`: state and event names
- `fsm.h` lists the five states (`ST_IDLE` … `ST_FAULT`) and every event (`EV_START`, `EV_DONE`, `EV_F_STALL`, …).
- `fsm.c` only holds the text names used in messages and the CSV ("Tracking", "FAULT: stall / over-current …").
- The transition **logic** is in `control.c`; this file is the vocabulary.

#### `hw.h` / `hw.c`: the hardware switch
- `hw.h` is the list of hardware functions everyone uses: `hw_count`, `hw_zero`, `hw_apply(u)`, `hw_off`, `hw_tick`, `hw_encoder_fault`, …
- `hw.c` forwards each call to `pi_…()` (real) or `sim_…()` (simulation), depending on `--sim`.
- This is why the controller code doesn't know or care whether the arm is real.

#### `hw_pi.c`: the real Raspberry Pi hardware
- **Encoder:** the Linux `rotary-encoder` driver (enabled in `/boot/firmware/config.txt`) decodes the A/B signals in interrupts and sends a +1/−1 event per edge to `/dev/input/eventN`. The encoder thread (priority 85) reads these events and adds them to `enc_raw`. Because the kernel counts the edges, no counts are lost even if our program is briefly delayed. If the kernel reports `SYN_DROPPED`, the encoder fault is raised.
- **PWM:** the Pi's hardware PWM on GPIO18 at 1 kHz, controlled through files in `/sys/class/pwm`. duty = |u| / 10 V (12 V supply minus about 2 V lost in the L298N).
- **Direction:** IN1 (GPIO25) and IN2 (GPIO24), written directly to the GPIO registers through `/dev/gpiomem`. `set_dir()` always clears both first, so both are never high together.
- `motor_invert` and `enc_invert` flip signs so that positive voltage gives a positive angle.
- `pi_emergency_off()` turns the motor off using only calls that are safe inside a crash handler.

#### `hw_sim.c`: the simulated arm
- Model: `J·θ̈ + b·θ̇ + mgl·sin θ + Fc·tanh(θ̇/0.05) = K·u + τd`.
- `sim_tick(dt)` integrates it with 4th-order Runge–Kutta at 1 kHz (five small steps per control period).
- `sim_count()` rounds the angle to whole encoder counts (900 per revolution), so the simulation has the same quantization as the real encoder.
- `sim_model_err` makes the simulated J and mgl larger than the controller's model, for robustness tests. `disturb <Nm>` adds a constant disturbance torque.

#### `logger.h` / `logger.c`: logging without slowing the loop
- The control thread must never wait for the disk. So it only copies a record (`logrec_t`: t, θd, θ, ωd, ω, αd, u, count, state, mode, event) into a ring buffer of 16384 slots with `logger_push()`. This takes microseconds and never locks.
- The logger thread wakes every 20 ms, empties the buffer and writes `logs/run_<date>_<time>.csv` (columns: `t_s, state, mode, theta_d_deg, theta_deg, omega_d_deg_s, omega_deg_s, alpha_d_deg_s2, u_V, e_deg, count`).
- It also prints every state change and, after each trajectory, the line `tracking result: RMS error …, max |error| …, peak |u| …`. These are the numbers in the report tables.

#### `rt.h` / `rt.c`: real-time helpers
- `rt_thread()` creates a thread with `SCHED_FIFO` priority (a real-time priority: it runs before any normal program). Without sudo this is not allowed, so it prints a note and uses a normal thread. The experiments ran like that and the worst lateness was still only 0.16 ms.
- `mono_now()` returns the monotonic clock in seconds (it never jumps when the system time changes).

#### `Makefile`
- `make` compiles every `src/*.c` into one program `armctl` with `gcc -O2 -Wall`, linked with `pthread` (threads) and `m` (math).

### Configuration and scripts

- **`arm.conf`:** the identified model (J = 3.16e-3, b = 0.0202, K = 0.102, mgl = 0.045), gains (ωn = 16, ζ = 0.8), u_deadzone = 1.96 V, PWM 1 kHz, 900 counts/rev, pins, fault limits. Comments say where each value came from.
- **`scripts/*.txt`:** lists of the same commands you could type by hand, fed in with `< script.txt`. `#` starts a comment.

  | Script | What it does |
  |---|---|
  | `demo.txt` | 0 → 90° → 0, 1 s each |
  | `e1_step.txt` | open-loop ±3 V and ±4 V steps for identification |
  | `e2_e3_quintic.txt` | 0 → 90° → 0 with `fl`, `flnoff` and `pd` (the comparison) |
  | `e4_e5_sine.txt` | 45° sines from 0.25 Hz to 1.5 Hz (frequency sweep) |
  | `e7_waypoints_fault.txt` | waypoints → Holding → new move → injected fault → reset |
  | `hold_test.txt` | demo, then holds still for 10 s |
  | `left_right.txt`, `right_check.txt` | moves to both sides |
  | `motor_dir.txt` | small step to check the motor direction |
  | `show.txt` | the ~55 s show run that was filmed |

### Python tools (offline, on the laptop or the Pi)

- **`tools/identify.py`:** reads the step-test CSV logs and uses least squares to fit J, b, K and the Coulomb friction Fc so the simulated response matches the measured one. It prints lines to paste into `arm.conf`.
- **`tools/plot_log.py`:** plots any log (reference vs angle, error, voltage, state) and prints RMS/max error per trajectory. `--sim other.csv` overlays a simulation run.
- **`tools/enc_live.py`:** shows the raw encoder count live while you turn the arm by hand (calibration).
- **`report/make_figures.py`:** makes every figure in the report from `report/data/*.csv`.
- **`parts/make_parts.py`:** generates the 3D-printable arm and bracket STLs.

---

## 4. One control period, in words

Each 5 ms the control thread does this:

1. **Wait** for the next tick at an absolute time. Measure how late it woke up.
2. **Measure:** in simulation `hw_tick()` advances the model by 5 ms. `hw_count()` gives the encoder count, and θ = count · 2π/900.
3. **Velocity:** ω = (θ − θ from 2 samples ago)/(10 ms), smoothed by a low-pass filter.
4. **Commands:** take everything `main.c` queued since the last period.
5. **State machine:**
   - **Homing:** motor off. Once |ω| < 1°/s for 0.5 s the encoder is zeroed (first start only). If a trajectory is waiting, go to Tracking.
   - **Tracking:** `traj_eval()` gives θd, ωd, αd and `ctrl_update()` gives u. After the trajectory's end, |e| < 1° for 0.3 s → Holding (or after 1 s anyway).
   - **Holding:** keep the last angle with the same control law; a new trajectory goes back to Tracking.
6. **Faults** (Tracking and Holding only): angle > 130°, error > 15°, encoder events lost, late by > 20 ms, or stall (|u| > 6 V with |ω| < 2°/s for 0.7 s, our substitute for over-current because there is no current sensor). Any fault → Fault state, motor off, until `reset`.
7. **Actuate:** `hw_apply(u)` in Tracking/Holding, else `hw_off()`.
8. **Log and publish:** `logger_push()` the record, and update the status for `main.c`.

---

## 5. Where each number in the report comes from

| Report item | Produced by |
|---|---|
| Identified J, b, K, Fc | `scripts/e1_step.txt` on hardware → `tools/identify.py` |
| RMS / max error tables | the `tracking result:` lines printed by `logger.c` |
| Simulation graphs | `./armctl --sim < scripts/…` → `report/make_figures.py` |
| Hardware graphs | `sudo ./armctl < scripts/…` on the Pi → CSV copied to `report/data/` → `make_figures.py` |
| "Accepted: needs 0.133 N m of 0.816" | `traj_check()` in `traj.c` |
| Worst lateness 0.16 ms, 0 overruns | the `status` command (`control.c` timing) |

---

## 6. Run it yourself

### 6.1 Practise tonight on your laptop (simulation, no Pi needed)

The simulation runs in WSL (Ubuntu inside Windows), which is already installed.

1. Open PowerShell and start Ubuntu:
   ```
   wsl
   ```
2. Go to the project and build:
   ```
   cd "/mnt/c/Users/asus/Desktop/advanced mechatronics project/arm_ctrl"
   make
   ```
3. Run the demo script:
   ```
   ./armctl --sim < scripts/demo.txt
   ```
   You should see `tracking result (fli): RMS error 0.33 deg, max |error| 0.66 deg` and the states Homing → Tracking → Holding → Idle.
4. Now drive it by hand (interactive mode):
   ```
   ./armctl --sim
   ```
   Then type, one per line:
   ```
   help
   start
   quintic 90 1
   status
   sine 45 0.5 3
   wp 1 45 -45 0
   mode pd
   quintic 60 1
   fault
   reset
   quit
   ```
   Things to try: `mode pd` and compare the RMS error with `mode fli`. `disturb 0.05` adds a push. `quintic 140 2` is rejected (beyond 130°) and `quintic 120 0.2` is rejected (needs 1.40 N·m of the 0.816 available). Type these right after `start`, before any other move.
5. Plot a log (needs Python with numpy and matplotlib):
   ```
   python3 tools/plot_log.py logs/run_<date>_<time>.csv
   ```

### 6.2 On the real arm

**Before powering:** the arm hangs straight down, the wiring is as in `arm_ctrl/README.md`, the Pi is on its own USB-C supply, and the 12 V supply is off.

1. **Connect to the Pi.** Turn on the iPhone hotspot (keep the hotspot screen open, Maximize Compatibility on). Connect the laptop to the same hotspot. Then in PowerShell:
   ```
   ssh toasty@172.20.10.4
   ```
   Enter the Pi password. If that address doesn't answer, try `ssh toasty@toasty.local`, or check the hotspot's connected devices for the Pi's address.
2. **Go to the code and build** (the Pi already has the latest code in `~/arm_ctrl`):
   ```
   cd ~/arm_ctrl
   make
   ```
3. **Quick check without the motor:** `./armctl`, then `status` while you turn the arm by hand. `count` should change (900 per turn). `quit`.
4. **Switch the 12 V supply on.** Make sure the arm hangs still.
5. **Run a script:**
   ```
   sudo ./armctl < scripts/demo.txt
   ```
   or interactively:
   ```
   sudo ./armctl
   ```
   then `start`, wait for "homing complete", then `quintic 90 1`, `quintic 0 1`, `quit`.
   (`sudo` gives real-time priority. It also works without `sudo`, as in our experiments.)
6. **Stop safely:** `stop` turns the motor off and keeps the program running; `quit` or Ctrl-C turns it off and exits. If anything looks wrong, switch off the 12 V supply: the gearbox holds the arm where it is.
7. **Copy a log to the laptop** (run this in PowerShell on the laptop, not in the ssh window):
   ```
   scp toasty@172.20.10.4:~/arm_ctrl/logs/run_*.csv .
   ```

### 6.3 If you change the code

Edit the file on the laptop, copy it to the Pi, rebuild:
```
scp arm_ctrl/src/controller.c toasty@172.20.10.4:~/arm_ctrl/src/
ssh toasty@172.20.10.4 "cd ~/arm_ctrl && make"
```
Parameter changes only need `arm.conf` (no `make`).

### 6.4 Troubleshooting

| Problem | Cause and fix |
|---|---|
| `no rotary encoder input device found` | the overlay lines are missing in `/boot/firmware/config.txt` (see `arm_ctrl/README.md` §2) |
| `no /sys/class/pwm/pwmchipN` | same, the PWM overlay |
| `/dev/gpiomem: Permission denied` | run with `sudo` |
| arm doesn't move, `FAULT: stall` | 12 V supply off or a loose motor wire |
| `FAULT: tracking error above limit` | the arm was blocked, or the motor direction is wrong (`motor_invert`) |
| trajectory "rejected by the feasibility check" | too fast or beyond 130°: use a longer time T |
| `note: no real-time priority` | harmless; run with `sudo` to remove it |

---

## 7. Likely evaluation questions

**Why C and not Python?** Predictable timing. The loop must finish every 5 ms. C has no garbage collector or interpreter pauses, and it gives direct access to POSIX real-time threads, `clock_nanosleep` and the GPIO registers.

**What is feedback linearization?** We compute the voltage that cancels the arm's nonlinear dynamics (gravity mgl·sin θ, friction, inertia) using the model, and add a linear PD+I term on the error. The remaining error dynamics are linear: ë + (kd + b/J)ė + kp·e = 0, which we can place where we want with ωn and ζ.

**Why feed-forward αd?** Without it the controller only reacts after an error appears. With it, it applies the needed torque at the same time as the reference accelerates. The `flnoff` runs show the difference.

**Why the integral term?** The model is not perfect (mgl was estimated, the friction varies). The integral removes the remaining steady error. Anti-windup stops it charging during big errors or saturation.

**Why does PD do worse?** PD has no gravity or friction model, so it needs a large error to make the torque that holds the arm up. On hardware it was 4–6 times worse than FL.

**How is velocity measured?** It is not measured. It is estimated from the encoder angle: a difference over two samples, low-pass filtered. One count is 0.4°, so the estimate is quantized (0.70 rad/s per count).

**Why 200 Hz?** Fast enough: the closed loop is at 16 rad/s (≈ 2.5 Hz), far below the 200 Hz sampling, and stability analysis shows the limit with one period of delay is ωn < 95 rad/s. It's also slow enough that the encoder gives a usable velocity and the L298N follows.

**How do you make sure the loop is on time?** Absolute-time sleeps (no drift), a real-time thread priority when run with sudo, no file I/O inside the loop (the lock-free logger), and a deadline fault if a period is more than 20 ms late. Measured worst lateness: 0.16 ms.

**What does the feasibility check do?** Before accepting a trajectory, `traj_check()` computes the worst-case torque J·αmax + b·ωmax + mgl and rejects it if it is more than 80% of what the motor can give at 10 V. So the controller never saturates on a planned move.

**What protects the hardware?** The five faults (angle, tracking error, stall, encoder loss, deadline), plus an injected fault for testing. The motor is powered only in Tracking and Holding. Ctrl-C, `quit` and even a crash turn the motor off. Both IN pins are never high at once.

**Why is there a stall fault instead of over-current?** We have no current sensor. A stalled motor shows high voltage command with no motion, so we detect that instead.

**Why do simulation and hardware differ?** Hardware has extra effects: gearbox backlash and stick-slip friction that changes with position, an estimated (not measured) mgl, and PWM/driver nonlinearity. The simulation still predicted the trends and the state-machine timing (within 0.2 s).

**What does Homing do?** With the motor off, it waits until the arm hangs still (|ω| < 1°/s for 0.5 s) and sets that position as 0°. Angles are measured from hanging straight down.

**How did you get J, b, K?** Open-loop voltage steps (`e1_step.txt`), then a least-squares fit of the model to the measured angle (`identify.py`). The fit error was 1.74° RMS.

---

## 8. Mini glossary

- **Thread:** a part of the program that runs at the same time as the others.
- **Mutex:** a lock; only one thread at a time may hold it, so shared data is never half-written.
- **Ring buffer:** a fixed circular array; one thread writes at the head, another reads at the tail, with no lock.
- **SCHED_FIFO:** a Linux real-time priority; such threads run before all normal programs.
- **PWM:** switching the 12 V on and off fast; the fraction of time on (the duty cycle) sets the average voltage.
- **Quadrature encoder:** two signals A and B, 90° apart; the order of their edges gives the direction. ×4 decoding counts every edge (900 counts per arm revolution here).
- **RK4:** Runge–Kutta 4th order, an accurate way to integrate the model equations in the simulation.
- **Saturation:** the voltage cannot exceed ±10 V; the command is clipped.
