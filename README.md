# Trajectory Tracking of a Single-Link Arm (Actuated Pendulum) with Feedback Linearization on a Raspberry Pi 4

MCTR903 Advanced Mechatronics Engineering, GUC, Winter 2026, Team 23.

A GA25-370 gear motor swings a 3D-printed arm along smooth reference trajectories. Everything runs on a Raspberry Pi 4 in C: a 200 Hz computed-torque (feedback-linearization) controller with friction compensation and integral action, a five-state supervisor (Idle, Homing, Tracking, Holding, Fault), kernel encoder decoding, and hardware PWM to an L298N.

**Start here:** [`report/Team23_Final_Report.pdf`](report/Team23_Final_Report.pdf), the final IEEE-format report (model, control law, state machine, simulation and hardware results).

## Folders

| Folder | Contents |
|---|---|
| [`arm_ctrl/`](arm_ctrl) | The C controller that runs on the Pi. Its [README](arm_ctrl/README.md) covers wiring, Pi setup, build, calibration and the experiment scripts. |
| [`arm_ctrl/src/`](arm_ctrl/src) | `controller.c` control law, `control.c` 200 Hz loop + state machine, `traj.c` trajectories + feasibility check, `hw_pi.c` Pi hardware, `hw_sim.c` simulated plant |
| [`arm_ctrl/scripts/`](arm_ctrl/scripts) | Command scripts for every experiment (same scripts for hardware and `--sim`) |
| [`arm_ctrl/tools/`](arm_ctrl/tools) | `identify.py` (fits J, b, K, friction from step logs), `plot_log.py`, `enc_live.py` |
| [`report/`](report) | Final report PDF + LaTeX source, figures, all logs used in it (`data/hw_*.csv` hardware, `data/sim_*.csv` simulation) and `make_figures.py` |
| [`results/`](results) | Hardware logs and quick plots from the test sessions (`e2_e3_hw.csv` is an early run before the PD/settle fixes; `e2_e3_hw_v2.csv` is the one in the report) |
| [`parts/`](parts) | 3D-printable arm and motor bracket (STL) and the Python script that generates them |

## Quick start

On the Pi:

```
cd arm_ctrl
make
./armctl --sim < scripts/demo.txt        # simulation, no hardware needed
sudo ./armctl < scripts/demo.txt         # on the real arm (hang it straight down first)
```

Any Linux machine (or WSL) can build and run the `--sim` mode to study the controller without hardware.
