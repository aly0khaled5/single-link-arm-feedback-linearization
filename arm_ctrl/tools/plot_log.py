"""
plot_log.py - plot a run log (reference vs. angle, error, command, state) and
print the tracking metrics of every Tracking period.

    python plot_log.py logs/run_20261215_173011.csv [--t0 2 --t1 8] [--sim other.csv]

Saves <log>.png next to the log. --sim overlays a second log (e.g. a
simulation run of the same script) for the measured-vs-simulated figure.
Needs: pip install numpy matplotlib
"""
import argparse
import csv

import matplotlib.pyplot as plt
import numpy as np

STATES = ["Idle", "Homing", "Tracking", "Holding", "Fault"]


def load(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    d = {k: np.array([float(r[k]) for r in rows]) for k in
         ["t_s", "theta_d_deg", "theta_deg", "omega_deg_s", "u_V", "e_deg"]}
    d["state"] = [r["state"] for r in rows]
    d["mode"] = [r["mode"] for r in rows]
    d["state_i"] = np.array([STATES.index(s) for s in d["state"]])
    return d


def metrics(d):
    trk = d["state_i"] == STATES.index("Tracking")
    edges = np.flatnonzero(np.diff(np.r_[0, trk.astype(int), 0]))
    for a, b in zip(edges[::2], edges[1::2]):
        e = d["e_deg"][a:b]
        mode = d["mode"][a]
        if mode == "open-loop":
            print(f"t={d['t_s'][a]:7.2f}-{d['t_s'][b-1]:7.2f} s  open-loop step "
                  f"u={d['u_V'][a]:.2f} V, final angle {d['theta_deg'][b-1]:.2f} deg")
            continue
        print(f"t={d['t_s'][a]:7.2f}-{d['t_s'][b-1]:7.2f} s  {mode:7s} RMS {np.sqrt(np.mean(e**2)):.3f} deg"
              f"  max|e| {np.max(np.abs(e)):.3f} deg  peak|u| {np.max(np.abs(d['u_V'][a:b])):.2f} V")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--t0", type=float, default=None)
    ap.add_argument("--t1", type=float, default=None)
    ap.add_argument("--sim", help="second log to overlay (e.g. simulation)")
    a = ap.parse_args()

    d = load(a.log)
    metrics(d)
    t = d["t_s"]
    m = np.ones_like(t, bool)
    if a.t0 is not None: m &= t >= a.t0
    if a.t1 is not None: m &= t <= a.t1

    fig, ax = plt.subplots(4, 1, figsize=(9, 9), sharex=True,
                           gridspec_kw={"height_ratios": [3, 2, 2, 1]})
    ax[0].plot(t[m], d["theta_d_deg"][m], "k--", lw=1.2, label=r"reference $\theta_d$")
    ax[0].plot(t[m], d["theta_deg"][m], lw=1.4, label=r"measured $\theta$")
    ax[1].plot(t[m], d["e_deg"][m], lw=1.2, label="measured")
    ax[2].plot(t[m], d["u_V"][m], lw=1.0, label="measured")
    if a.sim:
        s = load(a.sim)
        ms = np.ones_like(s["t_s"], bool)
        if a.t0 is not None: ms &= s["t_s"] >= a.t0
        if a.t1 is not None: ms &= s["t_s"] <= a.t1
        ax[0].plot(s["t_s"][ms], s["theta_deg"][ms], lw=1.2, alpha=.8, label=r"simulated $\theta$")
        ax[1].plot(s["t_s"][ms], s["e_deg"][ms], lw=1.0, alpha=.8, label="simulated")
        ax[2].plot(s["t_s"][ms], s["u_V"][ms], lw=1.0, alpha=.8, label="simulated")
    ax[1].axhspan(-2, 2, color="0.9", zorder=0)
    ax[3].step(t[m], d["state_i"][m], where="post", lw=1.2)
    ax[3].set_yticks(range(len(STATES)), STATES, fontsize=8)
    ax[0].set_ylabel("angle (deg)")
    ax[1].set_ylabel("error (deg)")
    ax[2].set_ylabel("u (V)")
    ax[3].set_xlabel("t (s)")
    for x in ax[:3]:
        x.grid(alpha=.3)
        x.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    out = a.log.rsplit(".", 1)[0] + ".png"
    fig.savefig(out, dpi=130)
    print("saved", out)


if __name__ == "__main__":
    main()
