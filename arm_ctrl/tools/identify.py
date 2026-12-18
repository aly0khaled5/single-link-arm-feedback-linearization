"""
identify.py - estimate J, b, K and Coulomb friction Fc from open-loop step logs
(experiment E1), with mgl from the measured arm (m * 9.81 * l).

Model:  J th'' + b th' + mgl sin(th) + Fc tanh(th'/0.05) = K u

    python identify.py --mgl 0.045 logs/run_A.csv logs/run_B.csv

Use two or more steps of different size (several may be in one log, e.g.
scripts/e1_step.txt) so J, b and K can be separated. Prints lines to paste into arm.conf and saves
identify.png with measured vs. fitted responses.
Needs: pip install numpy scipy matplotlib
"""
import argparse
import csv

import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import least_squares


def load_steps(path, tail=0.3):
    """Every open-loop step in a log, each with `tail` s of the motor-off coast after it."""
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    segs, i = [], 0
    while i < len(rows):
        if rows[i]["mode"] == "open-loop" and rows[i]["state"] == "Tracking":
            j = i
            while j < len(rows) and rows[j]["mode"] == "open-loop" and rows[j]["state"] == "Tracking":
                j += 1
            t_end = float(rows[j - 1]["t_s"])
            while j < len(rows) and float(rows[j]["t_s"]) <= t_end + tail and rows[j]["state"] != "Tracking":
                j += 1
            seg = rows[i:j]
            t = np.array([float(r["t_s"]) for r in seg])
            th = np.radians([float(r["theta_deg"]) for r in seg])
            u = np.array([float(r["u_V"]) for r in seg])
            segs.append((t - t[0], th, u))
            i = j
        else:
            i += 1
    if not segs:
        raise SystemExit(f"{path}: no open-loop step found (run scripts/e1_step.txt)")
    return segs


def simulate(p, t, u, th0, mgl):
    J, b, K, Fc = p
    th, w = th0, 0.0
    out = np.empty_like(t)
    out[0] = th
    for i in range(1, len(t)):
        dt = t[i] - t[i - 1]
        n = max(1, int(np.ceil(dt / 1e-3)))
        h = dt / n
        ui = u[i - 1]
        f = lambda x, v: (K * ui - b * v - mgl * np.sin(x) - Fc * np.tanh(v / 0.05)) / J
        for _ in range(n):
            k1x, k1v = w, f(th, w)
            k2x, k2v = w + h / 2 * k1v, f(th + h / 2 * k1x, w + h / 2 * k1v)
            k3x, k3v = w + h / 2 * k2v, f(th + h / 2 * k2x, w + h / 2 * k2v)
            k4x, k4v = w + h * k3v, f(th + h * k3x, w + h * k3v)
            th += h / 6 * (k1x + 2 * k2x + 2 * k3x + k4x)
            w += h / 6 * (k1v + 2 * k2v + 2 * k3v + k4v)
        out[i] = th
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="+")
    ap.add_argument("--mgl", type=float, required=True, help="m * 9.81 * l of the arm [N m]")
    a = ap.parse_args()
    data = [seg for p in a.logs for seg in load_steps(p)]
    print(f"{len(data)} open-loop steps from {len(a.logs)} log(s)")

    def resid(q):
        p = np.exp(q)
        return np.concatenate([simulate(p, t, u, th[0], a.mgl) - th for t, th, u in data])

    p0 = np.array([7e-4, 0.026, 0.03, 0.005])
    r = least_squares(resid, np.log(p0), x_scale=1.0)
    J, b, K, Fc = np.exp(r.x)
    rms = np.degrees(np.sqrt(np.mean(r.fun ** 2)))
    print(f"fit RMS error {rms:.2f} deg\n\n# paste into arm.conf")
    print(f"J   = {J:.4g}\nb   = {b:.4g}\nK   = {K:.4g}\nmgl = {a.mgl:.4g}")
    print(f"u_deadzone = {Fc / K:.3g}   # = Fc/K, Coulomb friction {Fc:.3g} N m")

    fig, ax = plt.subplots(figsize=(8, 4.5))
    for t, th, u in data:
        ax.plot(t, np.degrees(th), lw=1.5, label=f"measured, u={u[0]:+.2f} V")
        ax.plot(t, np.degrees(simulate((J, b, K, Fc), t, u, th[0], a.mgl)), "--", lw=1.2, label="model")
    ax.set_xlabel("t (s)")
    ax.set_ylabel("angle (deg)")
    ax.grid(alpha=.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig("identify.png", dpi=130)
    print("\nsaved identify.png")


if __name__ == "__main__":
    main()
