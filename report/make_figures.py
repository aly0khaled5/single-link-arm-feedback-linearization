"""make_figures.py - all report figures and metrics from the logged CSV files.

Run from the report folder:  python make_figures.py
Needs numpy, scipy, matplotlib. Reads data/*.csv, writes figs/*.pdf and data/metrics.txt.
"""
import csv
import os
import sys

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "arm_ctrl", "tools"))
from identify import load_steps, simulate  # noqa: E402

D = os.path.join(HERE, "data")
F = os.path.join(HERE, "figs")
os.makedirs(F, exist_ok=True)

plt.rcParams.update({
    "font.family": "serif", "font.serif": ["Times New Roman", "DejaVu Serif"],
    "mathtext.fontset": "stix", "font.size": 8, "axes.labelsize": 8,
    "legend.fontsize": 6.5, "xtick.labelsize": 7, "ytick.labelsize": 7,
    "lines.linewidth": 1.0, "axes.grid": True, "grid.alpha": 0.3,
    "savefig.bbox": "tight", "savefig.pad_inches": 0.02,
    "pdf.fonttype": 42,
})
COL, FULL = 3.5, 7.16
C = {"fl": "#1f77b4", "flnoff": "#ff7f0e", "pd": "#2ca02c", "fli": "#1f77b4",
     "sim": "#7f7f7f", "hw": "#d62728"}
LAB = {"fl": "FL", "flnoff": "FL, no feed-forward", "pd": "PD", "fli": "FL + integral"}
STATES = ["Idle", "Homing", "Tracking", "Holding", "Fault"]
SCOL = {"Idle": "#e6e6e6", "Homing": "#fde8b0", "Tracking": "#d6e9ff",
        "Holding": "#d4f2d4", "Fault": "#ffc9c9"}
metrics = []


def load(name):
    R = list(csv.DictReader(open(os.path.join(D, name))))
    g = lambda k: np.array([float(r[k]) for r in R])
    return dict(t=g("t_s"), st=[r["state"] for r in R], mode=[r["mode"] for r in R],
                thd=g("theta_d_deg"), th=g("theta_deg"), e=g("e_deg"), u=g("u_V"),
                w=g("omega_deg_s"))


def segments(L):
    """(start, end) indices of each Tracking interval."""
    st = L["st"]
    s = [i for i in range(1, len(st)) if st[i] == "Tracking" and st[i - 1] != "Tracking"]
    e = [i for i in range(1, len(st)) if st[i] != "Tracking" and st[i - 1] == "Tracking"]
    if len(e) < len(s):
        e.append(len(st) - 1)
    return list(zip(s, e))


def stats(L, a, b):
    e = L["e"][a:b]
    return np.sqrt(np.mean(e ** 2)), np.max(np.abs(e)), np.max(np.abs(L["u"][a:b]))


def shade_states(ax, L, label=False, top=None):
    st, t = L["st"], L["t"]
    i = 0
    while i < len(st):
        j = i
        while j < len(st) and st[j] == st[i]:
            j += 1
        ax.axvspan(t[i], t[min(j, len(t) - 1)], color=SCOL[st[i]], lw=0, zorder=0)
        if label and t[min(j, len(t) - 1)] - t[i] > 0.55:
            ax.text(t[i] + 0.06, top, st[i], fontsize=6, va="top")
        i = j


# ---------------------------------------------------------------- E1
def fig_ident():
    data = load_steps(os.path.join(D, "e1_identification.csv"))
    p = (3.162e-3, 0.0202, 0.1021, 0.200)
    fig, ax = plt.subplots(1, 1, figsize=(COL, 1.9))
    res = []
    for k, (t, th, u) in enumerate(data):
        m = simulate(p, t, u, th[0], 0.045)
        res.append(np.degrees(m - th))
        tt = t - t[0]
        ax.plot(tt, np.degrees(th - th[0]), color=f"C{k}", lw=1.2,
                label=f"measured, {u[0]:+.0f} V, {np.sum(u != 0) * 0.005:.1f} s")
        ax.plot(tt, np.degrees(m - th[0]), "--", color=f"C{k}", lw=0.9)
    ax.plot([], [], "k--", lw=0.9, label="identified model")
    ax.set_xlabel("time from step start (s)")
    ax.set_ylabel(r"$\theta-\theta_0$ (deg)")
    ax.legend(ncol=2, loc="lower left", fontsize=6)
    fig.savefig(os.path.join(F, "ident.pdf"))
    rms = np.sqrt(np.mean(np.concatenate(res) ** 2))
    metrics.append(f"E1 identification: {len(data)} steps, fit RMS {rms:.2f} deg")


# ---------------------------------------------------------- E2/E3
def fig_quintic(name, out, title_prefix):
    L = load(name)
    seg = segments(L)[:6]
    fig, ax = plt.subplots(3, 2, figsize=(FULL, 3.2), sharex=True)
    W = 2.25
    for k, (a, b) in enumerate(seg):
        c = k % 2
        m = L["mode"][a + 1]
        sel = (L["t"] >= L["t"][a]) & (L["t"] < L["t"][a] + W)
        tt = L["t"][sel] - L["t"][a]
        if m == "fl":
            ax[0, c].plot(tt, L["thd"][sel], "k--", lw=0.9, label="reference")
        ax[0, c].plot(tt, L["th"][sel], color=C[m], label=LAB[m])
        ax[1, c].plot(tt, L["e"][sel], color=C[m])
        ax[2, c].plot(tt, L["u"][sel], color=C[m])
        r, mx, up = stats(L, a, b)
        fin = abs(L["e"][b - 1])
        metrics.append(f"{title_prefix} quintic {'up' if c == 0 else 'down'} {m}: "
                       f"RMS {r:.2f} max {mx:.2f} peak u {up:.2f} final |e| {fin:.2f}")
    for c, ttl in enumerate([r"$0^\circ \to 90^\circ$ in 1 s", r"$90^\circ \to 0^\circ$ in 1 s"]):
        ax[0, c].set_title(ttl, fontsize=8)
        ax[0, c].set_ylabel(r"$\theta$ (deg)")
        ax[1, c].set_ylabel("error (deg)")
        ax[1, c].axhspan(-2, 2, color="k", alpha=0.06, lw=0)
        ax[2, c].set_ylabel("$u$ (V)")
        ax[2, c].set_xlabel("time from move start (s)")
    ax[0, 0].legend(loc="lower right")
    fig.align_ylabels(ax[:, 0])
    fig.tight_layout(h_pad=0.3)
    fig.savefig(os.path.join(F, out))


# ---------------------------------------------------------- E4/E5
FREQ = [0.25, 0.5, 0.75, 1.0, 1.25, 1.5]


def sine_stats(name, tag):
    L = load(name)
    out = []
    for f, (a, b) in zip(FREQ, segments(L)):
        r, mx, up = stats(L, a, b)
        out.append((r, mx, up))
        metrics.append(f"{tag} sine {f} Hz: RMS {r:.2f} max {mx:.2f} peak u {up:.2f}")
    return L, np.array(out)


def fig_sine(L, out, tag):
    fig, ax = plt.subplots(2, 1, figsize=(FULL, 2.3), sharex=True,
                           gridspec_kw=dict(height_ratios=[1.6, 1]))
    ax[0].plot(L["t"], L["thd"], "k--", lw=0.8, label="reference")
    ax[0].plot(L["t"], L["th"], color=C["fli"], lw=0.9, label=f"{tag}, FL + integral")
    ax[1].plot(L["t"], L["e"], color="#d62728", lw=0.7)
    for f, (a, b) in zip(FREQ, segments(L)):
        for x in ax:
            x.axvline(L["t"][a], color="gray", lw=0.5)
        ax[0].text(L["t"][a] + 0.15, 97, f"{f} Hz", fontsize=6.5)
    ax[0].set_ylim(-8, 106)
    ax[0].set_ylabel(r"$\theta$ (deg)")
    ax[0].legend(loc="lower right", ncol=2)
    ax[1].set_ylabel("error (deg)")
    ax[1].set_xlabel("time (s)")
    fig.align_ylabels(ax)
    fig.tight_layout(h_pad=0.3)
    fig.savefig(os.path.join(F, out))


def fig_freq(S, H):
    fig, ax = plt.subplots(2, 1, figsize=(COL, 2.6), sharex=True)
    ax[0].plot(FREQ, S[:, 0], "o-", color=C["sim"], ms=3, label="simulation, RMS")
    ax[0].plot(FREQ, S[:, 1], "s--", color=C["sim"], ms=3, label="simulation, max")
    ax[0].plot(FREQ, H[:, 0], "o-", color=C["hw"], ms=3, label="hardware, RMS")
    ax[0].plot(FREQ, H[:, 1], "s--", color=C["hw"], ms=3, label="hardware, max")
    ax[0].axhline(2, color="k", lw=0.6, ls=":")
    ax[0].axhline(1, color="k", lw=0.6, ls=":")
    ax[0].set_ylabel("error (deg)")
    ax[0].legend(ncol=2, fontsize=6)
    ax[1].plot(FREQ, S[:, 2], "o-", color=C["sim"], ms=3, label="simulation")
    ax[1].plot(FREQ, H[:, 2], "o-", color=C["hw"], ms=3, label="hardware")
    # planner: J*amax + b*wmax + mgl  (A = 45 deg sinusoid), in volts after /K, plus friction
    f = np.linspace(0.2, 1.6, 50)
    A = np.radians(45)
    need = (3.162e-3 * A * (2 * np.pi * f) ** 2 + 0.0202 * A * 2 * np.pi * f + 0.045) / 0.1021
    ax[1].plot(f, need + 1.96, "k:", lw=0.8, label="model + friction")
    ax[1].axhline(8.0, color="k", lw=0.6, ls="--")
    ax[1].text(0.22, 8.2, "80 % planner limit (8 V)", fontsize=6)
    ax[1].set_ylim(0, 10)
    ax[1].set_ylabel("peak $|u|$ (V)")
    ax[1].set_xlabel("reference frequency (Hz)")
    ax[1].legend(fontsize=6, loc="center left")
    fig.align_ylabels(ax)
    fig.tight_layout(h_pad=0.3)
    fig.savefig(os.path.join(F, "freq.pdf"))


# ---------------------------------------------------------- E7
def fig_fsm(name, out, tag):
    L = load(name)
    fig, ax = plt.subplots(3, 1, figsize=(COL, 3.0), sharex=True,
                           gridspec_kw=dict(height_ratios=[1.6, 0.8, 1]))
    shade_states(ax[0], L)
    for x in ax[1:]:
        shade_states(x, L)
    flt = np.array([s not in ("Tracking", "Holding") for s in L["st"]])
    thd = L["thd"].copy()
    thd[flt] = np.nan       # the reference is meaningless while the motor is off
    ax[0].plot(L["t"], thd, "k--", lw=0.8, label="reference")
    ax[0].plot(L["t"], L["th"], color=C["fli"], lw=1.1, label=r"$\theta$")
    ax[0].set_ylim(-8, 135)
    ax[0].set_ylabel(r"$\theta$ (deg)")
    from matplotlib.patches import Patch
    h = [Patch(facecolor=SCOL[k], edgecolor="0.6", lw=0.4, label=k) for k in STATES]
    ax[0].legend(loc="center right")
    fig.legend(handles=h, ncol=5, loc="upper center", bbox_to_anchor=(0.55, 1.0),
               fontsize=6, frameon=False, handlelength=1.2, columnspacing=0.8)
    e = L["e"].copy()
    e[flt] = np.nan
    ax[1].plot(L["t"], e, color="#d62728", lw=0.8)
    ax[1].set_ylabel("error (deg)")
    ax[2].plot(L["t"], L["u"], color="#2ca02c", lw=0.8)
    ax[2].set_ylabel("$u$ (V)")
    ax[2].set_xlabel("time (s)")
    fig.align_ylabels(ax)
    fig.tight_layout(h_pad=0.3, rect=(0, 0, 1, 0.95))
    fig.savefig(os.path.join(F, out))
    for k, (a, b) in enumerate(segments(L)):
        r, mx, up = stats(L, a, b)
        metrics.append(f"{tag} E7 segment {k}: t={L['t'][a]:.2f}-{L['t'][b]:.2f} "
                       f"RMS {r:.2f} max {mx:.2f} peak u {up:.2f}")
    tr = [s in ("Tracking", "Holding") for s in L["st"]]
    trans = [(L["t"][i], L["st"][i - 1], L["st"][i]) for i in range(1, len(L["st"]))
             if L["st"][i] != L["st"][i - 1]]
    metrics.append(f"{tag} E7 transitions: " + "; ".join(f"{t:.2f}s {a}->{b}" for t, a, b in trans))


# --------------------------------------------- measured vs simulated
def fig_overlay():
    S, H = load("sim_e2_e3_quintic.csv"), load("hw_e2_e3_quintic.csv")
    Ss, Hs = load("sim_e4_e5_sine.csv"), load("hw_e4_e5_sine.csv")
    fig, ax = plt.subplots(2, 2, figsize=(COL, 2.6), sharex="col",
                           gridspec_kw=dict(height_ratios=[1.4, 1]))
    for L, col, lab in ((S, C["sim"], "simulation"), (H, C["hw"], "hardware")):
        a, b = segments(L)[0]
        sel = (L["t"] >= L["t"][a]) & (L["t"] < L["t"][a] + 1.6)
        tt = L["t"][sel] - L["t"][a]
        if lab == "simulation":
            ax[0, 0].plot(tt, L["thd"][sel], "k--", lw=0.8, label="reference")
        ax[0, 0].plot(tt, L["th"][sel], color=col, label=lab)
        ax[1, 0].plot(tt, L["e"][sel], color=col)
    for L, col in ((Ss, C["sim"]), (Hs, C["hw"])):
        a, b = segments(L)[3]          # 1 Hz
        sel = (L["t"] >= L["t"][a] + 2) & (L["t"] < L["t"][a] + 4)
        tt = L["t"][sel] - L["t"][a] - 2
        if col == C["sim"]:
            ax[0, 1].plot(tt, L["thd"][sel], "k--", lw=0.8)
        ax[0, 1].plot(tt, L["th"][sel], color=col)
        ax[1, 1].plot(tt, L["e"][sel], color=col)
    ax[0, 0].set_title(r"quintic $0\to90^\circ$, FL", fontsize=7.5)
    ax[0, 1].set_title("1 Hz sine, FL + integral", fontsize=7.5)
    ax[0, 0].set_ylabel(r"$\theta$ (deg)")
    ax[1, 0].set_ylabel("error (deg)")
    for x in ax[1]:
        x.set_xlabel("time (s)")
    ax[0, 0].legend(fontsize=6, loc="lower right")
    fig.align_ylabels(ax[:, 0])
    fig.tight_layout(h_pad=0.3, w_pad=0.6)
    fig.savefig(os.path.join(F, "sim_vs_hw.pdf"))


def misc_metrics():
    L = load("hold_test_hw.csv")
    hold = [i for i, s in enumerate(L["st"]) if s == "Holding"]
    if hold:
        e = L["e"][hold]
        u = L["u"][hold]
        metrics.append(f"hold test: {L['t'][hold[-1]] - L['t'][hold[0]]:.1f} s in Holding, "
                       f"max |e| {np.max(np.abs(e)):.2f}, mean |u| {np.mean(np.abs(u)):.2f}, "
                       f"final |u| {abs(u[-1]):.2f}")
    L = load("show_hw.csv")
    sg = segments(L)
    mx = [stats(L, a, b)[1] for a, b in sg]
    up = max(stats(L, a, b)[2] for a, b in sg)
    flt = any(s == "Fault" for s in L["st"])
    metrics.append(f"show run: {L['t'][-1]:.1f} s, {len(sg)} trajectories, max |e| range "
                   f"{min(mx):.2f}-{max(mx):.2f}, peak u {up:.2f}, fault={flt}")
    L = load("demo_first_hw.csv")
    for a, b in segments(L):
        r, m_, up = stats(L, a, b)
        metrics.append(f"first demo segment: RMS {r:.2f} max {m_:.2f} peak u {up:.2f}")


if __name__ == "__main__":
    fig_ident()
    fig_quintic("sim_e2_e3_quintic.csv", "sim_quintic.pdf", "SIM")
    fig_quintic("hw_e2_e3_quintic.csv", "hw_quintic.pdf", "HW")
    Ls, S = sine_stats("sim_e4_e5_sine.csv", "SIM")
    Lh, H = sine_stats("hw_e4_e5_sine.csv", "HW")
    fig_sine(Ls, "sim_sine.pdf", "simulation")
    fig_sine(Lh, "hw_sine.pdf", "hardware")
    fig_freq(S, H)
    fig_fsm("sim_e7_return.csv", "sim_fsm.pdf", "SIM")
    fig_fsm("hw_e7_waypoints_fault.csv", "hw_fsm.pdf", "HW")
    fig_overlay()
    misc_metrics()
    open(os.path.join(D, "metrics.txt"), "w").write("\n".join(metrics) + "\n")
    print("\n".join(metrics))
