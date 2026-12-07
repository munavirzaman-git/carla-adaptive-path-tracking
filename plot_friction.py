"""Friction-estimation figure from the CARLA logs.

    python plot_friction.py                          -> results/final/fig8_friction_estimation.png
    python plot_friction.py -c stanley mpc_cal -s ice_corner wet_corner_push
"""
import argparse
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

import config as C

COLORS = ["#2F6DB5", "#D9711C"]                  # validated pair (CVD-safe, >= 3:1 contrast)
TRUTH, PATCH, INK, INK2 = "#7a7a7a", "#e6eef7", "#191919", "#666666"
NAME = {"stanley": "Stanley", "mpc_cal": "MPC", "ampc_ratio": "Adaptive MPC",
        "adaptive_mrac_rob": "MRAC-R", "pure_pursuit": "Pure Pursuit"}


def shade_patch(ax, d):
    ins = d.in_patch.values > 0
    if ins.any():
        edges = np.flatnonzero(np.diff(np.r_[0, ins.astype(int), 0]))
        for a, b in zip(edges[::2], edges[1::2]):
            ax.axvspan(d.s.values[a], d.s.values[b - 1], color=PATCH, zorder=0, lw=0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-c", "--controllers", nargs="+", default=["stanley", "ampc_ratio"])
    ap.add_argument("-s", "--scenarios", nargs="+", default=["ice_corner", "wet_corner_push"])
    args = ap.parse_args()
    ctrls = args.controllers[:2]                  # two series keep the figure readable
    scen = [s for s in args.scenarios if any(os.path.exists(f"{C.RESULTS_DIR}/{s}/{c}.csv") for c in ctrls)]
    if not scen:
        raise SystemExit("no logs found: run run_experiments.py on the friction scenarios first")

    plt.rcParams.update({"font.size": 10, "axes.edgecolor": "#bbbbbb", "axes.labelcolor": INK2,
                         "xtick.color": INK2, "ytick.color": INK2})
    fig, axes = plt.subplots(3, len(scen), figsize=(6.5 * len(scen), 8.6), sharex="col",
                             gridspec_kw={"height_ratios": [1, 1.1, 0.9]}, squeeze=False)
    for j, sc in enumerate(scen):
        rat, top, bot = axes[0, j], axes[1, j], axes[2, j]
        truth_drawn = False
        for k, c in enumerate(ctrls):
            f = f"{C.RESULTS_DIR}/{sc}/{c}.csv"
            if not os.path.exists(f):
                continue
            d = pd.read_csv(f)
            if k == 0:
                for ax in (rat, top, bot):
                    shade_patch(ax, d)
            if "grip_ratio" in d and d.grip_ratio.notna().any():
                rat.plot(d.s, d.grip_ratio, color=COLORS[k], lw=2, label=NAME.get(c, c))
                lost = d.fe_ident.values > 0
                if lost.any():
                    i0 = int(np.argmax(lost))
                    rat.plot(d.s.values[i0], d.grip_ratio.values[i0], "o", ms=7, color=COLORS[k],
                             mec="white", mew=1.5)
            if not truth_drawn and "mu_true" in d:
                inside = d.in_patch.values > 0
                top.step(d.s, np.where(inside, d.mu_true, np.nan), where="post", color=TRUTH, lw=2,
                         ls="--", label="skid-pad grip on patch")
                truth_drawn = True
            top.plot(d.s, d.mu_hat, color=COLORS[k], lw=2, label=rf"$\hat{{\mu}}$, {NAME.get(c, c)} run")
            top.plot(d.s, d.mu_used, color=COLORS[k], lw=1, alpha=0.45)
            bot.plot(d.s, d.e_y, color=COLORS[k], lw=1.6, label=NAME.get(c, c))
        rat.axhline(1.0, color="#bbbbbb", lw=0.8)
        rat.set_ylim(0, 1.3)
        rat.set_ylabel("response ratio\n(1 = dry road)")
        rat.set_title(sc, color=INK, loc="left", fontsize=12)
        rat.text(0.01, 0.04, "dot: grip loss detected", transform=rat.transAxes, color=INK2, fontsize=8)
        top.set_ylim(0, 2.45)
        top.set_ylabel("grip [g]")
        top.text(0.01, 0.04, "thin lines: grip in use", transform=top.transAxes, color=INK2, fontsize=8)
        bot.axhline(0, color="#bbbbbb", lw=0.8)
        bot.set_ylabel("cross-track error e_y [m]")
        bot.set_xlabel("distance along route s [m]  (shaded: low-grip patch)")
        for ax in (rat, top, bot):
            ax.grid(color="#eeeeee", lw=0.8); ax.set_axisbelow(True)
            for sp in ("top", "right"):
                ax.spines[sp].set_visible(False)
        rat.legend(loc="lower left", bbox_to_anchor=(0.0, 0.12), fontsize=8, frameon=False)
        top.legend(loc="upper left", bbox_to_anchor=(0.0, 0.9), fontsize=8, frameon=False)
        bot.legend(loc="upper left", fontsize=8, frameon=False)
    fig.suptitle("Grip loss shows up as a collapsed steering response; the estimate drops to the grip actually achieved",
                 color=INK, fontsize=12, x=0.01, ha="left")
    fig.tight_layout()
    os.makedirs(f"{C.RESULTS_DIR}/final", exist_ok=True)
    out = f"{C.RESULTS_DIR}/final/fig8_friction_estimation.png"
    fig.savefig(out, dpi=150)
    print(f"-> {out}")


if __name__ == "__main__":
    main()
