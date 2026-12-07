"""Phase-2 figure and table: grip-aware envelope (none / react / probe) on the low-grip patch scenarios.

    python plot_envelope.py        -> results/final/fig9_grip_envelope.png + results/final/tables_friction.md
    python plot_envelope.py -c stanley -s wet_corner_long wet_corner_push ice_corner_long
"""
import argparse
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

import config as C

# categorical slots 1-3 of the validated palette (CVD-safe); line style is the secondary encoding
MODES = [("probe", "Probing envelope", "#257de0", "-"),
         ("react", "Reactive envelope", "#f47230", "--"),
         ("none", "No envelope", "#00b894", ":")]
TRUTH, PATCH, INK, INK2, GRID = "#7a7a7a", "#e6eef7", "#191919", "#666666", "#eeeeee"
OFF_ROAD = 5.0          # |e_y| at which a run counts as off the road


def label(ctrl, mode):
    return ctrl if mode == "none" else f"{ctrl}_{mode}"


def patch_span(d):
    ins = d.in_patch.values > 0
    if not ins.any():
        return None
    i = np.flatnonzero(ins)
    return d.s.values[i[0]], d.s.values[i[-1]]


def style(ax):
    ax.grid(color=GRID, lw=0.8); ax.set_axisbelow(True)
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)


def write_table(ctrl, scen):
    f = os.path.join(C.RESULTS_DIR, "summary.csv")
    if not os.path.exists(f):
        return
    df = pd.read_csv(f)
    rows = ["| Scenario | Envelope | Result | RMS / max e_y [m] | Detected [m into patch] | "
            "Speed at detection [km/h] | Grip estimate after [g] | Lowest response ratio |",
            "| --- | --- | --- | --- | --- | --- | --- | --- |"]
    num = lambda r, k, fmt: (fmt.format(r[k]) if k in r and pd.notna(r[k]) else "–")
    for sc in scen:
        for mode, name, *_ in MODES:
            m = df[(df.scenario == sc) & (df.controller == label(ctrl, mode))]
            if m.empty:
                continue
            r = m.iloc[-1]
            rows.append(f"| {sc} | {name} | {r.status.replace('_', ' ')} | {r.rms_ey:.2f} / {r.max_ey:.2f} | "
                        f"{num(r, 'patch_detect_m_in', '{:.0f}')} | {num(r, 'patch_v_detect_kmh', '{:.0f}')} | "
                        f"{num(r, 'patch_mu_hat_after', '{:.2f}')} | {num(r, 'patch_ratio_min', '{:.2f}')} |")
    dry = df[df.scenario.isin(["nominal", "dry_push"]) & df.controller.isin([ctrl, label(ctrl, "probe")])]
    if not dry.empty:
        rows += ["", "Cost on dry road (no patch):", "",
                 "| Scenario | Envelope | RMS / max e_y [m] |", "| --- | --- | --- |"]
        for _, r in dry.sort_values(["scenario", "controller"]).iterrows():
            name = "Probing envelope" if r.controller.endswith("_probe") else "No envelope"
            rows.append(f"| {r.scenario} | {name} | {r.rms_ey:.3f} / {r.max_ey:.2f} |")
    out = os.path.join(C.RESULTS_DIR, "final", "tables_friction.md")
    with open(out, "w") as fh:
        fh.write("\n".join(rows) + "\n")
    print(f"-> {out}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-c", "--controller", default="stanley")
    ap.add_argument("-s", "--scenarios", nargs="+",
                    default=["wet_corner_long", "wet_corner_push", "ice_corner_long"])
    args = ap.parse_args()
    ctrl = args.controller
    path_of = lambda sc, mode: os.path.join(C.RESULTS_DIR, sc, f"{label(ctrl, mode)}.csv")
    scen = [s for s in args.scenarios if any(os.path.exists(path_of(s, m[0])) for m in MODES)]
    if not scen:
        raise SystemExit("no logs found: run run_experiments.py with --envelope none/react/probe first")
    os.makedirs(os.path.join(C.RESULTS_DIR, "final"), exist_ok=True)

    plt.rcParams.update({"font.size": 10, "axes.edgecolor": "#bbbbbb", "axes.labelcolor": INK2,
                         "xtick.color": INK2, "ytick.color": INK2})
    fig, axes = plt.subplots(3, len(scen), figsize=(5.6 * len(scen), 8.8), sharex="col",
                             gridspec_kw={"height_ratios": [1.1, 1, 1]}, squeeze=False)
    for j, sc in enumerate(scen):
        spd, grip, err = axes[:, j]
        span, truth_drawn = None, False
        for mode, name, col, ls in MODES:
            f = path_of(sc, mode)
            if not os.path.exists(f):
                continue
            d = pd.read_csv(f)
            span = span or patch_span(d)
            s = d.s.values
            spd.plot(s, d.v * 3.6, color=col, ls=ls, lw=2, label=name)
            if mode == "probe" and "v_cap" in d:
                cap = np.where(d.v_cap.values < 60, d.v_cap.values * 3.6, np.nan)
                spd.plot(s, cap, color=col, lw=0.9, alpha=0.5, label="probing speed cap")
            if not truth_drawn and "mu_true" in d:
                grip.step(s, np.where(d.in_patch.values > 0, d.mu_true, np.nan), where="post",
                          color=TRUTH, lw=2, ls="--", label="true grip on patch")
                truth_drawn = True
            grip.plot(s, d.mu_hat, color=col, ls=ls, lw=2, label=name)
            lost = d.fe_ident.values > 0
            if lost.any():
                i0 = int(np.argmax(lost))
                for ax, y in ((spd, d.v.values[i0] * 3.6), (grip, d.mu_hat.values[i0])):
                    ax.plot(s[i0], y, "o", ms=7, color=col, mec="white", mew=1.5, zorder=5)
            err.plot(s, d.e_y, color=col, ls=ls, lw=1.8, label=name)
            if np.abs(d.e_y.values[-1]) >= OFF_ROAD - 0.3:
                err.plot(s[-1], d.e_y.values[-1], "x", ms=9, mew=2.2, color=col, zorder=5)
        if span:
            for ax in (spd, grip, err):
                ax.axvspan(*span, color=PATCH, zorder=0, lw=0)
            for ax in axes[:, j]:
                ax.set_xlim(max(0.0, span[0] - 90), span[1] + 15)
        spd.set_title(sc, color=INK, loc="left", fontsize=12)
        spd.set_ylabel("speed [km/h]")
        vmax = max((l.get_ydata().astype(float)[np.isfinite(l.get_ydata().astype(float))].max()
                    for l in spd.get_lines() if l.get_label() in [m[1] for m in MODES]), default=60)
        spd.set_ylim(0, 1.35 * vmax)     # the cap is unbounded on straights; keep the axis on speeds
        grip.set_ylabel("grip estimate [g]")
        grip.set_ylim(0, 2.45)
        err.axhline(0, color="#bbbbbb", lw=0.8)
        for y in (OFF_ROAD, -OFF_ROAD):
            err.axhline(y, color="#cccccc", lw=0.8, ls=(0, (4, 3)))
        err.set_ylabel("cross-track error e_y [m]")
        err.set_xlabel("distance along route s [m]  (shaded: low-grip patch)")
        for ax in (spd, grip, err):
            style(ax)
        if j == 0:
            spd.legend(loc="upper left", fontsize=8, frameon=False)
            grip.legend(loc="lower left", fontsize=8, frameon=False)
            spd.text(0.99, 0.97, "dot: grip loss detected", transform=spd.transAxes, ha="right",
                     va="top", color=INK2, fontsize=8)
            err.text(0.01, 0.03, "×: left the road (|e_y| ≥ 5 m)", transform=err.transAxes,
                     va="bottom", color=INK2, fontsize=8)
    fig.suptitle("Probing finds low grip earlier, but grip found mid-corner comes too late to stop the slide",
                 color=INK, fontsize=12, x=0.01, ha="left")
    fig.tight_layout()
    out = os.path.join(C.RESULTS_DIR, "final", "fig9_grip_envelope.png")
    fig.savefig(out, dpi=150)
    print(f"-> {out}")
    write_table(ctrl, scen)


if __name__ == "__main__":
    main()
