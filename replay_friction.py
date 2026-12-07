"""Replay the GripMonitor over logged CARLA runs (no CARLA needed) to tune and validate it.

Needs results/tyre_map.json (python calibrate_tyre_map.py) and runs logged with wheel_deg.

    python replay_friction.py                      # sweep the detection threshold
    python replay_friction.py --rho-th 0.6         # one setting, per-run detail
"""
import argparse
import glob
import math
import os

import numpy as np
import pandas as pd

import config as C
from friction_estimator import G, GripMonitor

MAP = os.path.join(C.RESULTS_DIR, "tyre_map.json")


def replay(d, rho_th, t_persist):
    gm = GripMonitor.from_file(MAP, rho_th=rho_th, t_persist=t_persist)
    out = [gm.update(v, delta_act=math.radians(w), dt=C.DT, a_filtered=mu * G)
           for v, w, mu in zip(d.v.values, d.wheel_deg.values, d.mu_used.values)]
    return pd.DataFrame(out)


def runs():
    for f in sorted(glob.glob(os.path.join(C.RESULTS_DIR, "*", "*.csv"))):
        sc, ctrl = f.split(os.sep)[-2], os.path.basename(f)[:-4]
        if sc in ("final", "plots"):
            continue
        d = pd.read_csv(f)
        if "wheel_deg" in d and d.wheel_deg.notna().all() and len(d) > 40:
            yield sc, ctrl, d


def evaluate(d, r):
    ins = d.in_patch.values > 0 if "in_patch" in d else np.zeros(len(d), bool)
    if not ins.any():
        return dict(kind="dry", false_pct=100 * r.loss.mean())
    first_in = int(np.argmax(ins))
    first_exc = np.flatnonzero(ins & (r.excited.values > 0))
    res = dict(kind="patch", false_pct=100 * r.loss.values[:first_in].mean() if first_in else 0.0,
               mu_true=d.mu_true.values[ins][0], ratio_min=r.grip_ratio.values[ins].min())
    hit = np.flatnonzero(ins & (r.loss.values > 0))
    if len(first_exc) and len(hit):
        t0 = d.t.values[first_exc[0]]
        res["detect_s"] = d.t.values[hit[0]] - t0                      # from first turn-in on the patch
        res["mu_hat"] = r.mu_hat.values[min(hit[0] + 20, len(d) - 1)]  # 1 s after detection
        res["margin_s"] = d.t.values[-1] - d.t.values[hit[0]]          # time left before the run ended
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rho-th", type=float, nargs="+", default=[0.45, 0.5, 0.55, 0.6, 0.65, 0.7])
    ap.add_argument("--persist", type=float, default=0.25)
    args = ap.parse_args()
    if not os.path.exists(MAP):
        raise SystemExit("run calibrate_tyre_map.py first")
    data = list(runs())
    print(f"{len(data)} logged runs with wheel angle "
          f"({sum('in_patch' in d and (d.in_patch > 0).any() for _, _, d in data)} with a low-grip patch)\n")

    print("threshold | dry: false alarm [% time]  mean / worst | patch: detected  delay from turn-in [s]  "
          "time left [s]  false alarm before patch")
    for th in args.rho_th:
        ev = [(sc, ctrl, evaluate(d, replay(d, th, args.persist))) for sc, ctrl, d in data]
        dry = [e["false_pct"] for _, _, e in ev if e["kind"] == "dry"]
        pat = [e for _, _, e in ev if e["kind"] == "patch"]
        det = [e for e in pat if "detect_s" in e]
        line = f"  {th:5.2f}   |  {np.mean(dry):6.2f} / {np.max(dry):6.2f}" if dry else f"  {th:5.2f}   |   (no dry runs)"
        line += f"            | {len(det)}/{len(pat)}"
        if det:
            line += (f"       {np.mean([e['detect_s'] for e in det]):.2f} (max {np.max([e['detect_s'] for e in det]):.2f})"
                     f"          {np.mean([e['margin_s'] for e in det]):.2f}")
        line += f"          {np.max([e['false_pct'] for e in pat]) if pat else 0:.1f} %"
        print(line)

    if len(args.rho_th) == 1:
        th = args.rho_th[0]
        print(f"\nper run at rho_th = {th}:")
        for sc, ctrl, d in data:
            e = evaluate(d, replay(d, th, args.persist))
            s = f"  {sc:18s} {ctrl:24s} false alarm {e['false_pct']:5.1f} %"
            if e["kind"] == "patch":
                s += f" | true mu {e['mu_true']:.2f}, grip ratio min {e['ratio_min']:.2f}"
                s += (f", detected {e['detect_s']:.2f} s after turn-in, mu_hat {e['mu_hat']:.2f} g, "
                      f"{e['margin_s']:.2f} s left" if "detect_s" in e else ", NOT detected")
            print(s)


if __name__ == "__main__":
    main()
