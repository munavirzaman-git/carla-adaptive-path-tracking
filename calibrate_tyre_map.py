"""Fit CARLA's dry steering-response map from logged runs, then measure how far the response
falls on the low-grip patches. No CARLA needed: uses the CSV logs in results/.

Dry map (steady-state, filtered like the friction estimator):
    expected lateral acceleration  a_exp = v^2 |tan(delta_wheel)| / theta_eff(delta, v)
    theta_eff = c0 + c1 tan^2(delta) + c2 v^2          (least squares on dry samples)
Response ratio  rho = a_measured / a_exp :  ~1 on dry road, below 1 when grip is lost.

    python calibrate_tyre_map.py                       -> results/tyre_map.json + report
"""
import argparse
import glob
import json
import os

import numpy as np
import pandas as pd

import config as C

G = 9.81
DT = C.DT


def lpf(x, tau):
    y = np.empty_like(x, dtype=float)
    acc = 0.0
    for i, xi in enumerate(x):
        acc += (xi - acc) * DT / (tau + DT)
        y[i] = acc
    return y


def signals(d):
    """Filtered measured and 'raw demand' signals, as the estimator builds them."""
    a_f = d.mu_used.values * G                                   # already LPF(|v r|), tau 0.15
    tan_d = np.abs(np.tan(np.radians(d.wheel_deg.values)))
    dem_raw = lpf(d.v.values ** 2 * tan_d, 0.30)
    tan_f = lpf(tan_d, 0.30)
    v = d.v.values
    return a_f, dem_raw, tan_f, v


def load(scenarios, controllers=None):
    out = []
    for sc in scenarios:
        for f in sorted(glob.glob(os.path.join(C.RESULTS_DIR, sc, "*.csv"))):
            ctrl = os.path.basename(f)[:-4]
            if controllers and ctrl not in controllers:
                continue
            d = pd.read_csv(f)
            if "wheel_deg" not in d or d.wheel_deg.isna().all():
                continue                                         # run made before wheel logging
            out.append((sc, ctrl, d))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", nargs="+", default=["nominal", "dry_push", "steer_map_error"])
    ap.add_argument("--patch", nargs="+", default=["ice_corner", "wet_corner_push"])
    ap.add_argument("--mu-dry", type=float, default=2.24, help="skid-pad grip of CARLA default tyres [g]")
    args = ap.parse_args()

    # ---------------- fit the dry map
    X, y, n_runs = [], [], 0
    for sc, ctrl, d in load(args.dry):
        a_f, dem_raw, tan_f, v = signals(d)
        ok = (a_f > 1.0) & (v > 4.0)
        X.append(np.column_stack([np.ones(ok.sum()), tan_f[ok] ** 2, v[ok] ** 2]))
        y.append(dem_raw[ok] / a_f[ok])                         # theta_eff samples
        n_runs += 1
    if not X:
        raise SystemExit("no dry runs with wheel_deg found: run the friction update experiments first")
    X, y = np.vstack(X), np.concatenate(y)
    keep = np.abs(y - np.median(y)) < 4 * np.median(np.abs(y - np.median(y))) + 1e-9   # robust trim
    coef, *_ = np.linalg.lstsq(X[keep], y[keep], rcond=None)
    pred = X @ coef
    rho_dry = pred / y                                           # a_meas / a_exp on dry samples
    print(f"dry map from {n_runs} runs, {len(y)} samples ({keep.mean() * 100:.0f} % kept after trim)")
    print(f"  theta_eff = {coef[0]:.3f} + {coef[1]:.3f} tan^2(delta) + {coef[2]:.5f} v^2")
    for dl, vv in ((3, 12), (10, 10), (20, 7), (25, 6)):
        t = coef[0] + coef[1] * np.tan(np.radians(dl)) ** 2 + coef[2] * vv ** 2
        print(f"    wheel {dl:2d} deg, {vv * 3.6:4.0f} km/h -> theta_eff {t:.2f} m")
    q = np.percentile(rho_dry, [1, 5, 50, 95, 99])
    print(f"  dry response ratio rho: median {q[2]:.2f}, 5-95 % [{q[1]:.2f}, {q[3]:.2f}], 1-99 % [{q[0]:.2f}, {q[4]:.2f}]")

    # ---------------- response on the low-grip patches
    print("\nresponse on the patches (samples inside the patch with expected a > 1 m/s^2):")
    print("  scenario         controller     true mu  mu/mu_dry |   rho p10   p50   p90 | rho every 0.25 s, first 1.5 s of patch data")
    by_mu = {}
    for sc, ctrl, d in load(args.patch):
        a_f, dem_raw, tan_f, v = signals(d)
        theta = coef[0] + coef[1] * tan_f ** 2 + coef[2] * v ** 2
        a_exp = dem_raw / theta
        ins = (d.in_patch.values > 0) & (a_exp > 1.0) & (v > 4.0)
        if not ins.any():
            print(f"  {sc:16s} {ctrl:14s} (no excited samples inside the patch)"); continue
        rho = a_f[ins] / a_exp[ins]
        mu_true = d.mu_true.values[d.in_patch.values > 0][0]
        p = np.percentile(rho, [10, 50, 90])
        by_mu.setdefault(round(float(mu_true), 3), []).append(rho)
        idx = np.flatnonzero(ins)
        first = idx[:30]                                         # 1.5 s at 20 Hz
        trace = " ".join(f"{a_f[i] / a_exp[i]:.2f}" for i in first[::5])
        print(f"  {sc:16s} {ctrl:14s} {mu_true:6.2f}   {mu_true / args.mu_dry:7.3f}  | {p[0]:8.2f} {p[1]:5.2f} {p[2]:5.2f} | {trace}")

    # response ratio -> skid-pad grip: median ratio per patch grip level, plus (1, mu_dry)
    r2mu = [[float(np.median(np.concatenate(v))), mu] for mu, v in by_mu.items()] + [[1.0, args.mu_dry]]
    r2mu = sorted(r2mu)
    if len(r2mu) > 1:
        print("\nratio -> grip calibration: " + ", ".join(f"rho {a:.3f} -> {b:.2f} g" for a, b in r2mu))
    out = os.path.join(C.RESULTS_DIR, "tyre_map.json")
    with open(out, "w") as f:
        json.dump(dict(theta_coef=[float(c) for c in coef], mu_dry=args.mu_dry, ratio_to_mu=r2mu if len(r2mu) > 1 else None,
                       rho_dry_p5=float(q[1]), rho_dry_p1=float(q[0])), f, indent=2)
    print(f"\n-> {out}")


if __name__ == "__main__":
    main()
