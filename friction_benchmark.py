"""CARLA-free test of the friction estimator.

Plant: kinematic car whose lateral acceleration saturates at the road grip,
    a_y = mu(s) g tanh(a_dem / (mu(s) g)),   a_dem = v^2 tan(delta) / theta_true,
with first-order steering lag and yaw-rate noise. An ice patch (low mu) covers the sharpest corner.
The estimator only observes speed, yaw rate and the actual road-wheel angle.

    python friction_benchmark.py
"""
import math

import numpy as np

import offline_check as oc
from controllers import make_controller
from friction_estimator import G, FrictionEstimator
from vehicle_state import Geometry, State, with_pose

L = 2.99
GEOM = Geometry(L, -1.41, 1.58, 70)
PATH = oc.test_path()


def ice_patch(path, half_len=20.0):
    """s-range around the sharpest corner of the path."""
    k = np.abs(path.kappa)
    lo = np.searchsorted(path.s, 40.0); hi = np.searchsorted(path.s, path.length - 40.0)
    s_c = path.s[lo + int(np.argmax(k[lo:hi]))]
    return s_c - half_len, s_c + half_len


def run(ctrl="stanley", mu_dry=0.9, mu_ice=0.2, theta_true=4.3, v_max=40 / 3.6, a_lat=3.0,
        yaw_noise=0.01, tau=0.15, tau_yaw=0.12, seed=0, patch=True):
    rng = np.random.default_rng(seed)
    p = PATH
    s0, s1 = ice_patch(p) if patch else (1e9, 1e9)
    vprof = p.speed_profile(v_max, a_lat)
    c = make_controller(ctrl, L, math.radians(40), **({"theta_init": 4.3} if ctrl != "stanley" else {}))
    fe = FrictionEstimator(theta_0=4.3 * 0.8, mu_prior=mu_dry)   # nominal gain deliberately 20 % off
    xr, yr, psi, d, v, idx = p.x[0], p.y[0], p.psi[0], 0.0, 2.0, 0
    a_y = 0.0
    log = []
    for k in range(8000):
        dt = 0.05
        x, y = xr + 1.41 * math.cos(psi), yr + 1.41 * math.sin(psi)
        idx, _ = p.project(xr, yr, idx)
        s = p.s[idx]
        mu = mu_ice if s0 <= s <= s1 else mu_dry
        a_dem = v * v * math.tan(d) / theta_true
        a_ss = mu * G * math.tanh(a_dem / (mu * G))
        a_y += (a_ss - a_y) * dt / (tau_yaw + dt)          # yaw / lateral lag
        r = a_y / max(v, 0.1)
        st = with_pose(State(k * dt, x, y, psi, v, r, a_y), x, y, psi, GEOM)
        dc, _ = c.compute(st, p, idx, dt)
        d += (dc - d) * dt / tau
        out = fe.update(v, r + rng.normal(0, yaw_noise), d, dt)
        v += (vprof[idx] - v) * dt / 1.0
        xr += v * math.cos(psi) * dt; yr += v * math.sin(psi) * dt; psi += r * dt
        e_y = p.frame(x, y, idx)[1]
        log.append((k * dt, s, mu, e_y, out["mu_hat"], out["ident"], out["util"], out["theta"], abs(a_y) / G))
        if abs(e_y) > 5 or idx >= p.n - 8:
            break
    return np.array(log), (s0, s1)


def report(name, log, patch):
    t, s, mu, ey, mh, sat, util, th, ay = log.T
    inside = (s >= patch[0]) & (s <= patch[1])
    outside_before = s < patch[0]
    first_sat = t[np.argmax(inside & (sat > 0))] if (inside & (sat > 0)).any() else float("nan")
    t_enter = t[np.argmax(inside)] if inside.any() else float("nan")
    line = f"{name:34s} RMS e_y {np.sqrt(np.mean(ey ** 2)):.3f} m  max {np.abs(ey).max():.2f} m"
    if inside.any():
        line += (f" | on ice: true mu {mu[inside][0]:.2f}, mu_hat min {mh[inside].min():.2f}, "
                 f"peak use {ay[inside].max():.2f} g, detected {first_sat - t_enter:.2f} s after entry")
    before = (mu > 0.8) & (s < patch[0])
    line += f" | dry before patch: false low-grip {100 * np.mean(mh[before] < 0.6):.1f} % of time"
    after = (mu > 0.8) & (s > patch[1])
    if after.any():
        back = t[after][np.argmax(mh[after] > 0.8)] - t[after][0] if (mh[after] > 0.8).any() else float("nan")
        line += f", trusts dry again {back:.1f} s after patch"
    line += f" | theta end {th[-1]:.2f}"
    print(line)


if __name__ == "__main__":
    print(f"test path {PATH.length:.0f} m, ice patch s = {ice_patch(PATH)[0]:.0f}..{ice_patch(PATH)[1]:.0f} m\n")
    for ctrl in ("stanley", "mpc_cal"):
        log, pt = run(ctrl); report(f"{ctrl}: dry 0.9 / ice 0.2", log, pt)
        log, pt = run(ctrl, mu_ice=0.45); report(f"{ctrl}: dry 0.9 / wet 0.45", log, pt)
    print("\nfalse-alarm checks (no ice):")
    log, pt = run("stanley", patch=False); report("dry only", log, pt)
    log, pt = run("stanley", patch=False, theta_true=5.5); report("dry, steering gain changed (5.5)", log, pt)
    log, pt = run("stanley", patch=False, a_lat=6.0, v_max=60 / 3.6); report("dry, pushed to 0.6 g", log, pt)
