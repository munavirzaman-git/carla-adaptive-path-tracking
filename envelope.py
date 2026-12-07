"""Grip-aware envelope layer that sits on top of any lateral controller (CARLA-free).

mode "react": acts only on what the GripMonitor has already seen
    skid limit     v <= sqrt(margin * mu_hat * g / kappa_ahead)   (kappa_ahead: max |kappa| over the
                   next max(v * horizon_s, 15 m) of path)
    authority      CARLA scales the whole tyre response with grip, so with response ratio rho the
                   tightest drivable curvature at full lock is about rho * tan(delta_max) / theta, at
                   ANY speed. A corner tighter than that cannot be taken: stop before it.
    brake cap      full braking on straights; gentler while turning (no ABS in CARLA)
    adaptation     frozen while grip loss is flagged, so a slide is not learned as a gain change

    stale loss     low-grip evidence expires after d_forget metres without new evidence, so caution
                   cannot lock the car in a crawl that never produces the evidence to end it

mode "probe": react + active probing (dual control)
    Grip is only observable while the tyres are used. When a corner ahead would demand more than
    probe_dem_g and grip has not been verified for t_stale seconds, a small sinusoidal steering
    excitation (peak lateral acceleration a_probe) is added on the approach. Verification expires
    with DISTANCE (d_stale): grip shown on the road behind says nothing about the road ahead.
    While grip loss is latched, the probe also re-verifies grip (resolving the same trap actively). If the road is slippery
    the response collapses here, before turn-in, and the speed cap has time to act.
"""
import math

import numpy as np

G = 9.81


class Envelope:
    def __init__(self, path, mode="react", monitor=None, delta_max=math.radians(40), margin=0.8, horizon_s=3.0,
                 theta=3.1, d_forget=60.0, look_m=60.0,
                 a_probe=2.5, f_probe=0.7, d_stale=10.0, probe_dem_g=0.2, probe_max_s=8.0, a_worst=1.0):
        assert mode in ("react", "probe")
        self.path, self.mode, self.margin, self.horizon_s, self.theta = path, mode, margin, horizon_s, theta
        self.monitor, self.d_forget, self.delta_max, self.look_m = monitor, d_forget, delta_max, look_m
        self.s_low_evidence = -1e9     # last place the tyres showed LOW grip while turning
        self.a_probe, self.f_probe, self.d_stale = a_probe, f_probe, d_stale
        self.probe_dem_g, self.probe_max_s, self.a_worst = probe_dem_g, probe_max_s, a_worst
        self.s_verified = -1e9         # last place the tyres showed normal grip while turning
        self.t_probe0 = None
        self.probe_time = 0.0

    def kappa_ahead(self, idx, v):
        p = self.path
        s_end = p.s[idx] + max(v * self.horizon_s, 15.0)
        j = min(int(np.searchsorted(p.s, s_end)), p.n - 1)
        return float(np.max(np.abs(p.kappa[idx:j + 1]))) if j > idx else abs(float(p.kappa[idx]))

    def step(self, t, v, idx, fe_out, dt):
        """fe_out: last GripMonitor output. Returns v_cap, steering offset [rad], brake cap, adapt flag, info."""
        mu = fe_out.get("mu_hat", 2.24)
        loss = fe_out.get("loss", 0.0) > 0
        excited = fe_out.get("excited", 0.0) > 0
        p = self.path
        k_ahead = max(self.kappa_ahead(idx, v), 1e-3)
        v_cap = math.sqrt(self.margin * mu * G / k_ahead)           # skid limit
        k_now = abs(float(p.kappa[idx]))
        if loss:                                                     # steering-authority limit
            ratio = max(fe_out.get("grip_ratio", 1.0), 1e-3)
            k_ok = self.margin * ratio * math.tan(self.delta_max) / self.theta
            j1 = min(int(np.searchsorted(p.s, p.s[idx] + self.look_m)), p.n - 1)
            too_tight = np.flatnonzero(np.abs(p.kappa[idx:j1 + 1]) > k_ok)
            if too_tight.size:                                       # stop before the first such point
                d = max(float(p.s[idx + too_tight[0]] - p.s[idx]) - 3.0, 0.0)
                a_brake = max(0.5 * mu * G, 0.5)
                v_cap = min(v_cap, math.sqrt(2.0 * a_brake * d))
        brake_cap = 1.0 if k_now < 0.02 else min(1.0, max(0.3, mu / 0.9))
        probe = 0.0

        s_now = float(self.path.s[idx])
        if excited and not loss and fe_out.get("rho", 1.0) > 0.85:
            self.s_verified = s_now
        if excited and loss:
            self.s_low_evidence = s_now
        if loss and s_now - self.s_low_evidence > self.d_forget and self.monitor is not None:
            self.monitor.release()                # stale: the low-grip stretch has probably ended
        if self.mode == "probe":
            # look as far ahead as a worst-case (icy) stop would need: probe the WHOLE approach,
            # continuously (an intermittent probe can miss the start of a patch)
            look = max(v * v / (2.0 * self.a_worst) + 10.0, 15.0)
            j = min(int(np.searchsorted(p.s, p.s[idx] + look)), p.n - 1)
            demand_ahead = v * v * float(np.max(np.abs(p.kappa[idx:j + 1]))) / G
            sliding = loss and s_now - self.s_low_evidence < 5.0      # never probe mid-slide
            approach = demand_ahead > self.probe_dem_g and not loss
            reverify = loss and not sliding and s_now - self.s_verified > self.d_stale
            if (approach or reverify) and k_now < 0.02 and v > 3.0:  # straights only
                if self.t_probe0 is None:
                    self.t_probe0 = t
                amp = math.atan(self.a_probe * self.theta / (v * v))
                probe = amp * math.sin(2 * math.pi * self.f_probe * (t - self.t_probe0))
                self.probe_time += dt
            else:
                self.t_probe0 = None
        return v_cap, probe, brake_cap, not loss, dict(v_cap=v_cap, probe_deg=math.degrees(probe), k_ahead=k_ahead)


def set_adaptation(ctrl, on):
    """Freeze / restore online adaptation of the MRAC and adaptive-MPC controllers."""
    if not hasattr(ctrl, "_adapt_saved"):
        ctrl._adapt_saved = dict(gamma=getattr(ctrl, "gamma", None), adapt=getattr(ctrl, "adapt", None))
    if hasattr(ctrl, "gamma") and ctrl._adapt_saved["gamma"] is not None:
        ctrl.gamma = ctrl._adapt_saved["gamma"] if on else 0.0
    if hasattr(ctrl, "adapt") and ctrl._adapt_saved["adapt"] is not None:
        ctrl.adapt = ctrl._adapt_saved["adapt"] if on else "none"
