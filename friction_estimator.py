"""Online grip estimation (CARLA-free). Two estimators:

ShapeFrictionEstimator  for real tyres, whose force PLATEAUS at the grip limit (offline benchmark).
GripMonitor             for CARLA, whose tyre model SCALES the whole curve (cornering stiffness
                        included) with friction: low grip shows up as a weaker response than the
                        calibrated dry map, not as a plateau.

=== ShapeFrictionEstimator ===

Problem
-------
A car that turns less than expected can mean two things: the steering gain is different (load,
speed, steering map) or the tyres are saturating (low grip). One sample cannot tell them apart.
They differ in SHAPE: with a gain error, delivered lateral acceleration stays proportional to the
demand; with saturation it plateaus as the demand grows.

Model (fitted over a sliding window of the last ~2 s)
    demand    d = v^2 tan(delta_act) / theta_0          (theta_0: nominal steering gain)
    delivered a = mu g tanh(k d / (mu g))               (k: gain correction, mu: grip in g)

Two parameters: k is slow (steering gain, learned from linear windows only); mu is fast. The fit is a 2-D grid search (log-spaced), so there is no local-minimum trouble.

Excitation awareness
--------------------
mu is only *identified* when the windowed data contain the bend of the tyre curve: the fit's cost
must rise clearly when mu is pushed to its maximum. Otherwise the estimator reports mu as
unidentified, keeps mu_hat at least at the grip currently in use, and recovers it slowly toward the
prior: it never claims grip the tyres have not shown. k (the steering gain) is learned slowly, and
only from windows whose data reject saturation (so a slide is never learned as a gain change).

Outputs (grip in units of g):
  mu_hat   best estimate          ident  1 while mu is identified from the current window
  mu_used  grip in use right now  util   mu_used / mu_hat
  theta    effective steering gain theta_0 / k (comparable with the controllers' theta)
"""
import math
from collections import deque

import numpy as np

G = 9.81


class ShapeFrictionEstimator:
    MU_GRID = np.geomspace(0.06, 2.4, 48)
    K_GRID = np.geomspace(0.4, 2.5, 41)

    def __init__(self, theta_0=4.3, mu_prior=0.9, window_s=2.0, dt=0.05, tau_a=0.15, tau_dem=0.30,
                 v_min=4.0, sigma_a=0.25, ident_gain=6.0,
                 tau_down=0.3, tau_up=2.0, tau_relax=8.0, tau_k=6.0):
        self.theta_0, self.mu_prior = theta_0, mu_prior
        self.tau_a, self.tau_dem, self.v_min = tau_a, tau_dem, v_min
        self.sigma_a, self.ident_gain = sigma_a, ident_gain
        self.tau_down, self.tau_up, self.tau_relax, self.tau_k = tau_down, tau_up, tau_relax, tau_k
        self.buf = deque(maxlen=max(8, int(window_s / dt)))
        self.a_f = self.dem_f = 0.0
        self.logk_long = 0.0
        self.mu_hat = mu_prior
        self.mu_fit = float("nan")
        self.ident = False

    @property
    def theta(self):
        return self.theta_0 / math.exp(self.logk_long)

    def _fit(self):
        d, a = np.array(self.buf).T                               # (N,)
        mu = self.MU_GRID[:, None, None] * G                      # (M,1,1)
        k = self.K_GRID[None, :, None]                            # (1,K,1)
        pred = mu * np.tanh(k * d[None, None, :] / mu)            # (M,K,N)
        J = np.sum((pred - a) ** 2, axis=2) / self.sigma_a ** 2   # (M,K), data only
        prof = J.min(axis=1)                                      # profile cost over mu (k free)
        i = int(np.argmin(prof))
        # identified only if a straight line (very high mu, any gain k) fits clearly worse than a
        # saturating curve: a pure gain error is a straight line and can never trigger this
        ident = prof[-1] - prof[i] > self.ident_gain and self.MU_GRID[i] < 0.9 * self.MU_GRID[-1]
        k_lin = float(self.K_GRID[int(np.argmin(J[-1]))])        # best linear-region gain
        # the window is clearly LINEAR only if "tyres saturated just above the grip in use" is
        # rejected by the data; a steady slide (constant demand) cannot reject it, so it is never
        # learned as a steering-gain change
        j_sat = min(int(np.searchsorted(self.MU_GRID, 1.15 * a.max() / G)), len(self.MU_GRID) - 1)
        linear = prof[j_sat] - prof.min() > self.ident_gain
        return float(self.MU_GRID[i]), k_lin, bool(ident), bool(linear)

    def update(self, v, r, delta_act, dt):
        """v [m/s], r yaw rate [rad/s], delta_act actual road-wheel angle [rad], dt [s]."""
        a_meas = abs(v * r)
        dem = v * v * abs(math.tan(delta_act)) / self.theta_0
        self.a_f += (a_meas - self.a_f) * dt / (self.tau_a + dt)
        self.dem_f += (dem - self.dem_f) * dt / (self.tau_dem + dt)   # extra lag ~ vehicle yaw lag
        mu_used = self.a_f / G

        self.ident = False
        if v > self.v_min:
            self.buf.append((self.dem_f, self.a_f))
            if len(self.buf) == self.buf.maxlen:
                mu_fit, k_fit, self.ident, linear = self._fit()
                # saturation evidence only counts while operating near the fitted limit
                # (rejects corner-exit transients, where demand and response decay at different rates)
                self.ident = self.ident and mu_used > 0.6 * mu_fit
                self.mu_fit = mu_fit if self.ident else float("nan")
                # learn the steering gain only in windows the data show to be linear
                if linear and not self.ident:
                    self.logk_long += (math.log(k_fit) - self.logk_long) * dt / (self.tau_k + dt)

        if self.ident:
            tau = self.tau_down if self.mu_fit < self.mu_hat else self.tau_up
            self.mu_hat += (self.mu_fit - self.mu_hat) * dt / (tau + dt)
        else:
            self.mu_hat += (self.mu_prior - self.mu_hat) * dt / (self.tau_relax + dt)
        self.mu_hat = max(self.mu_hat, mu_used)          # grip is at least what is in use now
        return dict(mu_hat=self.mu_hat, mu_used=mu_used, util=mu_used / self.mu_hat,
                    ident=float(self.ident), theta=self.theta, a_lat=self.a_f)


FrictionEstimator = ShapeFrictionEstimator          # backwards-compatible name


class GripMonitor:
    """Residual-based grip-loss detector against a calibrated dry response map.

    Dry map (calibrate_tyre_map.py, from dry logs, actual road-wheel angle):
        a_exp = v^2 |tan(delta)| / theta_eff,  theta_eff = c0 + c1 tan^2(delta) + c2 v^2
    Response ratio  rho = a_measured / a_exp  is ~1 on dry road and falls when grip is lost.

    Excitation-aware: rho is only informative while the car is turning (a_exp > a_min). On a
    straight there is no evidence either way, so the monitor holds its last belief and recovers it
    only slowly: it never claims grip that the tyres have not just shown.

    Outputs
      loss        1 while grip loss is detected (rho below rho_th for t_persist)
      grip_ratio  filtered response ratio (1 = dry); an ordering of grip, NOT mu/mu_dry
      mu_hat      [g] conservative grip for control: under loss, the highest lateral acceleration the
                  tyres delivered since the loss began (a straight shows nothing, so it does not decay
                  there); otherwise relaxing back to mu_dry. release() drops a stale loss flag.
    """

    def __init__(self, theta_coef, mu_dry=2.24, ratio_to_mu=None, rho_th=0.6, t_persist=0.25, a_min=1.0, v_min=4.0,
                 tau_a=0.15, tau_dem=0.30, tau_rho=0.10, tau_recover=2.0, tau_idle=8.0, t_hold=1.0, t_clear=1.0,
                 dt=0.05):
        self.c = theta_coef
        # optional calibration response ratio -> skid-pad grip, from logged patch runs
        # (calibrate_tyre_map.py); without it mu_hat is the achieved grip only
        self.r2mu = sorted(ratio_to_mu) if ratio_to_mu else None
        self.mu_dry, self.rho_th, self.t_persist = mu_dry, rho_th, t_persist
        self.a_min, self.v_min = a_min, v_min
        self.tau_a, self.tau_dem, self.tau_rho = tau_a, tau_dem, tau_rho
        self.tau_recover, self.tau_idle = tau_recover, tau_idle
        self.a_f = self.dem_f = self.tan_f = 0.0
        self.rho_f = self.grip_ratio = 1.0
        self.t_low = 0.0
        self.t_high = 0.0               # excited time with a normal ratio since the loss began
        self.t_clear = t_clear
        self.loss = False
        self.mu_hat = mu_dry
        self.achieved = 0.0             # highest grip shown since the current loss began
        self.ratio_min = 1.0            # lowest response ratio since the current loss began

    @classmethod
    def from_file(cls, path, **kw):
        import json
        with open(path) as f:
            m = json.load(f)
        return cls(m["theta_coef"], mu_dry=m.get("mu_dry", 2.24), ratio_to_mu=m.get("ratio_to_mu"), **kw)

    def mu_from_ratio(self, rho, low_only=False):
        """Calibrated ratio -> grip. low_only: interpolate between the measured low-grip anchors
        only (clamped at the highest of them): the stretch toward the dry anchor has no data, and
        under a confirmed loss a straight line to dry would be badly optimistic."""
        pts = [p for p in self.r2mu if p[0] < 0.999] if low_only else self.r2mu
        pts = pts or self.r2mu
        rr, mm = zip(*pts)
        return float(np.interp(rho, rr, mm))

    def release(self):
        """Drop a loss flag that has gone stale (no low-grip evidence for a while); the belief then
        relaxes slowly toward mu_dry instead of jumping."""
        self.loss = False
        self.t_low = self.t_high = 0.0

    def theta(self, v):
        c0, c1, c2 = self.c
        return c0 + c1 * self.tan_f ** 2 + c2 * v * v

    def update(self, v, r=None, delta_act=0.0, dt=0.05, a_filtered=None):
        """v [m/s], r yaw rate [rad/s], delta_act actual road-wheel angle [rad].
        a_filtered: pass an already-filtered |v r| instead of r (used when replaying logs)."""
        if a_filtered is None:
            self.a_f += (abs(v * r) - self.a_f) * dt / (self.tau_a + dt)
        else:
            self.a_f = a_filtered
        tan_d = abs(math.tan(delta_act))
        self.tan_f += (tan_d - self.tan_f) * dt / (self.tau_dem + dt)
        self.dem_f += (v * v * tan_d - self.dem_f) * dt / (self.tau_dem + dt)
        a_exp = self.dem_f / self.theta(v)
        mu_used = self.a_f / G

        excited = v > self.v_min and a_exp > self.a_min
        onset = False
        if excited:
            rho = self.a_f / a_exp
            self.rho_f += (rho - self.rho_f) * dt / (self.tau_rho + dt)
            self.t_low = self.t_low + dt if self.rho_f < self.rho_th else 0.0
            onset = self.t_low >= self.t_persist and not self.loss
            self.loss = self.loss or onset
            if onset:
                self.achieved = 0.0              # achieved grip counts only from the loss onwards
                self.grip_ratio = self.rho_f     # act on the measured ratio at once, not a lagged one
                self.ratio_min = self.rho_f
        else:
            self.t_low = 0.0                     # no new evidence; keep the current belief

        if self.loss:
            self.achieved = max(self.achieved, mu_used)
            if excited:
                self.ratio_min = min(self.ratio_min, self.rho_f)
            self.grip_ratio += (self.rho_f - self.grip_ratio) * dt / (0.2 + dt)
            target = max(self.achieved, 0.02)
            if self.r2mu:                         # capability from the response ratio (calibrated):
                # lowest ratio since the loss began, low-grip anchors only -> conservative
                target = max(target, self.mu_from_ratio(self.ratio_min, low_only=True))
            if onset:
                self.mu_hat = target              # drop at once on detection
            self.mu_hat += (target - self.mu_hat) * dt / (0.1 + dt)
            # clear only after the tyres respond normally for t_clear seconds of turning: a single
            # spike (e.g. filter phase lag at a probe zero crossing) must not end the caution
            if excited:
                self.t_high = self.t_high + dt if self.rho_f > 0.85 else 0.0
            if self.t_high >= self.t_clear:
                self.loss = False
                self.t_high = 0.0
        else:
            tau = self.tau_recover if excited and self.rho_f > 0.85 else self.tau_idle
            self.grip_ratio += (min(self.rho_f, 1.0) - self.grip_ratio) * dt / (tau + dt) if excited \
                else (1.0 - self.grip_ratio) * dt / (tau + dt)
            self.mu_hat += (self.mu_dry - self.mu_hat) * dt / (tau + dt)
        self.mu_hat = max(self.mu_hat, mu_used)
        return dict(mu_hat=self.mu_hat, mu_used=mu_used, ident=float(self.loss), loss=float(self.loss),
                    grip_ratio=self.grip_ratio, rho=self.rho_f, excited=float(excited),
                    theta=self.theta(v), a_lat=self.a_f, a_exp=a_exp)
